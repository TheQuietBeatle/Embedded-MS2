// actuators.h - MS3 actuator task (FreeRTOS): arm servos, gripper and reward motor.
//
// Owner: Person 1 (arm actuation).
//
// One FreeRTOS task owns ALL actuator hardware. Nobody else calls servo_write(),
// gripper_set_us() or motor_set() directly: other tasks (state machine, Wi-Fi,
// sensors) send a command into the actuator queue and return at once.
//
//   other task --act_*()--> [ queue, 16 commands ] --> actuator task (every 20 ms)
//                                                          | one small step per joint
//                                                          | gripper step, motor timer
//                                                          v
//                                                     event group (broadcast):
//                                                     ARM_IDLE, MOTOR_IDLE,
//                                                     REWARD_DONE, FAIL_DONE
//
// Timing (justification for the report):
//   period   20 ms  = one servo PWM frame (50 Hz). Stepping faster than the frame
//                     rate is pointless: the servo only sees one pulse per frame.
//   priority 3      = highest of the application tasks. The servos must step on time
//                     (late steps = jerky arm), and the task runs for only a few us
//                     per period, so it can't starve the lower ones.
//                     Suggested: sensors 2, state machine 2, Wi-Fi / web 1.
//   stack    512 words (2 KB). No printf inside the task; the demo prints the
//                     measured high-water mark with the 'p' command.
//
// No busy-waiting anywhere: the task sleeps in vTaskDelayUntil() between periods,
// the queue is read with a 0 timeout, and the reward motor stops by checking a
// deadline once per period (motor_update()).
#ifndef ACTUATORS_H                     // include guard: skip this file if it was already included
#define ACTUATORS_H                     // mark this file as included

#include <stdbool.h>                    // bool type
#include <stdint.h>                     // uint8_t, uint16_t, int8_t

#include "FreeRTOS.h"                   // FreeRTOS types (TickType_t, UBaseType_t)
#include "event_groups.h"               // EventGroupHandle_t
#include "gripper.h"                    // GRIPPER_OPEN_US for the home pose

// ---- Task settings --------------------------------------------------------------
#define ACT_TASK_PERIOD_MS     20u      // one servo frame
#define ACT_TASK_PRIORITY      3u       // see the justification above
#define ACT_TASK_STACK_WORDS   512u     // 2 KB
#define ACT_QUEUE_LENGTH       16u      // commands that can wait at once

// ---- Motion settings --------------------------------------------------------------
#define ACT_HOME_DEG           90.0f    // middle of the range (fallback)
// Start / home pose (chosen on the real arm): "Home all" and power-up go here.
#define ACT_HOME_WAIST         90.0f
#define ACT_HOME_SHOULDER      155.0f
#define ACT_HOME_ELBOW         125.0f
#define ACT_HOME_WRIST_PITCH   90.0f
#define ACT_HOME_GRIPPER_US    GRIPPER_OPEN_US     // 1900 us = fully open
#define ACT_JOINT_MIN_DEG      5.0f     // safety limits for every joint
#define ACT_JOINT_MAX_DEG      175.0f   // safety limits for every joint
#define ACT_DEFAULT_STEP_DEG   2.0f     // per period -> 100 deg/s (same speed as MS2)
#define ACT_GRIPPER_STEP_US    22u      // per period (~2 deg)
#define ACT_POWER_UP_GAP_MS    400u     // servos are powered up at most one per 400 ms
                                        // (each one jumps at power-up; together they
                                        //  pulled the supply down in MS2)
#define ACT_GRIPPER_OPEN_RELEASE_MS 500u   // after reaching OPEN, stop the pulses after
                                           // this long (no stall current at the end stop;
                                           // the gripper servo burned out 3 times)

// ---- Joints (same numbering as the web page) ---------------------------------------
typedef enum {
    ACT_WAIST = 0,                      // base rotation
    ACT_SHOULDER,                       // shoulder lift
    ACT_ELBOW,                          // elbow bend
    ACT_WRIST_PITCH,                    // wrist up / down
    // (wrist roll removed in MS3: that servo is no longer on the arm)
    ACT_NUM_JOINTS                      // = 4 (the gripper is separate, in microseconds)
} act_joint_t;

// ---- Commands ------------------------------------------------------------------------
typedef enum {
    ACT_CMD_JOINT_TO,                   // joint -> value (deg), smooth
    ACT_CMD_JOINT_SPEED,                // value = max deg per period for all joints
    ACT_CMD_HOME_ALL,                   // every joint -> 90 deg, gripper -> closed
    ACT_CMD_GRIPPER_TO,                 // value = pulse in us (clamped in gripper.c)
    ACT_CMD_GRIPPER_OPEN,               // -> GRIPPER_OPEN_US
    ACT_CMD_GRIPPER_CLOSE,              // -> GRIPPER_CLOSE_US
    ACT_CMD_GRIPPER_RELEASE,            // stop the gripper pulses (limp)
    ACT_CMD_REWARD_SUCCESS,             // motor CW for REWARD_RELEASE_MS (motor.h)
    ACT_CMD_REWARD_FAIL,                // motor CCW for FAIL_CUE_MS (0.5 s)
    ACT_CMD_MOTOR_STOP,                 // motor coasts, cancels a reward run
    ACT_CMD_STOP_ALL,                   // emergency: freeze every joint where it is,
                                        // stop the gripper move, coast the motor
} act_cmd_type_t;

typedef struct {
    act_cmd_type_t type;                // what to do
    uint8_t        joint;               // for ACT_CMD_JOINT_TO only (act_joint_t)
    float          value;               // deg, deg/period or us, depending on type
} act_cmd_t;

// ---- Broadcast events (FreeRTOS event group) -----------------------------------------
// Level bits (stay set while true):
#define ACT_EVT_ARM_IDLE     (1u << 0)  // every joint and the gripper are at their targets
#define ACT_EVT_MOTOR_IDLE   (1u << 1)  // no reward run in progress
// Pulse bits (set once when something finishes; the waiting task clears them):
#define ACT_EVT_REWARD_DONE  (1u << 2)  // a success run has just finished
#define ACT_EVT_FAIL_DONE    (1u << 3)  // a failure cue has just finished

// ---- Status snapshot --------------------------------------------------------------------
typedef struct {
    float    joint_deg[ACT_NUM_JOINTS];     // last commanded angle of each joint
    float    joint_target[ACT_NUM_JOINTS];  // where each joint is heading
    bool     joint_powered[ACT_NUM_JOINTS]; // false = no pulses yet (limp)
    uint16_t gripper_us;                // last commanded gripper pulse
    uint16_t gripper_target_us;         // where the gripper is heading
    bool     gripper_released;          // true = no gripper pulses
    int8_t   motor_speed;               // -100..+100
    bool     motor_busy;                // reward run in progress
    uint32_t commands_done;             // commands handled since start-up
    uint32_t commands_dropped;          // commands refused because the queue was full
} act_status_t;

// Set up the hardware (all outputs off, servos limp) and create the queue, the event
// group and the task. Call once, before vTaskStartScheduler() or from a task.
// Returns false if FreeRTOS ran out of heap.
bool actuators_start(void);

// Queue a command. wait = how long to wait if the queue is full (0 = don't wait).
// Returns false if it could not be queued. Safe to call from any task (not from an ISR).
bool actuators_send(const act_cmd_t *cmd, TickType_t wait);

// Short forms (all non-blocking: they never wait for a full queue).
bool act_joint_to(act_joint_t joint, float deg);
bool act_home_all(void);
extern const float act_home_deg[];      // ACT_HOME_* in joint order
bool act_gripper_open(void);
bool act_gripper_close(void);
bool act_gripper_to_us(uint16_t us);
bool act_gripper_release(void);
bool act_reward_success(void);
bool act_reward_fail(void);
bool act_stop_all(void);

// The event group above, for xEventGroupWaitBits() in other tasks.
EventGroupHandle_t actuators_events(void);

// Block the CALLING task (it sleeps, no busy-wait) until the arm is at rest.
// Call it right after sending motion commands: it first waits two periods so the
// actuator task has picked them up. Returns false on timeout.
bool act_wait_arm_idle(TickType_t timeout);

// Block the calling task until the reward run (success or fail) has finished.
// Returns the bit that ended it (ACT_EVT_REWARD_DONE / ACT_EVT_FAIL_DONE), 0 on timeout.
// Clear old pulses first with xEventGroupClearBits() before sending the reward command.
EventBits_t act_wait_reward_done(TickType_t timeout);

// Copy of the current status (taken atomically).
void actuators_get_status(act_status_t *out);

// Lowest free stack the actuator task has had, in words (for the report).
uint32_t actuators_stack_free_words(void);

#endif // ACTUATORS_H
