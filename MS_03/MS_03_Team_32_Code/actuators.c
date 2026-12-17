// actuators.c - MS3 actuator task (FreeRTOS). See actuators.h.
#include "actuators.h"                  // our own public interface

#include "FreeRTOS.h"                   // FreeRTOS core
#include "task.h"                       // xTaskCreate, vTaskDelayUntil
#include "queue.h"                      // command queue
#include "event_groups.h"               // broadcast events

#include "pins.h"                       // which GPIO each part is wired to
#include "servo.h"                      // arm servo driver (degrees)
#include "gripper.h"                    // gripper driver (microseconds, clamped)
#include "motor.h"                      // reward motor driver (non-blocking timed runs)

#define PERIODS(ms) (((ms) + ACT_TASK_PERIOD_MS - 1u) / ACT_TASK_PERIOD_MS)   // ms -> whole task periods

// ---- Shared with other tasks (created once, then only used through FreeRTOS calls) ----
static QueueHandle_t      cmd_queue;    // commands waiting for the actuator task
static EventGroupHandle_t events;       // broadcast bits, see actuators.h
static TaskHandle_t       task;         // the actuator task itself
static act_status_t       status;       // snapshot, written in a critical section
static uint32_t           dropped;      // commands refused (queue full)

// ---- Owned by the actuator task only (no locking needed) ----------------------------
typedef enum { RUN_NONE, RUN_REWARD, RUN_FAIL } run_kind_t;   // what the motor is doing

static servo_t    joints[ACT_NUM_JOINTS];       // one servo per joint
static float      target[ACT_NUM_JOINTS];       // where each joint is heading
static bool       has_target[ACT_NUM_JOINTS];   // false until the joint gets its first command
static float      step_deg = ACT_DEFAULT_STEP_DEG;  // max move per period

static bool       grip_has_target;      // false until the first gripper command
static uint16_t   grip_target;          // pulse the gripper is heading to
static uint32_t   grip_open_periods;    // periods spent sitting at OPEN

static uint32_t   power_gap;            // periods left before another servo may power up
static run_kind_t run_kind = RUN_NONE;  // current motor run
static uint32_t   handled;              // commands handled

const float act_home_deg[ACT_NUM_JOINTS] = {          // home pose, same order as act_joint_t
    ACT_HOME_WAIST, ACT_HOME_SHOULDER, ACT_HOME_ELBOW, ACT_HOME_WRIST_PITCH,
};

static const uint8_t joint_pin[ACT_NUM_JOINTS] = {      // same order as act_joint_t
    PIN_SERVO_WAIST, PIN_SERVO_SHOULDER, PIN_SERVO_ELBOW,
    PIN_SERVO_WRIST_PITCH,              // (no wrist roll: removed)
};

// ---- Command handling (runs inside the actuator task) ----------------------------------
static void set_gripper_target(uint16_t us) {          // new gripper goal
    grip_target       = us;             // gripper_step_toward() clamps it to the safe range
    grip_has_target   = true;           // the gripper now has something to do
    grip_open_periods = 0;              // restart the auto-release timer
}

static void handle(const act_cmd_t *c) {                // apply one command
    switch (c->type) {
    case ACT_CMD_JOINT_TO:
        if (c->joint < ACT_NUM_JOINTS) {                // ignore unknown joints
            target[c->joint]     = c->value;            // clamped by servo_step_toward()
            has_target[c->joint] = true;                // start moving
        }
        break;
    case ACT_CMD_JOINT_SPEED:
        if (c->value > 0.0f && c->value <= 10.0f) step_deg = c->value;  // 0..10 deg per period only
        break;
    case ACT_CMD_HOME_ALL:
        for (int i = 0; i < ACT_NUM_JOINTS; i++) {      // every joint
            target[i] = act_home_deg[i];                // -> the start pose
            has_target[i] = true;                       // powered one by one (see step_all)
        }
        set_gripper_target(ACT_HOME_GRIPPER_US);        // the gripper starts open
        break;
    case ACT_CMD_GRIPPER_TO:    set_gripper_target((uint16_t)c->value);  break;
    case ACT_CMD_GRIPPER_OPEN:  set_gripper_target(GRIPPER_OPEN_US);     break;
    case ACT_CMD_GRIPPER_CLOSE: set_gripper_target(GRIPPER_CLOSE_US);    break;
    case ACT_CMD_GRIPPER_RELEASE:
        grip_has_target = false;        // nothing to hold
        gripper_release();              // limp, no stall current
        break;
    case ACT_CMD_REWARD_SUCCESS:
        reward_release();               // CW, non-blocking (motor.c)
        run_kind = RUN_REWARD;          // remember which event to send at the end
        break;
    case ACT_CMD_REWARD_FAIL:
        reward_fail();                  // CCW for 5 s, non-blocking (motor.c)
        run_kind = RUN_FAIL;            // remember which event to send at the end
        break;
    case ACT_CMD_MOTOR_STOP:
        motor_coast();                  // cancels the timed run
        run_kind = RUN_NONE;            // cancelled: no DONE event
        break;
    case ACT_CMD_STOP_ALL:
        for (int i = 0; i < ACT_NUM_JOINTS; i++) target[i] = servo_read(&joints[i]);  // freeze where they are
        if (grip_has_target) grip_target = gripper_get_us();    // freeze the gripper too
        motor_coast();                  // stop the chute
        run_kind = RUN_NONE;            // cancelled: no DONE event
        break;
    }
    handled++;                          // count it for the status
}

// ---- One period of motion (runs inside the actuator task) ------------------------------
// Returns true when every joint and the gripper are at their targets.
static bool step_all(void) {
    bool idle = true;                   // assume done until a joint says otherwise
    if (power_gap > 0) power_gap--;     // count down the power-up gap

    for (int i = 0; i < ACT_NUM_JOINTS; i++) {          // every joint
        if (!has_target[i]) continue;   // never commanded: stays limp
        if (!joints[i].active) {        // not powered yet?
            idle = false;               // still work to do
            if (power_gap > 0) continue;                // another servo just powered up: wait our turn
            power_gap = PERIODS(ACT_POWER_UP_GAP_MS);   // block the next one for 400 ms
        }
        if (!servo_step_toward(&joints[i], target[i], step_deg)) idle = false;  // one step; false = not there yet
    }

    if (grip_has_target) {              // gripper has a goal
        if (gripper_is_released() && grip_target != gripper_get_us()) {        // limp and must move
            if (power_gap > 0) return false;            // wait for the power-up gap like the joints
            power_gap = PERIODS(ACT_POWER_UP_GAP_MS);   // block the next servo
        }
        if (!gripper_is_released() || grip_target != gripper_get_us()) {       // powered, or has to move
            if (!gripper_step_toward(grip_target, ACT_GRIPPER_STEP_US)) {       // one step
                idle = false;           // still moving
            } else if (gripper_get_us() == GRIPPER_OPEN_US && !gripper_is_released()) {
                // Sitting at OPEN: nothing to hold, so go limp after a short delay.
                if (++grip_open_periods >= PERIODS(ACT_GRIPPER_OPEN_RELEASE_MS)) gripper_release();
            }
        }
    }
    return idle;                        // true = arm at rest
}

// ---- The task ---------------------------------------------------------------------------
static void actuator_task(void *arg) {
    (void)arg;                          // no parameter
    TickType_t last_wake = xTaskGetTickCount();          // reference for the fixed period

    for (;;) {                          // forever, once every ACT_TASK_PERIOD_MS
        act_cmd_t c;                    // one command
        while (xQueueReceive(cmd_queue, &c, 0) == pdTRUE) handle(&c);   // take ALL waiting commands, never wait

        bool arm_idle = step_all();     // one small step for every moving part

        bool was_busy = motor_is_busy();                 // was a reward run going on?
        motor_update();                 // stops the motor when its deadline has passed
        if (was_busy && !motor_is_busy()) {              // the run has just ended
            if (run_kind == RUN_REWARD) xEventGroupSetBits(events, ACT_EVT_REWARD_DONE);  // broadcast
            if (run_kind == RUN_FAIL)   xEventGroupSetBits(events, ACT_EVT_FAIL_DONE);    // broadcast
            run_kind = RUN_NONE;        // nothing running now
        }

        // Level bits: set while true, cleared otherwise.
        EventBits_t set = 0, clear = 0;                  // bits to change
        if (arm_idle) set |= ACT_EVT_ARM_IDLE;   else clear |= ACT_EVT_ARM_IDLE;
        if (!motor_is_busy()) set |= ACT_EVT_MOTOR_IDLE; else clear |= ACT_EVT_MOTOR_IDLE;
        if (clear) xEventGroupClearBits(events, clear);  // clear first...
        if (set)   xEventGroupSetBits(events, set);      // ...then set (wakes any waiting task)

        taskENTER_CRITICAL();           // other tasks read the status: update it in one go
        for (int i = 0; i < ACT_NUM_JOINTS; i++) {
            status.joint_deg[i]     = servo_read(&joints[i]);
            status.joint_target[i]  = target[i];
            status.joint_powered[i] = joints[i].active;
        }
        status.gripper_us        = gripper_get_us();
        status.gripper_target_us = grip_target;
        status.gripper_released  = gripper_is_released();
        status.motor_speed       = motor_get();
        status.motor_busy        = motor_is_busy();
        status.commands_done     = handled;
        taskEXIT_CRITICAL();

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(ACT_TASK_PERIOD_MS));  // sleep until the next period (no drift)
    }
}

// ---- Public functions ------------------------------------------------------------------
bool actuators_start(void) {
    // Hardware first: everything off / limp before any task runs.
    motor_init(PIN_MOTOR_IN1, PIN_MOTOR_IN2, PIN_MOTOR_ENA);             // motor off
    for (int i = 0; i < ACT_NUM_JOINTS; i++) {          // every joint
        servo_init(&joints[i], joint_pin[i], ACT_JOINT_MIN_DEG, ACT_JOINT_MAX_DEG);  // limp until commanded
        target[i] = servo_read(&joints[i]);             // 90 deg (assumed)
    }
    gripper_init(PIN_SERVO_GRIPPER);    // limp; shares slice 7 with wrist pitch (handled in gripper.c)
    grip_target = gripper_get_us();     // centre (assumed)

    cmd_queue = xQueueCreate(ACT_QUEUE_LENGTH, sizeof(act_cmd_t));       // the command queue
    events    = xEventGroupCreate();    // the broadcast bits
    if (cmd_queue == NULL || events == NULL) return false;               // out of heap
    xEventGroupSetBits(events, ACT_EVT_ARM_IDLE | ACT_EVT_MOTOR_IDLE);   // nothing moving yet

    return xTaskCreate(actuator_task, "actuators", ACT_TASK_STACK_WORDS, NULL,
                       ACT_TASK_PRIORITY, &task) == pdPASS;              // false = out of heap
}

bool actuators_send(const act_cmd_t *cmd, TickType_t wait) {
    if (cmd_queue == NULL) return false;                // actuators_start() not called yet
    if (xQueueSend(cmd_queue, cmd, wait) == pdTRUE) return true;         // queued
    taskENTER_CRITICAL();               // several tasks may count at once
    dropped++;                          // remember the loss for the status
    taskEXIT_CRITICAL();
    return false;                       // queue full
}

static bool send(act_cmd_type_t type, uint8_t joint, float value) {     // helper for the short forms
    act_cmd_t c = { .type = type, .joint = joint, .value = value };
    return actuators_send(&c, 0);       // never wait
}

bool act_joint_to(act_joint_t joint, float deg) { return send(ACT_CMD_JOINT_TO, (uint8_t)joint, deg); }
bool act_home_all(void)            { return send(ACT_CMD_HOME_ALL, 0, 0.0f); }
bool act_gripper_open(void)        { return send(ACT_CMD_GRIPPER_OPEN, 0, 0.0f); }
bool act_gripper_close(void)       { return send(ACT_CMD_GRIPPER_CLOSE, 0, 0.0f); }
bool act_gripper_to_us(uint16_t us){ return send(ACT_CMD_GRIPPER_TO, 0, (float)us); }
bool act_gripper_release(void)     { return send(ACT_CMD_GRIPPER_RELEASE, 0, 0.0f); }
bool act_reward_success(void)      { return send(ACT_CMD_REWARD_SUCCESS, 0, 0.0f); }
bool act_reward_fail(void)         { return send(ACT_CMD_REWARD_FAIL, 0, 0.0f); }
bool act_stop_all(void)            { return send(ACT_CMD_STOP_ALL, 0, 0.0f); }

EventGroupHandle_t actuators_events(void) { return events; }

bool act_wait_arm_idle(TickType_t timeout) {
    vTaskDelay(pdMS_TO_TICKS(2u * ACT_TASK_PERIOD_MS));  // let the actuator task take the new commands
    EventBits_t b = xEventGroupWaitBits(events, ACT_EVT_ARM_IDLE,
                                        pdFALSE, pdTRUE, timeout);       // don't clear: it is a level bit
    return (b & ACT_EVT_ARM_IDLE) != 0;                 // false = timed out
}

EventBits_t act_wait_reward_done(TickType_t timeout) {
    EventBits_t b = xEventGroupWaitBits(events, ACT_EVT_REWARD_DONE | ACT_EVT_FAIL_DONE,
                                        pdTRUE, pdFALSE, timeout);       // clear the pulse we consume; either bit
    return b & (ACT_EVT_REWARD_DONE | ACT_EVT_FAIL_DONE);                // 0 = timed out
}

void actuators_get_status(act_status_t *out) {
    taskENTER_CRITICAL();               // the task may be writing it
    *out = status;                      // copy in one go
    out->commands_dropped = dropped;    // added here (written by other tasks)
    taskEXIT_CRITICAL();
}

uint32_t actuators_stack_free_words(void) {
    return task ? (uint32_t)uxTaskGetStackHighWaterMark(task) : 0u;      // 0 = task not created
}
