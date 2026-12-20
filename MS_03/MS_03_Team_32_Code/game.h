// game.h - MS3 game task (FreeRTOS): the Neural Calibrator state machine.
//
//   LOCKED --voice CORRECT--> WELCOME --Start--> ADJUST --FSR in zone (30..120)--> HOLD
//   HOLD --5 s in the zone--> SUCCESS (green, motor CW, reward)  --Play again--> LOCKED
//   HOLD --FSR leaves zone--> FAIL (red/yellow flash, motor CCW 0.5 s, gripper opens,
//                                   "TRY AGAIN") --cue finished--> LOCKED
//   voice WRONG / UNCLEAR / NO_SPEECH / STRANGER (right word, not the owner's voice)
//                                     -> stay LOCKED, message on the page
//   Reset (any state) -> LOCKED
//
// All inputs arrive as events in one queue (from the web task) or are read from the
// sensor snapshot every tick; all outputs go out as actuator commands (act_*) and LEDs.
// This task owns the LEDs.
//   period   50 ms tick (same rate as the sensors), but events are handled the moment
//            they arrive: the task sleeps in xQueueReceive() with the time left until
//            the next tick as its timeout.
//   priority 2, stack 512 words.
#ifndef GAME_H
#define GAME_H

#include <stdbool.h>
#include <stdint.h>

#define GAME_PERIOD_MS     50u
#define GAME_PRIORITY      2u
#define GAME_STACK_WORDS   512u
#define GAME_QUEUE_LENGTH  16u

// Brief: hold the FSR at 180 +- 5 for 5 s. With our FSR pad, after the auto-zero, a good
// grip on the crystal reads about 30-100, so the zone is set to that range (hold is still 5 s).
#define FSR_ZONE_LO        30u          // the zone starts here (after auto-zero; brief: 175)
#define FSR_ZONE_HI        120u         // wide on purpose: a normal grab stays inside (brief: 185)
#define FSR_SAFETY         400u         // above this the gripper backs off by itself
#define HOLD_MS            5000u        // 5 s hold timer
#define OUT_OF_ZONE_MS     1500u        // must be out of the zone for 1.5 s in a row to fail:
                                        // short slips and noisy readings are forgiven
#define GRIP_STEP_US       10           // one Close/Open arrow press (small steps = fine control)

typedef enum { ST_LOCKED, ST_WELCOME, ST_ADJUST, ST_HOLD, ST_SUCCESS, ST_FAIL } game_state_t;

typedef enum { VOICE_CORRECT, VOICE_WRONG, VOICE_UNCLEAR, VOICE_NO_SPEECH, VOICE_STRANGER,
               VOICE_BYPASS     // B key on the page: unlock without the voice AI (testing)
} voice_result_t;

typedef enum {
    EV_VOICE,          // a = voice_result_t (from the laptop AI)
    EV_START,          // Start button
    EV_RESET,          // Reset / Play again
    EV_GRIP_STEP,      // a = +-us (positive = toward OPEN)
    EV_GRIP_OPEN,      // fully open
    EV_GRIP_CLOSE,     // fully closed
    EV_GRIP_TO,        // a = us
    EV_JOINT_SET,      // a = joint (act_joint_t), b = deg
    EV_JOINT_STEP,     // a = joint, b = +-deg
    EV_HOME,           // all joints home
    EV_MOTOR_TEST,     // a = speed -100..100 (manual test, not during a game)
} game_ev_type_t;

typedef struct { game_ev_type_t type; int16_t a; int16_t b; } game_ev_t;

typedef struct {
    game_state_t state;
    char         message[80];           // shown on the page
    uint32_t     hold_ms;               // time spent in the zone (HOLD)
    uint32_t     state_ms;              // time in the current state
    bool         reward_done;           // SUCCESS: the motor has finished
    uint32_t     attempts;              // voice attempts since the last unlock
} game_status_t;

bool        game_start(void);                       // create the queue and the task
bool        game_post(game_ev_type_t type, int a, int b);   // never blocks; false if the queue is full
void        game_get(game_status_t *out);           // atomic copy
const char *game_state_name(game_state_t s);
uint32_t    game_stack_free_words(void);

#endif // GAME_H
