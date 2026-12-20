// game.c - MS3 game task: the Neural Calibrator state machine. See game.h for the diagram.
//
// How it is organised:
//   enter(s)  - the ENTRY ACTIONS of each state (LEDs, message, motor / gripper commands).
//               Every state change goes through here, so each state is set up in one place.
//   handle(e) - EVENTS from the web task (voice result, buttons). Each one is checked
//               against the current state, e.g. Start only works in WELCOME.
//   tick()    - every 50 ms: checks the FSR snapshot and the timers (5 s hold, 1.5 s grace,
//               end of the motor cue) and feeds the watchdog.
// Only this task changes `state`; other tasks read the copy published at the end of tick().
#include "game.h"

#include <stdio.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "event_groups.h"

#include "pins.h"
#include "hardware/watchdog.h"              // restarts the Pico if the game task ever freezes
#include "leds.h"
#include "gripper.h"                    // GRIPPER_OPEN_US / GRIPPER_CLOSE_US
#include "actuators.h"                  // act_*() commands and broadcast events
#include "sensors.h"                    // FSR snapshot

static QueueHandle_t queue;
static TaskHandle_t  task;
static game_status_t pub;               // published copy (critical section)

// ---- Owned by the game task -------------------------------------------------------------
static game_state_t state = ST_LOCKED;
static TickType_t   state_since;        // tick the current state started
static TickType_t   zone_since;         // HOLD: tick we entered the zone
static TickType_t   out_since;          // HOLD: tick we left the zone (0 = in the zone)
static bool         reward_done;
static uint32_t     attempts;
static char         message[80];

static const char *const names[] = { "LOCKED", "WELCOME", "ADJUST", "HOLD", "SUCCESS", "FAIL" };
const char *game_state_name(game_state_t s) { return (unsigned)s < 6u ? names[s] : "?"; }

static uint32_t ms_since(TickType_t t) { return (uint32_t)((xTaskGetTickCount() - t) * portTICK_PERIOD_MS); }

static void say(const char *m) { strncpy(message, m, sizeof message - 1); message[sizeof message - 1] = 0; }

// ---- Transitions (entry actions) ----------------------------------------------------------
static void enter(game_state_t s) {
    printf("[game] %s -> %s\n", game_state_name(state), game_state_name(s));
    state = s;
    state_since = xTaskGetTickCount();
    EventGroupHandle_t ev = actuators_events();
    switch (s) {
    case ST_LOCKED:
        leds_off();
        attempts = 0;
        break;
    case ST_WELCOME:
        leds_off();
        say("Interface unlocked. Press Start.");
        break;
    case ST_ADJUST:
        sensors_tare();                 // gripper is open at Start: zero the FSR now
        leds_set(255, 0, 0);            // brief: Adjustment mode = red
        say("Close the gripper on the crystal until the meter is in the green zone.");
        break;
    case ST_HOLD:
        leds_set(0, 255, 0);            // yellow (leds_set order: red, yellow, green; brief says blue, our board has yellow)
        zone_since = xTaskGetTickCount();
        out_since = 0;
        say("In the zone - hold it for 5 seconds!");
        break;
    case ST_SUCCESS:
        leds_set(0, 0, 255);            // green
        reward_done = false;
        xEventGroupClearBits(ev, ACT_EVT_REWARD_DONE | ACT_EVT_FAIL_DONE);  // forget old pulses
        act_reward_success();           // motor CW: release the reward
        say("Calibrated! Releasing your reward...");
        break;
    case ST_FAIL:
        xEventGroupClearBits(ev, ACT_EVT_REWARD_DONE | ACT_EVT_FAIL_DONE);
        act_reward_fail();              // motor CCW for FAIL_CUE_MS (0.5 s)
        act_gripper_open();             // brief: the gripper opens fully
        say("TRY AGAIN - the grip left the zone.");
        break;
    }
}

// ---- Events ------------------------------------------------------------------------------------
static bool manual_allowed(void) {      // joints / gripper buttons
    return state == ST_WELCOME || state == ST_ADJUST || state == ST_HOLD;
}

static void handle(const game_ev_t *e) {
    act_status_t a;
    actuators_get_status(&a);
    switch (e->type) {
    case EV_VOICE:
        if (state != ST_LOCKED) break;  // only matters while locked
        attempts++;
        switch ((voice_result_t)e->a) {
        case VOICE_CORRECT:   enter(ST_WELCOME); break;
        case VOICE_BYPASS:    enter(ST_WELCOME);       // same unlock, but say so on the page
                              say("Unlocked with the B key (voice AI skipped). Press Start."); break;
        case VOICE_WRONG:     say("Wrong answer. Try again."); break;
        case VOICE_UNCLEAR:   say("Didn't catch that clearly. Please say it again."); break;
        case VOICE_NO_SPEECH: say("No speech heard. Speak closer to the microphone."); break;
        case VOICE_STRANGER:  say("Voice not recognised. Only the registered calibrator can unlock."); break;
        }
        break;
    case EV_START:
        if (state == ST_WELCOME) enter(ST_ADJUST);
        break;
    case EV_RESET:
        act_stop_all();                 // stop anything still moving / turning
        act_gripper_open();             // let go of the crystal
        say("System reset. Solve the riddle to unlock.");
        enter(ST_LOCKED);
        break;
    case EV_GRIP_STEP:
        if (manual_allowed()) act_gripper_to_us((uint16_t)(a.gripper_target_us + e->a));
        break;
    case EV_GRIP_OPEN:  if (manual_allowed()) act_gripper_open();  break;
    case EV_GRIP_CLOSE: if (manual_allowed()) act_gripper_close(); break;
    case EV_GRIP_TO:    if (manual_allowed()) act_gripper_to_us((uint16_t)e->a); break;
    case EV_JOINT_SET:
        if (manual_allowed() && e->a >= 0 && e->a < ACT_NUM_JOINTS) act_joint_to((act_joint_t)e->a, (float)e->b);
        break;
    case EV_JOINT_STEP:
        if (manual_allowed() && e->a >= 0 && e->a < ACT_NUM_JOINTS)
            act_joint_to((act_joint_t)e->a, a.joint_target[e->a] + (float)e->b);
        break;
    case EV_HOME:
        if (state != ST_HOLD && state != ST_SUCCESS && state != ST_FAIL) act_home_all();
        break;
    case EV_MOTOR_TEST:                 // test button: only outside the game itself
        if (state == ST_LOCKED || state == ST_WELCOME) {
            act_cmd_t c = { .type = e->a == 0 ? ACT_CMD_MOTOR_STOP
                                    : (e->a > 0 ? ACT_CMD_REWARD_SUCCESS : ACT_CMD_REWARD_FAIL) };
            actuators_send(&c, 0);
        }
        break;
    }
}

// ---- Periodic tick ------------------------------------------------------------------------------
static void tick(void) {
    watchdog_update();                  // "still alive" - if this stops for 3 s the Pico restarts
    sensors_t s;
    sensors_get(&s);
    bool in_zone = s.fsr_units >= FSR_ZONE_LO && s.fsr_units <= FSR_ZONE_HI;
    EventBits_t bits = xEventGroupGetBits(actuators_events());

    switch (state) {
    case ST_LOCKED:
    case ST_WELCOME:
        break;
    case ST_ADJUST:
        if (s.fsr_units >= FSR_SAFETY) {            // squeezing far too hard: back off by itself
            act_status_t a;
            actuators_get_status(&a);
            act_gripper_to_us((uint16_t)(a.gripper_us + (GRIPPER_OPEN_US > GRIPPER_CLOSE_US ? 1 : -1) * 3 * GRIP_STEP_US));
            say("Too hard! The gripper backed off - close it more gently.");
        } else if (in_zone) {
            enter(ST_HOLD);
        }
        break;
    case ST_HOLD:
        // Leaving the zone does not fail at once: the grip must stay out for OUT_OF_ZONE_MS
        // in a row. out_since = 0 means "inside"; otherwise it is when we left.
        if (in_zone) {
            out_since = 0;
        } else if (out_since == 0) {
            out_since = xTaskGetTickCount();        // just left the zone: start the grace time
        } else if (ms_since(out_since) >= OUT_OF_ZONE_MS) {
            enter(ST_FAIL);
            break;
        }
        if (ms_since(zone_since) >= HOLD_MS) enter(ST_SUCCESS);   // 5 s since the zone was first reached
        break;
    case ST_SUCCESS:
        if (!reward_done && (bits & ACT_EVT_REWARD_DONE)) {
            xEventGroupClearBits(actuators_events(), ACT_EVT_REWARD_DONE);
            reward_done = true;
            say("Reward released! Press Play again.");
        }
        break;
    case ST_FAIL: {
        bool on = (ms_since(state_since) / 250u) % 2u == 0u;     // brief: flash red / yellow
        leds_set(on ? 255 : 0, on ? 0 : 255, 0);
        if (bits & ACT_EVT_FAIL_DONE) {             // the CCW cue is over: reset
            xEventGroupClearBits(actuators_events(), ACT_EVT_FAIL_DONE);
            leds_off();
            enter(ST_LOCKED);
            say("TRY AGAIN - solve the riddle to unlock.");
        }
        break;
    }
    }

    taskENTER_CRITICAL();               // publish for the web page
    pub.state = state;
    memcpy(pub.message, message, sizeof pub.message);
    pub.hold_ms = state == ST_HOLD ? ms_since(zone_since) : (state == ST_SUCCESS ? HOLD_MS : 0);
    pub.state_ms = ms_since(state_since);
    pub.reward_done = reward_done;
    pub.attempts = attempts;
    taskEXIT_CRITICAL();
}

static void game_task(void *arg) {
    (void)arg;
    leds_init(PIN_LED_RED, PIN_LED_YELLOW, PIN_LED_GREEN);
    watchdog_enable(3000, true);        // 3 s: fed every tick (50 ms); paused while a debugger halts the CPU
    act_home_all();                     // start pose one joint at a time, gripper open
    say("Solve the riddle: say the answer into the microphone.");
    enter(ST_LOCKED);

    // One loop does both jobs without busy-waiting: sleep on the queue with a timeout equal to
    // the time left until the next tick. An event wakes the task at once; no event means the
    // timeout expired, so it is time for tick().
    TickType_t next = xTaskGetTickCount() + pdMS_TO_TICKS(GAME_PERIOD_MS);
    for (;;) {
        TickType_t now = xTaskGetTickCount();
        TickType_t wait = (int32_t)(next - now) > 0 ? next - now : 0;
        game_ev_t e;
        if (xQueueReceive(queue, &e, wait) == pdTRUE) {   // SLEEP until an event or the next tick
            handle(&e);
            continue;                   // more events may be waiting; the tick comes when due
        }
        tick();
        next += pdMS_TO_TICKS(GAME_PERIOD_MS);
        if ((int32_t)(next - xTaskGetTickCount()) <= 0) next = xTaskGetTickCount() + pdMS_TO_TICKS(GAME_PERIOD_MS);  // fell behind: don't catch up in a burst
    }
}

bool game_start(void) {
    queue = xQueueCreate(GAME_QUEUE_LENGTH, sizeof(game_ev_t));
    if (!queue) return false;
    return xTaskCreate(game_task, "game", GAME_STACK_WORDS, NULL, GAME_PRIORITY, &task) == pdPASS;
}

bool game_post(game_ev_type_t type, int a, int b) {
    if (!queue) return false;
    game_ev_t e = { .type = type, .a = (int16_t)a, .b = (int16_t)b };
    return xQueueSend(queue, &e, 0) == pdTRUE;   // never blocks (also safe from the lwIP thread)
}

void game_get(game_status_t *out) {
    taskENTER_CRITICAL();
    *out = pub;
    taskEXIT_CRITICAL();
}

uint32_t game_stack_free_words(void) {
    return task ? (uint32_t)uxTaskGetStackHighWaterMark(task) : 0u;
}
