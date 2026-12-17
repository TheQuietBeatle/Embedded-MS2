// actuator_demo.c - MS3 test program for Person 1's part: the FreeRTOS actuator task.
//
// Three tasks, no busy-waiting anywhere:
//   actuators  prio 3, every 20 ms   (actuators.c)   owns servos, gripper, motor
//   sequence   prio 2, event-driven                  runs the full demo, waits on events
//   console    prio 1, polls USB every 20 ms         turns keys into actuator commands
//
// Open the USB serial monitor (115200) and press a key:
//   h  home all (start pose one joint at a time, gripper open)
//   o / c / r   gripper open / close / release (limp)
//   1..4  pick a joint (waist, shoulder, elbow, wrist pitch)
//   + / -  move the picked joint 10 deg
//   s  reward SUCCESS (motor CW)        f  reward FAIL (motor CCW 0.5 s)
//   d  full demo sequence               x  STOP everything
//   p  print status and stack use
//
// This is NOT the final main.c: Person 3's state machine will call the same act_*()
// functions (e.g. act_reward_success() on CORRECT from the voice script).
#include <stdio.h>                      // printf
#include "pico/stdlib.h"                // stdio_init_all, getchar_timeout_us

#include "FreeRTOS.h"                   // FreeRTOS core
#include "task.h"                       // tasks
#include "event_groups.h"               // xEventGroupClearBits

#include "actuators.h"                  // Person 1's actuator task

#define CONSOLE_PRIORITY   1u           // lowest: a human typing can wait
#define SEQUENCE_PRIORITY  2u           // above the console, below the actuators
#define CONSOLE_PERIOD_MS  20u          // how often the console checks for a key
#define JOG_DEG            10.0f        // + / - step

static TaskHandle_t sequence_task;      // woken by the console with a task notification

static const char *joint_name[ACT_NUM_JOINTS] = {
    "waist", "shoulder", "elbow", "wrist pitch"
};

static void print_status(void) {        // 'p'
    act_status_t s;
    actuators_get_status(&s);           // atomic copy
    printf("\n--- actuator status ---\n");
    for (int i = 0; i < ACT_NUM_JOINTS; i++)
        printf("  %-11s %6.1f deg -> %6.1f  %s\n", joint_name[i], s.joint_deg[i],
               s.joint_target[i], s.joint_powered[i] ? "" : "(limp)");
    printf("  gripper     %4u us -> %4u  %s\n", s.gripper_us, s.gripper_target_us,
           s.gripper_released ? "(limp)" : "");
    printf("  motor       %4d %%  %s\n", s.motor_speed, s.motor_busy ? "(reward run)" : "");
    EventBits_t b = xEventGroupGetBits(actuators_events());
    printf("  events      ARM_IDLE=%d MOTOR_IDLE=%d\n",
           (b & ACT_EVT_ARM_IDLE) != 0, (b & ACT_EVT_MOTOR_IDLE) != 0);
    printf("  commands    %lu done, %lu dropped\n",
           (unsigned long)s.commands_done, (unsigned long)s.commands_dropped);
    printf("  stack free  actuators %lu / %u words, sequence %lu, console %lu\n",
           (unsigned long)actuators_stack_free_words(), ACT_TASK_STACK_WORDS,
           (unsigned long)uxTaskGetStackHighWaterMark(sequence_task),
           (unsigned long)uxTaskGetStackHighWaterMark(NULL));
    printf("  heap free   %u bytes (lowest %u)\n",
           (unsigned)xPortGetFreeHeapSize(), (unsigned)xPortGetMinimumEverFreeHeapSize());
}

// Full demo, the way the state machine will use the actuators.
// Every wait is an RTOS wait: this task sleeps, the others keep running.
static void sequence(void *arg) {
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);         // sleep until 'd' is pressed

        printf("[seq] home\n");
        act_home_all();
        if (!act_wait_arm_idle(pdMS_TO_TICKS(10000))) { printf("[seq] home timed out\n"); continue; }

        printf("[seq] open gripper, reach forward\n");
        act_gripper_open();
        act_joint_to(ACT_SHOULDER, 60.0f);
        act_joint_to(ACT_ELBOW, 120.0f);
        act_wait_arm_idle(pdMS_TO_TICKS(5000));

        printf("[seq] close gripper (grab)\n");
        act_gripper_close();
        act_wait_arm_idle(pdMS_TO_TICKS(3000));

        printf("[seq] back home\n");
        act_joint_to(ACT_SHOULDER, act_home_deg[ACT_SHOULDER]);
        act_joint_to(ACT_ELBOW, act_home_deg[ACT_ELBOW]);
        act_wait_arm_idle(pdMS_TO_TICKS(5000));

        printf("[seq] reward SUCCESS (CW)\n");
        xEventGroupClearBits(actuators_events(), ACT_EVT_REWARD_DONE | ACT_EVT_FAIL_DONE);  // forget old pulses
        act_reward_success();
        printf("[seq]   -> %s\n", act_wait_reward_done(pdMS_TO_TICKS(10000)) ? "done" : "timeout");

        printf("[seq] reward FAIL (CCW 0.5 s)\n");
        act_reward_fail();
        printf("[seq]   -> %s\n", act_wait_reward_done(pdMS_TO_TICKS(10000)) ? "done" : "timeout");

        printf("[seq] finished\n");
    }
}

// Reads one key every 20 ms. getchar_timeout_us(0) returns at once if nothing was typed,
// and vTaskDelay() lets the CPU go to the other tasks in between: no busy-wait.
static void console(void *arg) {
    (void)arg;
    int joint = ACT_WAIST;              // joint moved by + / -
    float jog[ACT_NUM_JOINTS];          // the jog targets
    for (int i = 0; i < ACT_NUM_JOINTS; i++) jog[i] = act_home_deg[i];

    for (;;) {
        int ch = getchar_timeout_us(0); // no waiting
        if (ch == PICO_ERROR_TIMEOUT) { vTaskDelay(pdMS_TO_TICKS(CONSOLE_PERIOD_MS)); continue; }

        bool ok = true;                 // false = queue full
        switch (ch) {
        case 'h': ok = act_home_all();
                  for (int i = 0; i < ACT_NUM_JOINTS; i++) jog[i] = act_home_deg[i];
                  printf("home\n"); break;
        case 'o': ok = act_gripper_open();    printf("gripper open\n");    break;
        case 'c': ok = act_gripper_close();   printf("gripper close\n");   break;
        case 'r': ok = act_gripper_release(); printf("gripper release\n"); break;
        case '1': case '2': case '3': case '4':
                  joint = ch - '1'; printf("joint: %s\n", joint_name[joint]); break;
        case '+': case '-':
                  jog[joint] += (ch == '+') ? JOG_DEG : -JOG_DEG;
                  if (jog[joint] < ACT_JOINT_MIN_DEG) jog[joint] = ACT_JOINT_MIN_DEG;
                  if (jog[joint] > ACT_JOINT_MAX_DEG) jog[joint] = ACT_JOINT_MAX_DEG;
                  ok = act_joint_to((act_joint_t)joint, jog[joint]);
                  printf("%s -> %.0f deg\n", joint_name[joint], jog[joint]); break;
        case 's': ok = act_reward_success(); printf("reward SUCCESS\n"); break;
        case 'f': ok = act_reward_fail();    printf("reward FAIL\n");    break;
        case 'x': ok = act_stop_all();       printf("STOP ALL\n");       break;
        case 'd': xTaskNotifyGive(sequence_task); printf("demo sequence\n"); break;
        case 'p': print_status(); break;
        default:  break;                // ignore other keys (and CR/LF)
        }
        if (!ok) printf("!! actuator queue full, command dropped\n");
    }
}

int main(void) {
    stdio_init_all();                   // printf over USB serial

    if (!actuators_start()) {           // hardware off, queue + events + task created
        printf("actuators_start failed (heap)\n");
        for (;;) tight_loop_contents(); // nothing can run without the scheduler anyway
    }
    xTaskCreate(sequence, "sequence", 512, NULL, SEQUENCE_PRIORITY, &sequence_task);
    xTaskCreate(console,  "console",  512, NULL, CONSOLE_PRIORITY,  NULL);

    printf("\n=== Neural Calibrator - MS3 actuator task demo (FreeRTOS) ===\n"
           "h home | o/c/r gripper | 1-4 joint, +/- move | s/f reward | d demo | x stop | p status\n");

    vTaskStartScheduler();              // never returns
    return 0;
}
