// main.c - MS3 Neural Calibrator, full system on FreeRTOS (Pico W).
//
// Tasks (priority: higher number runs first)
//   actuators  3   every 20 ms      servos, gripper, reward motor      (actuators.c)
//   tcpip      2   event-driven     lwIP network stack (lwIP's own)    (lwipopts.h)
//   sensors    2   every 50 ms      FSR + mic (ADC/DMA), recordings    (sensors.c)
//   game       2   events + 50 ms   state machine, LEDs                (game.c)
//   net        1   every 10 s       Wi-Fi start-up, web server         (web.c)
//   (plus the cyw43 Wi-Fi driver task and FreeRTOS's timer and idle tasks)
//
// Communication between tasks, no shared globals written by two tasks:
//   web -> game        queue of events (voice result, Start, Reset, arrows...)
//   game -> actuators  queue of commands (act_*)
//   actuators -> game  event group broadcast (ARM_IDLE, REWARD_DONE, FAIL_DONE)
//   sensors -> game/web, game -> web, actuators -> web   snapshots copied in critical sections
// No busy-waiting anywhere: every task sleeps in vTaskDelayUntil, xQueueReceive,
// ulTaskNotifyTake (mic DMA) or vTaskDelay.
#include <stdio.h>
#include "pico/stdlib.h"
#include "FreeRTOS.h"
#include "task.h"

#include "actuators.h"
#include "sensors.h"
#include "game.h"
#include "web.h"

int main(void) {
    stdio_init_all();                   // printf over USB serial

    bool ok = actuators_start()         // first: every output off / limp
           && sensors_start()
           && game_start()
           && web_start();
    if (!ok) printf("Task creation failed (FreeRTOS heap too small?)\n");

    vTaskStartScheduler();              // never returns
    for (;;) tight_loop_contents();
}
