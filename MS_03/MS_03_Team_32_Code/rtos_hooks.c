// rtos_hooks.c - FreeRTOS error hooks (needed by FreeRTOSConfig.h).
// Link this file into every FreeRTOS program of the project.
#include <stdio.h>                      // printf
#include "FreeRTOS.h"                   // FreeRTOS core
#include "task.h"                       // TaskHandle_t, taskDISABLE_INTERRUPTS

#include "pins.h"                       // LED pins
#include "hardware/gpio.h"              // gpio_put
#include "hardware/watchdog.h"          // watchdog_reboot

static void fatal(void) {               // stop everything, red LED on
    taskDISABLE_INTERRUPTS();           // nothing else may run
    gpio_init(PIN_LED_RED);             // take the red LED as plain GPIO
    gpio_set_dir(PIN_LED_RED, GPIO_OUT);
    gpio_put(PIN_LED_RED, 1);           // red = RTOS fault
    watchdog_reboot(0, 0, 500);         // restart in 0.5 s instead of staying dead
    for (;;) { __asm volatile ("wfi"); }    // sleep until the restart
}

// A task used more stack than it was given (configCHECK_FOR_STACK_OVERFLOW = 2).
void vApplicationStackOverflowHook(TaskHandle_t task, char *name) {
    (void)task;
    printf("\n!!! stack overflow in task '%s'\n", name);
    fatal();
}

// pvPortMalloc() failed: configTOTAL_HEAP_SIZE is too small.
void vApplicationMallocFailedHook(void) {
    printf("\n!!! FreeRTOS heap exhausted\n");
    fatal();
}
