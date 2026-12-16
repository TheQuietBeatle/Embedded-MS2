// FreeRTOSConfig.h - FreeRTOS settings for the Neural Calibrator (Pico W, RP2040).
// Based on the Raspberry Pi pico-examples FreeRTOS config, cut down to what we use.
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

// ---- Scheduler --------------------------------------------------------------------
#define configUSE_PREEMPTION                    1       // a higher-priority task runs as soon as it is ready
#define configUSE_TIME_SLICING                  1       // equal priorities share the CPU
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0
#define configUSE_TICKLESS_IDLE                 0
#define configCPU_CLOCK_HZ                      125000000
#define configTICK_RATE_HZ                      1000    // 1 tick = 1 ms, so pdMS_TO_TICKS(20) == 20
#define configMAX_PRIORITIES                    5       // 0 idle .. 4 (Wi-Fi driver task)
#define configMINIMAL_STACK_SIZE                256     // words
#define configMAX_TASK_NAME_LEN                 16
#define configUSE_16_BIT_TICKS                  0
#define configIDLE_SHOULD_YIELD                 1

// One core is enough for this project and keeps the timing easy to explain.
#define configNUMBER_OF_CORES                   1
#define configUSE_CORE_AFFINITY                 0
#define configRUN_MULTIPLE_PRIORITIES           0

// ---- Synchronisation ------------------------------------------------------------------
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             1
#define configUSE_COUNTING_SEMAPHORES           1
#define configUSE_TASK_NOTIFICATIONS            1
#define configQUEUE_REGISTRY_SIZE               8
#define configUSE_QUEUE_SETS                    0

// ---- Memory ------------------------------------------------------------------------------
#define configSUPPORT_STATIC_ALLOCATION         0
#define configSUPPORT_DYNAMIC_ALLOCATION        1
#define configTOTAL_HEAP_SIZE                   (64 * 1024)     // heap_4; the Pico W has 264 KB RAM
#define configAPPLICATION_ALLOCATED_HEAP        0

// ---- Hooks and checks -------------------------------------------------------------------
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configCHECK_FOR_STACK_OVERFLOW          2       // calls vApplicationStackOverflowHook()
#define configUSE_MALLOC_FAILED_HOOK            1       // calls vApplicationMallocFailedHook()
#define configUSE_TRACE_FACILITY                1
#define configUSE_STATS_FORMATTING_FUNCTIONS    0
#define configGENERATE_RUN_TIME_STATS           0

// ---- Software timers (needed by event groups set from other contexts and by lwIP) ---------
#define configUSE_TIMERS                        1
#define configTIMER_TASK_PRIORITY               (configMAX_PRIORITIES - 1)
#define configTIMER_QUEUE_LENGTH                10
#define configTIMER_TASK_STACK_DEPTH            1024

// ---- RP2040 port ----------------------------------------------------------------------------
#define configSUPPORT_PICO_SYNC_INTEROP         1       // SDK mutexes/semaphores work with FreeRTOS
#define configSUPPORT_PICO_TIME_INTEROP         1       // SDK sleep functions yield instead of spinning

#include <assert.h>
#define configASSERT(x)                         assert(x)

// ---- API functions included -----------------------------------------------------------------
#define INCLUDE_vTaskPrioritySet                1
#define INCLUDE_uxTaskPriorityGet               1
#define INCLUDE_vTaskDelete                     1
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_xTaskDelayUntil                 1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskGetSchedulerState          1
#define INCLUDE_xTaskGetCurrentTaskHandle       1
#define INCLUDE_uxTaskGetStackHighWaterMark     1
#define INCLUDE_xTaskGetIdleTaskHandle          1
#define INCLUDE_eTaskGetState                   1
#define INCLUDE_xTimerPendFunctionCall          1
#define INCLUDE_xTaskAbortDelay                 1
#define INCLUDE_xTaskGetHandle                  1
#define INCLUDE_xTaskResumeFromISR              1
#define INCLUDE_xQueueGetMutexHolder            1

#endif // FREERTOS_CONFIG_H
