cmake_minimum_required(VERSION 3.13)    # oldest CMake version that can build this

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)   # build/compile_commands.json for the editor

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================

set(PICO_BOARD pico_w CACHE STRING "Board type")        # Raspberry Pi Pico W

include(pico_sdk_import.cmake)          # finds the Pico SDK; must come before project()

# ---- FreeRTOS kernel (MS3) --------------------------------------------------------------
# Uses FREERTOS_KERNEL_PATH if you set it (CMake option or environment variable).
# Otherwise CMake downloads Raspberry Pi's FreeRTOS-Kernel (needs git) into the build
# folder the first time you configure. Nothing to install by hand.
if (NOT FREERTOS_KERNEL_PATH AND DEFINED ENV{FREERTOS_KERNEL_PATH})
    set(FREERTOS_KERNEL_PATH $ENV{FREERTOS_KERNEL_PATH})
endif()
if (NOT FREERTOS_KERNEL_PATH)
    include(FetchContent)
    FetchContent_Declare(freertos_kernel
        GIT_REPOSITORY https://github.com/raspberrypi/FreeRTOS-Kernel.git
        GIT_TAG        4f7299d6ea746b27a9dd19e87af568e34bd65b15   # pinned so every team member builds the same kernel
        SOURCE_SUBDIR  do-not-add       # download only; the RP2040 import file below adds it
    )
    FetchContent_MakeAvailable(freertos_kernel)
    set(FREERTOS_KERNEL_PATH ${freertos_kernel_SOURCE_DIR})
endif()
include(${FREERTOS_KERNEL_PATH}/portable/ThirdParty/GCC/RP2040/FreeRTOS_Kernel_import.cmake)

project(ms03_neural_calibrator C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

# ---- Person 1: actuator task demo ------------------------------------------------------
# Builds ms03_actuator_demo.uf2: the FreeRTOS actuator task driven from the serial monitor.
add_executable(ms03_actuator_demo
    actuator_demo.c                     # demo tasks (console + sequence)
    actuators.c                         # actuator task, queue, events
    rtos_hooks.c                        # stack overflow / heap hooks
    servo.c                             # arm servo driver
    gripper.c                           # gripper driver
    motor.c                             # reward motor driver
)
target_include_directories(ms03_actuator_demo PRIVATE ${CMAKE_CURRENT_LIST_DIR})  # our headers + FreeRTOSConfig.h
target_link_libraries(ms03_actuator_demo
    pico_stdlib                         # GPIO, timers, stdio
    hardware_pwm                        # servos, motor speed
    hardware_clocks                     # clock_get_hz() for the PWM dividers
    FreeRTOS-Kernel                     # the RTOS
    FreeRTOS-Kernel-Heap4               # pvPortMalloc / vPortFree
)
pico_enable_stdio_usb(ms03_actuator_demo 1)             # USB serial on
pico_enable_stdio_uart(ms03_actuator_demo 0)            # UART serial off
pico_add_extra_outputs(ms03_actuator_demo)              # .uf2 to drag onto the Pico

# ---- The full MS3 system ---------------------------------------------------------------------
# Builds ms03_neural_calibrator.uf2: all tasks (actuators, sensors, game, Wi-Fi + web page).
# Copy wifi_config.example.h to wifi_config.h to join a router; by default the Pico starts
# its own network "NeuralCalibrator" (password robotarm123) -> http://192.168.4.1
add_executable(ms03_neural_calibrator
    main.c                              # creates the tasks, starts the scheduler
    actuators.c                         # actuator task (servos, gripper, motor)
    sensors.c                           # sensor task (FSR, mic, recording)
    game.c                              # game task (state machine, LEDs)
    web.c                               # net task + web server (lwIP)
    rtos_hooks.c                        # stack overflow / heap hooks
    dhcp_server.c                       # IP addresses on the Pico's own network
    servo.c gripper.c motor.c           # actuator drivers
    fsr.c mic.c leds.c                  # sensor and LED drivers
)
target_include_directories(ms03_neural_calibrator PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(ms03_neural_calibrator
    pico_stdlib
    pico_cyw43_arch_lwip_sys_freertos   # Wi-Fi + lwIP running as FreeRTOS tasks
    hardware_pwm
    hardware_adc
    hardware_dma                        # mic samples by DMA (no busy-wait)
    hardware_clocks
    FreeRTOS-Kernel
    FreeRTOS-Kernel-Heap4
)
pico_enable_stdio_usb(ms03_neural_calibrator 1)
pico_enable_stdio_uart(ms03_neural_calibrator 0)
pico_add_extra_outputs(ms03_neural_calibrator)
