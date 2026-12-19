# Code notes: Neural Calibrator (MS3, Team 32)

This file explains how the firmware is put together. Each source file also starts with a
comment block covering the same ground for that file.

## The big picture

The Raspberry Pi Pico W runs **FreeRTOS**. Each part of the station has its own task, and
the tasks only talk through FreeRTOS objects (queues, an event group, and snapshots copied
in critical sections). No task busy-waits: each one sleeps until its period comes round,
a message arrives, or a DMA transfer finishes.

```
 laptop AI / browser
        |  HTTP (Wi-Fi)
        v
  net task + lwIP thread (web.c)
        |  game_post()  -> game queue
        v
  game task (game.c) -------- act_*() --> actuator queue --> actuator task (actuators.c)
        ^   reads FSR snapshot                                   |  servos, gripper, DC motor
        |                                                        |
  sensor task (sensors.c)                          event group: ARM_IDLE, REWARD_DONE, FAIL_DONE
     FSR + microphone (ADC, DMA)                                 |
                                                                 +--> game task
```

| Task | Priority | Period | Job | File |
|---|---|---|---|---|
| actuators | 3 (highest) | 20 ms | Moves the servos step by step, drives the gripper, times the reward motor | `actuators.c` |
| sensors | 2 | 50 ms | Reads the FSR, measures mic loudness, records 3 s of audio on request | `sensors.c` |
| game | 2 | events + 50 ms tick | State machine, LEDs, watchdog | `game.c` |
| net | 1 (lowest) | 10 s | Starts Wi-Fi and the web server | `web.c` |

The actuators get the highest priority because a late servo step makes the arm visibly
jerky, while a late page refresh doesn't matter.

## Game flow (state machine)

```
LOCKED --voice CORRECT--> WELCOME --Start--> ADJUST --FSR in zone--> HOLD
HOLD --5 s in the zone--> SUCCESS (green LED, motor CW, reward drops)
HOLD --out of the zone 1.5 s--> FAIL (LEDs flash, motor CCW, gripper opens) --> LOCKED
Reset from any state --> LOCKED
```

| State | LED | What happens |
|---|---|---|
| LOCKED | off | The page shows the riddle. The laptop AI listens for the answer. |
| WELCOME | off | Unlocked. Waiting for Start. |
| ADJUST | red | The FSR is zeroed, and the player closes the gripper on the crystal. |
| HOLD | yellow | Keep the force between `FSR_ZONE_LO` and `FSR_ZONE_HI` for 5 s. |
| SUCCESS | green | The motor turns CW to release the reward. |
| FAIL | red/yellow flash | The motor turns CCW, the gripper opens, and the game returns to LOCKED. |

The voice results WRONG, UNCLEAR, NO_SPEECH and STRANGER keep the game in LOCKED and show a
message on the page.

## File map

| File | What it is |
|---|---|
| `main.c` | Creates the four tasks and starts the scheduler. |
| `game.c/.h` | State machine. **The tuning values are in `game.h`.** |
| `actuators.c/.h` | Actuator task, command queue and the home pose. |
| `sensors.c/.h` | Sensor task, FSR tare, WAV recording. |
| `web.c/.h` | Wi-Fi (joins a network or starts its own), HTTP server, JSON state. |
| `page.html` → `make_page.py` → `page_html.h` | Dashboard page. Edit `page.html`, then run `python make_page.py`. |
| `servo.c`, `gripper.c`, `motor.c`, `fsr.c`, `mic.c`, `leds.c` | Hardware drivers, one per part. |
| `pins.h` | Every GPIO pin in one place. |
| `rtos_hooks.c` | FreeRTOS error hooks (out of memory, stack overflow). Each one restarts the Pico through the watchdog. |
| `FreeRTOSConfig.h`, `lwipopts.h` | Settings for the RTOS and the network stack. |
| `actuator_demo.c` | Separate test program (`ms03_actuator_demo`) for the arm alone, driven over USB serial. |
| `dhcp_server.c/.h` | Hands out IP addresses when the Pico runs its own Wi-Fi. |

## Pins

| Part | Pin |
|---|---|
| Waist, shoulder, elbow servos (MG996R) | GP0, GP1, GP4 |
| Wrist pitch servo (MG90S) | GP14 |
| Gripper servo (MG90S) | GP15 |
| L298N (IN1, IN2, ENA) → DC reward motor | GP16, GP17, GP18 |
| Red / green / yellow LEDs | GP6, GP7, GP8 |
| FSR (with 10 kΩ divider) | GP26 (ADC0) |
| MAX9814 microphone | GP27 (ADC1) |

## Values you may want to change

| Setting | File | Now | Meaning |
|---|---|---|---|
| `FSR_ZONE_LO` / `FSR_ZONE_HI` | game.h | 30 / 120 | Green zone for the grip force |
| `HOLD_MS` | game.h | 5000 | How long to hold the zone |
| `OUT_OF_ZONE_MS` | game.h | 1500 | Time out of the zone before FAIL |
| `GRIP_STEP_US` | game.h | 10 | Size of one gripper arrow press |
| `FSR_GAIN`, `FSR_DEADBAND` | fsr.h / fsr.c | 3, 10 | FSR sensitivity and noise cut-off |
| `ACT_HOME_*` | actuators.h | 90/155/125/90 | Start pose of the arm |
| `GRIPPER_OPEN_US` | gripper.h | 1900 | Gripper fully open |
| `REWARD_RELEASE_MS`, `FAIL_CUE_MS` | motor.h | 500, 500 | How long the DC motor turns |
| `RIDDLE_TEXT` | web.c | "echo" riddle | Must match `voice_unlock.py --answer` |

After any change, rebuild and copy `build/ms03_neural_calibrator.uf2` to the Pico.

## Design choices worth knowing

- **One owner per piece of hardware.** Only the actuator task drives motors and servos,
  only the sensor task uses the ADC, and only the game task sets the LEDs. Other tasks ask
  through a queue, so two tasks never fight over a pin.
- **Snapshots, not shared variables.** Each task publishes a copy of its values inside a
  short critical section, and readers copy the whole struct the same way. That means a
  reader never sees half-updated data.
- **DMA for the microphone.** The ADC fills a buffer at 16 kHz by itself. The sensor task
  sleeps until the DMA interrupt wakes it with a task notification, so no polling loop is
  needed.
- **The web code never touches hardware.** The HTTP callbacks run in lwIP's thread. They
  only post events (`game_post`, which never blocks) and read snapshots. The game task
  decides whether a button is allowed in the current state.
- **Watchdog.** The game task feeds a 3 s watchdog every tick. If anything freezes, the
  Pico restarts itself, and the page's uptime counter shows it.
- **Speech and voiceprint run on the laptop.** The Pico records the audio, and
  `AI_Laptop/voice_unlock.py` downloads it (`/audio.wav`). It runs Vosk speech recognition
  and the voiceprint check, then sends the result back (`/unlock?result=...`).

## Web API (all GET)

| Path | Does |
|---|---|
| `/` | Dashboard page |
| `/state` | Full state as JSON |
| `/record`, `/audio.wav` | Start a 3 s recording; download it |
| `/unlock?result=correct\|wrong\|unclear\|no_speech\|stranger` | Voice result from the laptop |
| `/start`, `/reset`, `/home` | Game buttons |
| `/step?servo=K&delta=D`, `/set?servo=K&angle=N`, `/grip?do=open\|close` | Manual arm control |
| `/motor?dir=1\|-1\|0` | Reward motor test (only in LOCKED / WELCOME) |
