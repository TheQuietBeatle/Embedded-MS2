// sensors.h - MS3 sensor task (FreeRTOS): FSR grip force, mic loudness, voice recording.
//
// The sensor task is the only code that touches the ADC (the FSR and the mic share it).
//   period   50 ms (vTaskDelayUntil). The FSR is smoothed over ~4 readings, so 20 Hz is
//            plenty for a human squeezing the gripper; the 5 s hold timer only needs
//            to see a change within a few tenths of a second.
//   priority 2  (below the actuators: a late sensor reading is harmless, a late servo
//            step is visible). Same level as the game task.
//   stack    512 words.
// Each period: read the FSR (~0.1 ms), then measure 10 ms of mic audio by DMA while
// the task sleeps. Values are published in a snapshot other tasks copy atomically.
// A recording (3 s, for the laptop's voice recognition) is also done here by DMA;
// the task sleeps for those 3 s and the FSR is not updated meanwhile (only happens
// in the LOCKED state, when nobody is gripping).
#ifndef SENSORS_H
#define SENSORS_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#define SENSORS_PERIOD_MS     50u
#define SENSORS_PRIORITY      2u
#define SENSORS_STACK_WORDS   512u

#define REC_SECONDS           3u        // RAM limit: 3 s x 16 kHz x 2 bytes = 96 KB
#define REC_GAIN_SHIFT        4         // 12-bit ADC -> 16-bit WAV
#define WAV_HEADER_LEN        44u

typedef enum { REC_IDLE, REC_REQUESTED, REC_RECORDING, REC_READY } rec_state_t;

typedef struct {
    uint16_t    fsr_raw;                // 0..4095
    uint16_t    fsr_units;              // 0..1000, smoothed, light touch = 0
    bool        mic_ok;                 // mic driver started
    uint32_t    mic_level;              // loudness above room noise
    uint32_t    mic_noise_floor;        // measured at start-up
    rec_state_t rec_state;              // recording status
    uint32_t    rec_id;                 // changes with every new recording
    uint32_t    readings;               // periods completed (proves the task runs)
} sensors_t;

bool sensors_start(void);               // init the FSR + mic, create the task
void sensors_get(sensors_t *out);       // atomic copy of the latest values
bool sensors_request_record(void);      // start a 3 s recording (false if busy or no mic)
// Zero the FSR: the next 0.5 s of readings become the new "0" (nothing may touch it then).
void sensors_tare(void);
// The finished WAV file (header + 16-bit mono samples). Only valid while rec_state is
// REC_READY; returns false otherwise.
bool sensors_wav(const uint8_t **data, size_t *len);
uint32_t sensors_stack_free_words(void);

#endif // SENSORS_H
