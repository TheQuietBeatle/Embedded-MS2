// mic.h - MAX9814 electret microphone amplifier driver (analog, RP2040 ADC + DMA).
//
// Wiring: Vdd -> 3V3, GND -> GND, Out -> PIN_MIC_ADC (GP26/27/28),
//         Gain -> left floating (60 dB) or GND (50 dB) or Vdd (40 dB),
//         AR   -> left floating (attack/release ratio 1:4000).
// The module's output is centred on 1.25 V and never goes over ~2 V peak-to-peak (AGC),
// so it fits the Pico's 0-3.3 V ADC without extra parts.
//
// MS3 (FreeRTOS, no busy-waiting): the ADC runs free at exactly 16 kHz (its own clock
// divider) and DMA copies every sample into RAM. The calling task SLEEPS on a task
// notification until the DMA-complete interrupt wakes it. The CPU never polls the ADC
// and other tasks run while the samples arrive. (MS2 waited in a tight loop for each
// 62.5 us sample slot.)
//
// The ADC is shared with the FSR: only ONE task (the sensor task) may use mic_* and
// fsr_* functions, so the two never collide.
#ifndef MIC_H
#define MIC_H

#include <stdbool.h>
#include <stdint.h>
#include "FreeRTOS.h"                   // TickType_t

#define MIC_SAMPLE_RATE_HZ 16000u       // samples per second
#define MIC_ADC_MID        1551         // 1.25 V offset in ADC counts: 1.25 / 3.3 * 4095

// Set up the ADC pin, a DMA channel and its interrupt. Returns false if the pin has no ADC
// or no DMA channel is free. Does not measure anything (call mic_calibrate() from a task).
bool     mic_init(uint8_t pin);

// Capture n raw 12-bit samples (0..4095) at 16 kHz into buf. The calling task sleeps until
// they are all in (n / 16000 s). Returns false on timeout (DMA never finished).
// Must be called from a task, never from an interrupt.
bool     mic_capture(uint16_t *buf, uint32_t n, TickType_t timeout);

// Learn the DC offset and the room's background noise (~0.5 s, the task sleeps meanwhile).
// Keep quiet while it runs.
void     mic_calibrate(void);

// Room noise level measured by mic_calibrate().
uint32_t mic_noise_floor(void);

// Mean loudness (mean absolute value with the DC offset removed) of a captured buffer.
uint32_t mic_level_of(const uint16_t *buf, uint32_t n);

// One 10 ms burst (160 samples), returned as a calm meter value:
//  - the room noise (noise floor x 2) is subtracted, so a quiet room reads 0
//  - rises at once on a sound, falls back slowly (no flicker)
uint32_t mic_read_loudness(void);

// Learned DC offset in ADC counts (for turning raw samples into audio).
int32_t  mic_dc_offset(void);

#endif // MIC_H
