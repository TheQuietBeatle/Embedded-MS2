// sensors.c - MS3 sensor task (FreeRTOS). See sensors.h.
//
// Each 50 ms period: one FSR reading (minus the tare offset), then 10 ms of mic audio
// for the loudness meter, then publish everything in `snap`. When the web asks for a
// recording, the task records 3 s by DMA into `wav`, which the laptop downloads.
// The ADC is shared by the FSR and the mic; only this task uses it, so they never clash.
#include "sensors.h"

#include <string.h>                     // memcpy
#include <stdio.h>                      // printf
#include "FreeRTOS.h"
#include "task.h"

#include "pins.h"
#include "fsr.h"                        // force sensor driver
#include "mic.h"                        // microphone driver (DMA)
#include "actuators.h"                  // act_wait_arm_idle()

#define REC_SAMPLES (REC_SECONDS * MIC_SAMPLE_RATE_HZ)  // 48 000

static TaskHandle_t task;
static sensors_t    snap;               // published values (critical section)
static volatile bool rec_request;       // set by the web, taken by the task
static volatile bool tare_request = true;   // zero the FSR at start-up (and on each Start)
static uint16_t     fsr_zero;           // resting FSR reading, subtracted from every value
static uint32_t     tare_sum, tare_n;   // averaging the resting value
static uint8_t      wav[WAV_HEADER_LEN + REC_SAMPLES * 2u] __attribute__((aligned(4)));  // 96 KB

static void put_le16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put_le32(uint8_t *p, uint32_t v) { put_le16(p, (uint16_t)v); put_le16(p + 2, (uint16_t)(v >> 16)); }

// put_le16/put_le32 write numbers low byte first, as the WAV format requires.
static void wav_write_header(void) {    // standard 44-byte header, 16-bit mono PCM
    const uint32_t data_len = REC_SAMPLES * 2u;
    memcpy(wav, "RIFF", 4);  put_le32(wav + 4, 36u + data_len);
    memcpy(wav + 8, "WAVEfmt ", 8);
    put_le32(wav + 16, 16);  put_le16(wav + 20, 1);  put_le16(wav + 22, 1);
    put_le32(wav + 24, MIC_SAMPLE_RATE_HZ);  put_le32(wav + 28, MIC_SAMPLE_RATE_HZ * 2u);
    put_le16(wav + 32, 2);   put_le16(wav + 34, 16);
    memcpy(wav + 36, "data", 4);  put_le32(wav + 40, data_len);
}

static void set_rec_state(rec_state_t s) {
    taskENTER_CRITICAL();
    snap.rec_state = s;
    if (s == REC_READY) snap.rec_id++;  // new id: the browser/laptop fetches the new file
    taskEXIT_CRITICAL();
}

// 3 s by DMA straight into the WAV buffer, then converted in place to 16-bit audio.
static void record(void) {
    set_rec_state(REC_RECORDING);
    printf("[sensors] recording %u s\n", REC_SECONDS);
    uint16_t *raw = (uint16_t *)(wav + WAV_HEADER_LEN);  // raw ADC values first...
    if (!mic_capture(raw, REC_SAMPLES, pdMS_TO_TICKS(REC_SECONDS * 1000u + 1000u))) {  // task sleeps 3 s
        printf("[sensors] recording failed (DMA timeout)\n");
        set_rec_state(REC_IDLE);
        return;
    }
    int16_t *out = (int16_t *)raw;      // ...then turned into signed audio in the same place
    int64_t total = 0;                  // this recording's own DC offset (exact average)
    for (uint32_t i = 0; i < REC_SAMPLES; i++) total += raw[i];
    int32_t dc = (int32_t)(total / REC_SAMPLES);
    for (uint32_t i = 0; i < REC_SAMPLES; i++) {
        int32_t v = ((int32_t)raw[i] - dc) << REC_GAIN_SHIFT;   // remove the offset, scale to 16 bits
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        out[i] = (int16_t)v;
    }
    wav_write_header();
    set_rec_state(REC_READY);
    printf("[sensors] recording ready\n");
}

static void sensors_task(void *arg) {
    (void)arg;
    bool mic_ok = mic_init(PIN_MIC_ADC);
    // Measure the room noise only after the arm has homed: servos buzz while they power up.
    vTaskDelay(pdMS_TO_TICKS(500));     // let the game task send "home all"
    act_wait_arm_idle(pdMS_TO_TICKS(6000));
    if (mic_ok) mic_calibrate();        // ~0.6 s, sleeping: keep quiet at power-up
    taskENTER_CRITICAL();
    snap.mic_ok = mic_ok;
    snap.mic_noise_floor = mic_ok ? mic_noise_floor() : 0;
    taskEXIT_CRITICAL();
    printf("[sensors] mic %s, room noise %lu\n", mic_ok ? "OK (ADC+DMA)" : "FAILED",
           (unsigned long)snap.mic_noise_floor);

    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        if (rec_request) {              // web / laptop asked for a recording
            rec_request = false;
            record();                   // sleeps 3 s
            last_wake = xTaskGetTickCount();     // don't try to catch up the missed periods
        }

        uint16_t raw   = fsr_read_raw();         // a few us
        uint16_t units = fsr_read_smooth();      // 16 conversions, smoothed
        if (tare_request) {             // zero: average 10 readings (0.5 s) of the untouched sensor
            if (tare_n == 0) tare_sum = 0;
            tare_sum += units;
            if (++tare_n >= 10) {
                fsr_zero = (uint16_t)(tare_sum / tare_n);
                tare_n = 0;
                tare_request = false;
                printf("[sensors] FSR zeroed at %u\n", fsr_zero);
            }
        }
        units = units > fsr_zero ? units - fsr_zero : 0;    // resting sensor = 0
        uint32_t loud  = mic_ok ? mic_read_loudness() : 0;   // 10 ms by DMA, task sleeps

        taskENTER_CRITICAL();
        snap.fsr_raw = raw;
        snap.fsr_units = units;
        snap.mic_level = loud;
        snap.readings++;
        taskEXIT_CRITICAL();

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SENSORS_PERIOD_MS));
    }
}

bool sensors_start(void) {
    fsr_init(PIN_FSR_ADC);
    snap.rec_state = REC_IDLE;
    return xTaskCreate(sensors_task, "sensors", SENSORS_STACK_WORDS, NULL,
                       SENSORS_PRIORITY, &task) == pdPASS;
}

void sensors_get(sensors_t *out) {
    taskENTER_CRITICAL();
    *out = snap;
    taskEXIT_CRITICAL();
}

void sensors_tare(void) { tare_n = 0; tare_request = true; }

bool sensors_request_record(void) {
    bool ok = false;
    taskENTER_CRITICAL();
    if (snap.mic_ok && (snap.rec_state == REC_IDLE || snap.rec_state == REC_READY)) {
        snap.rec_state = REC_REQUESTED;  // the page shows "recording" at once
        rec_request = true;
        ok = true;
    }
    taskEXIT_CRITICAL();
    return ok;
}

bool sensors_wav(const uint8_t **data, size_t *len) {
    sensors_t s;
    sensors_get(&s);
    if (s.rec_state != REC_READY) return false;
    *data = wav;
    *len = sizeof wav;
    return true;
}

uint32_t sensors_stack_free_words(void) {
    return task ? (uint32_t)uxTaskGetStackHighWaterMark(task) : 0u;
}
