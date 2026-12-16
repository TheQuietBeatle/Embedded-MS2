// mic.c - MAX9814 microphone driver, ADC + DMA, FreeRTOS friendly. See mic.h.
#include "mic.h"                        // our own public interface

#include "FreeRTOS.h"                   // FreeRTOS core
#include "task.h"                       // task notifications

#include "hardware/adc.h"               // ADC, its FIFO and clock divider
#include "hardware/dma.h"               // DMA channel
#include "hardware/irq.h"               // DMA interrupt

#define ADC_CLOCK_HZ       48000000u    // the ADC runs from the 48 MHz USB clock
#define BURST_SAMPLES      160u         // 10 ms at 16 kHz, for the loudness meter
#define CAL_BURSTS         50u          // 50 x 10 ms = 0.5 s of room noise
#define FLOOR_MARGIN       2u           // ignore anything below 2x the background noise
#define RELEASE_SHIFT      3u           // meter falls 1/8 of the way per call (slow release)

static uint8_t       mic_input;         // ADC input (GP26 = 0, GP27 = 1, GP28 = 2)
static int           dma_ch = -1;       // claimed DMA channel
static TaskHandle_t  waiting;           // task sleeping in mic_capture()
static int32_t       dc = MIC_ADC_MID;  // measured DC offset in counts
static uint32_t      noise_floor;       // room background level
static uint32_t      loud_smooth;       // last meter value
static uint16_t      burst[BURST_SAMPLES];  // buffer for one meter burst

// DMA finished: stop the ADC and wake the waiting task.
static void dma_done_isr(void) {
    if (dma_ch < 0 || !dma_channel_get_irq1_status((uint)dma_ch)) return;  // not ours (shared IRQ)
    dma_channel_acknowledge_irq1((uint)dma_ch);         // clear the interrupt
    adc_run(false);                     // stop free-running conversions
    BaseType_t woken = pdFALSE;         // did we wake a higher-priority task?
    if (waiting) vTaskNotifyGiveFromISR(waiting, &woken);   // wake mic_capture()
    portYIELD_FROM_ISR(woken);          // switch to it straight away if needed
}

bool mic_init(uint8_t pin) {
    if (pin < 26u || pin > 28u) return false;           // only GP26-28 reach the ADC
    mic_input = (uint8_t)(pin - 26u);   // GP26 -> 0, GP27 -> 1, GP28 -> 2
    adc_init();                         // power up the ADC (harmless if the FSR did it)
    adc_gpio_init(pin);                 // analog pin: digital input off

    dma_ch = dma_claim_unused_channel(false);           // any free channel
    if (dma_ch < 0) return false;       // none left
    dma_channel_set_irq1_enabled((uint)dma_ch, true);   // IRQ1: the Wi-Fi driver may use IRQ0
    irq_add_shared_handler(DMA_IRQ_1, dma_done_isr, PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY);
    irq_set_enabled(DMA_IRQ_1, true);   // interrupts on
    return true;
}

bool mic_capture(uint16_t *buf, uint32_t n, TickType_t timeout) {
    if (dma_ch < 0 || n == 0) return false;             // not initialised

    adc_select_input(mic_input);        // the FSR may have selected another input
    adc_fifo_setup(true,                // results go into the FIFO...
                   true,                // ...and request DMA
                   1,                   // DREQ as soon as one sample is there
                   false, false);       // no error bit, keep 12 bits
    adc_fifo_drain();                   // throw away anything old
    adc_set_clkdiv((float)(ADC_CLOCK_HZ / MIC_SAMPLE_RATE_HZ) - 1.0f);  // 3000 cycles = 16 kHz exactly

    dma_channel_config cfg = dma_channel_get_default_config((uint)dma_ch);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_16);   // one 16-bit sample per transfer
    channel_config_set_read_increment(&cfg, false);     // always read the ADC FIFO
    channel_config_set_write_increment(&cfg, true);     // fill the buffer
    channel_config_set_dreq(&cfg, DREQ_ADC);            // paced by the ADC

    waiting = xTaskGetCurrentTaskHandle();              // who to wake
    ulTaskNotifyTake(pdTRUE, 0);        // clear any old notification
    dma_channel_configure((uint)dma_ch, &cfg, buf, &adc_hw->fifo, n, true);  // arm the DMA
    adc_run(true);                      // start converting at 16 kHz

    bool ok = ulTaskNotifyTake(pdTRUE, timeout) > 0;    // SLEEP until the DMA interrupt (no polling)
    if (!ok) {                          // timeout: clean up
        adc_run(false);
        dma_channel_abort((uint)dma_ch);
    }
    waiting = NULL;
    adc_set_clkdiv(0);                  // back to single conversions for the FSR
    adc_fifo_setup(false, false, 0, false, false);      // FIFO off
    adc_fifo_drain();
    return ok;
}

uint32_t mic_level_of(const uint16_t *buf, uint32_t n) {
    if (n == 0) return 0;
    uint32_t sum = 0;
    for (uint32_t i = 0; i < n; i++) {  // mean absolute value around the DC offset
        int32_t ac = (int32_t)buf[i] - dc;
        sum += (uint32_t)(ac < 0 ? -ac : ac);
    }
    return sum / n;
}

void mic_calibrate(void) {
    int64_t total = 0;                  // DC offset first
    for (uint32_t b = 0; b < 10; b++) { // 100 ms
        if (!mic_capture(burst, BURST_SAMPLES, pdMS_TO_TICKS(100))) return;
        for (uint32_t i = 0; i < BURST_SAMPLES; i++) total += burst[i];
    }
    dc = (int32_t)(total / (10 * BURST_SAMPLES));

    uint32_t sum = 0;                   // then the room noise
    for (uint32_t b = 0; b < CAL_BURSTS; b++) {
        if (!mic_capture(burst, BURST_SAMPLES, pdMS_TO_TICKS(100))) return;
        sum += mic_level_of(burst, BURST_SAMPLES);
    }
    noise_floor = sum / CAL_BURSTS;
    loud_smooth = 0;
}

uint32_t mic_noise_floor(void) { return noise_floor; }
int32_t  mic_dc_offset(void)   { return dc; }

uint32_t mic_read_loudness(void) {
    if (!mic_capture(burst, BURST_SAMPLES, pdMS_TO_TICKS(100))) return loud_smooth;  // keep the old value
    uint32_t level  = mic_level_of(burst, BURST_SAMPLES);
    uint32_t ignore = noise_floor * FLOOR_MARGIN;       // everything up to this is room noise
    uint32_t above  = level > ignore ? level - ignore : 0;
    if (above > loud_smooth) {
        loud_smooth = above;            // fast attack
    } else {
        loud_smooth -= (loud_smooth - above) >> RELEASE_SHIFT;  // slow release
        if (loud_smooth < 2u) loud_smooth = 0;
    }
    return loud_smooth;
}
