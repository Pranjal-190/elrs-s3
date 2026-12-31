/* Transmits an SF6 packet from the ESP32-S3 with the tone generator that its PHY library uses for
 * calibration. Included by elrs_follow.h. After lora_tx.h of ChiplessLRS for the ESP32-C3, which has
 * the same generator registers. The LO stays where it is for receiving, 4 MHz below the channel; a
 * weak carrier is radiated there meanwhile. December 2026. GPL-3.0. */
#include "esp_attr.h"
#include "esp_cpu.h"
#include "lora_wave.h"

#if CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ != 240
#error "lora_wave.h counts cycles of 240 MHz"
#endif

/* In 1/4 dB. Espressif's own tone test takes this value for no backoff. */
#define TX_ATTENUATION 80
#define TX_TONE        0x60006040u /* step / 4 in bits 0 to 9, attenuation above, enable in bit 18 */
#define TX_TONE_LOW    0x60006050u /* step % 4 */
#define TX_ENABLE      (1u << 18)
#define TX_FINE        (1u << 29)  /* the generator has 12-bit steps */

extern void txcal_debuge_mode(void);
extern void txcal_work_mode(void);
extern void start_tx_tone_step(int, int, int, int, int, int);
extern void ram_set_txcap_reg(const uint8_t *table, unsigned wifi_channel);
extern uint8_t phy_param[];

static uint32_t tx_tone, tx_low; /* the registers without the step */

/* The LO must be tuned. False if the generator is not as expected. tx_end is needed either way. */
static bool tx_begin(unsigned mhz) {
    txcal_debuge_mode();
    /* Tune the output stage, which otherwise stays as it was for the last Wi-Fi channel. */
    const unsigned wifi = mhz < 2412 ? 1 : (mhz - 2407) / 5;
    ram_set_txcap_reg(phy_param + 344, wifi > 13 ? 13 : wifi);
    start_tx_tone_step(1, 0, TX_ATTENUATION, 0, 0, 0);
    tx_tone = REG_READ(TX_TONE) & ~(1023u | TX_ENABLE);
    tx_low = REG_READ(TX_TONE_LOW) & ~3u;
    REG_WRITE(TX_TONE, tx_tone);
    return tx_tone & TX_FINE;
}
/* Back to receiving. The channel must be tuned again. */
static void tx_end(void) {
    REG_WRITE(TX_TONE, tx_tone);
    txcal_work_mode();
    phy_stop_tx_tone(1);
    phy_pbus_workmode();
    phy_pbus_xpd_tx_off();
    phy_pbus_xpd_rx_on(1);
    phy_set_rxclk_en(1);
    gain_apply();
}
/* One packet, starting now, with interrupts off for 3.3 ms. Inlined, it would run from flash. */
static void __attribute__((noinline)) IRAM_ATTR tx_packet(const wave_t *w) {
    const unsigned irq = portSET_INTERRUPT_MASK_FROM_ISR();
    const uint32_t begin = esp_cpu_get_cycle_count();
    uint32_t at = 0; /* start of the symbol in 1/64 cycles */
    int32_t rest = 0;
    for (unsigned i = 0; i < WAVE_SYMBOLS; i++) {
        const uint32_t next = at + wave_length(w, i), start = begin + (at >> 6), end = begin + (next >> 6);
        uint32_t now;
        while ((int32_t)((now = esp_cpu_get_cycle_count()) - end) < 0) {
            const int32_t step = wave_step(w, i, now - start, &rest);
            REG_WRITE(TX_TONE_LOW, tx_low | (step & 3));
            REG_WRITE(TX_TONE, tx_tone | TX_ENABLE | (step >> 2 & 1023));
        }
        at = next;
    }
    REG_WRITE(TX_TONE, tx_tone);
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
}
