/* Servo PWM for ELRSHOP on the ESP32-C3, in place of the CRSF output. Included by elrs_c3.h.
 *
 * Modified from ChiplessLRS (targets/esp32c3/elrs_output.h and targets/esp32s3/elrs_servo.h),
 * December 2026, GPL-3.0 like the original.
 *
 * Channels 1 to 6 come out as 988 to 2012 us pulses at 50 Hz on GPIO3 to GPIO7 and GPIO10, the
 * pins D1 to D5 and D10 of the Seeed Studio XIAO ESP32C3. The strapping pins 2, 8 and 9 are
 * avoided. The LEDC peripheral makes the pulses, so captures with interrupts masked do not
 * disturb them.
 *
 * A pin is low until its channel has been received. One second after the last RC packet channel 3
 * (throttle) goes to 988 us and the others to 1500 us. A timer applies this, also after the end of
 * a run, and output_link applies it too. */
#include "driver/ledc.h"

#define SERVO_COUNT   6
#define SERVO_HZ      50
#define SERVO_BITS    14
#define OUTPUT_LOST_US 1000000 /* without an RC packet */

static const uint8_t servo_pins[SERVO_COUNT] = {3, 4, 5, 6, 7, 10};
static const uint16_t servo_safe[SERVO_COUNT] = {1500, 1500, 988, 1500, 1500, 1500};
static bool servo_ours[SERVO_COUNT];
static bool servo_started, servo_lost;
static int64_t servo_heard_us;
static esp_timer_handle_t servo_timer;
static portMUX_TYPE servo_lock = portMUX_INITIALIZER_UNLOCKED;

/* CRSF units to us as in elrs_link.c: 172 to 1811 is 988 to 2012 us. */
static uint16_t servo_us(unsigned crsf) {
    if (crsf < 172) crsf = 172;
    if (crsf > 1811) crsf = 1811;
    return (uint16_t)(((crsf - 172) * (2012 - 988) * 2 / (1811 - 172) + 988 * 2 + 1) / 2);
}
/* Pulse lengths in us, taking effect with the next pulse. Zero leaves a channel as it is.
 * Call with servo_lock held. */
static void servo_write(const uint16_t us[SERVO_COUNT]) {
    for (unsigned i = 0; i < SERVO_COUNT; i++) {
        if (!servo_ours[i] || !us[i]) continue;
        const uint32_t duty = (((uint32_t)us[i] << SERVO_BITS) + 500000 / SERVO_HZ) / (1000000 / SERVO_HZ);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i);
    }
}
/* Without any packet since boot the pins stay low. */
static void servo_failsafe(void *arg) {
    (void)arg;
    portENTER_CRITICAL(&servo_lock);
    if (servo_started && !servo_lost && esp_timer_get_time() - servo_heard_us >= OUTPUT_LOST_US) {
        servo_lost = true;
        servo_write(servo_safe);
    }
    portEXIT_CRITICAL(&servo_lock);
}

static bool output_begin(void) {
    if (servo_timer) return true;
    const ledc_timer_config_t pwm = {.speed_mode = LEDC_LOW_SPEED_MODE,
                                     .duty_resolution = (ledc_timer_bit_t)SERVO_BITS,
                                     .timer_num = LEDC_TIMER_0,
                                     .freq_hz = SERVO_HZ,
                                     .clk_cfg = LEDC_USE_XTAL_CLK};
    if (ledc_timer_config(&pwm) != ESP_OK) return false;
    for (unsigned i = 0; i < SERVO_COUNT; i++) {
        if (servo_ours[i] || !burst_gpio_claim(servo_pins[i])) continue;
        const ledc_channel_config_t channel = {.gpio_num = servo_pins[i],
                                               .speed_mode = LEDC_LOW_SPEED_MODE,
                                               .channel = (ledc_channel_t)i,
                                               .timer_sel = LEDC_TIMER_0};
        servo_ours[i] = ledc_channel_config(&channel) == ESP_OK;
        if (!servo_ours[i]) return false;
    }
    const esp_timer_create_args_t args = {.callback = servo_failsafe, .name = "failsafe"};
    esp_timer_handle_t timer;
    if (esp_timer_create(&args, &timer) != ESP_OK) return false;
    /* It keeps running, so it does not depend on the receiver loop. */
    if (esp_timer_start_periodic(timer, 100000) != ESP_OK) {
        esp_timer_delete(timer);
        return false;
    }
    servo_timer = timer;
    return true;
}
/* In CRSF units. New values are not 0. */
static void output_packet(const uint16_t fresh[ELRS_CHANNELS], int dbm, unsigned quality) {
    (void)dbm;
    (void)quality;
    uint16_t us[SERVO_COUNT];
    for (unsigned i = 0; i < SERVO_COUNT; i++) us[i] = fresh[i] ? servo_us(fresh[i]) : 0;
    portENTER_CRITICAL(&servo_lock);
    servo_heard_us = esp_timer_get_time();
    servo_started = true;
    servo_lost = false;
    servo_write(us);
    portEXIT_CRITICAL(&servo_lock);
}
static void output_link(int64_t heard_us, int dbm, unsigned quality, int snr) {
    (void)heard_us;
    (void)dbm;
    (void)quality;
    (void)snr;
    servo_failsafe(NULL);
}
