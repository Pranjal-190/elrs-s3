/* ELRSHOP: follow an ExpressLRS 4.0 transmitter through its hop sequence. Included by
 * receiver.c. Modified from ChiplessLRS (ExpressLRS 3.x), December 2026, GPL-3.0.
 * Waits on the sync channel for a sync packet, which gives the hop index and the
 * packet counter (nonce), then retunes and captures a short window for each expected packet.
 *
 *   ELRSHOP [UID bytes 2-5, 8 hex digits] <sf> <seconds>
 *
 * Without a UID the stored one is used (elrs_uid.h). A given UID stays in RAM for the run and
 * does not replace the stored one. Neither is sent back. Replies, one line each:
 *   HOPLOCK t_us nonce index
 *   H t_us nonce index hex corrected_bits level
 *   HOPEND slots tried valid captures_failed locks acquire_ms retune_us startup_us capture_us
 *          decode_us
 *
 * With a stored UID the same thing runs by itself, without a time limit, after power-up and
 * whenever the serial ports have been quiet for ten seconds (elrs_autostart). Then HOPLOCK and
 * H lines are sent unasked, any input goes to the command parser, and there is no HOPEND.
 *
 * The LED is on while packets arrive. A watchdog resets the board, which ends the pulses, if the
 * receiver hangs for two seconds.
 *
 * The channels go to one output, chosen in the configuration: servo pulses (elrs_servo.h) or a
 * USB joystick (elrs_joystick.h). An output has these functions:
 *   output_begin()   at the start of a run, false for the reply OUTPUT_ERROR
 *   output_packet()  after each RC packet. channel[] is kept for the output from packet to
 *                    packet, because one packet does not hold all channels, and starts at 0.
 *   output_poll()    often between captures, but not during one
 *   output_end()     at the end of a run. The output applies its own failsafe, also when the
 *                    packets stop.
 *
 * Telemetry, off unless switched on. The receiver then answers in some of the slots that the
 * transmitter leaves free, and each answer costs up to two control packets:
 *   ELRSTLM?      ELRSTLM ON or ELRSTLM OFF
 *   ELRSTLM ON    answer with the link quality. Kept in flash
 *   ELRSTLM OFF   only receive
 * A sent answer gives the line T t_us nonce index quality, a failure of the generator TERR.
 *
 * slots counts expected packets while locked, and the four times are the longest seen. Any
 * input byte ends the run. */
#include "elrs_link.h"
#include "elrs_uid.h"
#if CONFIG_ELRS_OUTPUT_JOYSTICK
#include "elrs_joystick.h"
#else
#include "elrs_servo.h"
#endif
#include "elrs_tx.h"
#include "driver/gpio.h"
#include "hal/wdt_hal.h"
#include "soc/rtc.h"

#define FOLLOW_MARGIN_US 200u /* capture this long before and at least 170 us after a packet */
/* Keep hopping this long without a packet before looking for sync again. The decoder accepts a
 * packet about two symbols off (150 us at SF6), so clocks may differ by 30 ppm. */
#define FOLLOW_HOLD_US   5000000
#define FOLLOW_QUEUE     4096u
#define FOLLOW_TLM_EARLY 200     /* us. The transmitter listens from the end of its last packet. */
#define FOLLOW_TLM_READY 400     /* us from receiving to sending, without the tuning */
#define FOLLOW_TLM_APART 32u     /* slots between answers. The transmitter waits for half a second. */
#define FOLLOW_TLM_FIRST 8u      /* lowest channel to send on, to keep everything above 2400 MHz */
#define FOLLOW_DARK      25u /* packets missed in a row before the LED goes off */
#define FOLLOW_HUNG_MS   2000u
#define FOLLOW_AUTO_SF   6u  /* 250 Hz */
/* With USB OTG a capture does not notice input, so commanded runs must look for it in between. */
#if CONFIG_ESP_SDR_USB_OTG
#define FOLLOW_LOOK true
#else
#define FOLLOW_LOOK false
#endif
/* User LED of the Seeed Studio XIAO ESP32S3, lit when low. */
#define FOLLOW_LED_GPIO  21

typedef struct {
    const uint8_t *uid;
    unsigned sf, slot_us, hop, denominator;
    uint8_t sequence[ELRS_HOPS];
    uint8_t *wide, *narrow; /* 40 ms and one-packet buffers */
    void *scratch;
    char *queue;
    unsigned head, tail;
    bool automatic, led_ours, midline, hybrid;
    bool telemetry;
    unsigned unanswered, answers; /* slots since the last answer */
    uint8_t history[100], history_at, quality; /* which of the last captures held a packet */
    int32_t cfo; /* carrier offset of the transmitter, from the sync packet that gave the lock */
    elrs_uplink_t uplink;
    wave_t wave;
    bool mirror, mirror_known; /* whether this link needs elrs_mirror, found by the first lock */
    uint16_t channel_out[ELRS_CHANNELS];
    wdt_hal_context_t watchdog;
    int64_t t; /* start of the packet with this nonce */
    uint8_t nonce, index, channel;
    unsigned retune_us, startup_us; /* recent averages, for scheduling */
    unsigned slots, tried, valid, failed, locks, retune_max, startup_max, capture_us, decode_us;
    int64_t acquire_us;
} follow_t;

static void follow_pump(follow_t *f) {
    output_poll();
    unsigned at = f->tail % FOLLOW_QUEUE, n = f->head - f->tail;
    if (n > FOLLOW_QUEUE - at) n = FOLLOW_QUEUE - at;
    if (n > 63) n = 63; /* never a full packet, which would need an empty one after it */
    if (n) n = burst_serial_try_send(f->queue + at, n);
    if (n) f->midline = f->queue[at + n - 1] != '\n';
    f->tail += n;
}
static void follow_led(const follow_t *f, bool on) {
    if (f->led_ours) gpio_set_level(FOLLOW_LED_GPIO, !on);
}
static void follow_watchdog(follow_t *f, bool on) {
    wdt_hal_init(&f->watchdog, WDT_RWDT, 0, false);
    wdt_hal_write_protect_disable(&f->watchdog);
    if (on) {
        wdt_hal_config_stage(&f->watchdog, WDT_STAGE0, rtc_clk_slow_freq_get_hz() / 1000 * FOLLOW_HUNG_MS,
                             WDT_STAGE_ACTION_RESET_SYSTEM);
        wdt_hal_enable(&f->watchdog);
    } else
        wdt_hal_disable(&f->watchdog);
    wdt_hal_write_protect_enable(&f->watchdog);
}
static void follow_feed(follow_t *f) {
    wdt_hal_write_protect_disable(&f->watchdog);
    wdt_hal_feed(&f->watchdog);
    wdt_hal_write_protect_enable(&f->watchdog);
}
/* Telemetry ratio and switch mode, from a sync packet. */
static void follow_settings(follow_t *f, const elrs_sync_t *sync) {
    f->denominator = sync->denominator;
    f->hybrid = sync->hybrid;
}
/* Has the host asked to stop? An automatic run leaves the input to the command parser. */
static bool follow_stop(const follow_t *f) {
#if CONFIG_ESP_SDR_USB_OTG
    if (!usb_joystick_mounted()) return true; /* a host that starts over needs prompt answers */
#endif
    return f->automatic ? burst_serial_waiting() : burst_serial_stop_requested();
}
static void follow_line(follow_t *f, const char *s, unsigned n) {
    if (FOLLOW_QUEUE - (f->head - f->tail) < n + 1) { /* the host is not reading */
        if (!f->automatic) return;
        f->tail = f->head; /* keep the newest, for a host that connects later */
        if (f->midline) f->queue[f->head++ % FOLLOW_QUEUE] = '\n';
    }
    while (n--) f->queue[f->head++ % FOLLOW_QUEUE] = *s++;
}

#ifdef JOYSTICK_PROBE
static int64_t deaf_from, deaf_until;
#define FOLLOW_DEAF (esp_timer_get_time() >= deaf_from && esp_timer_get_time() < deaf_until)
#else
#define FOLLOW_DEAF false
#endif

/* Wait for a sync packet. Returns false when the run is over. */
static bool follow_acquire(follow_t *f, int64_t end) {
    static lora_packet_t packets[8];
    int64_t begin = esp_timer_get_time();
    frequency_mhz = 2396 + ELRS_SYNC_CHANNEL;
    rx_ready = false;
    prepare_rx();
    ring_config_t c = {.mode = RING_MODE_IQ, .duration_ms = 40, .rate = 6, .iq_dec = 8, .iq_bits = 8,
                       .iq_shift = 6, .iq_rot = true, .iq_buffer = f->wide, .keep_input = f->automatic};
    bool locked = false;
    while (!locked && esp_timer_get_time() < end) {
        ring_result_t r;
        follow_feed(f);
        prepare_rx(); /* only acts when the PHY has replaced its calibration */
        rx_filter_apply();
        ring_capture_run(&c, &r);
        rx_filter_restore();
        if (r.stopped_by_host || follow_stop(f)) return false;
        if (r.status) {
            f->failed++;
            if (f->failed > 100) return false;
            continue;
        }
        bool mirror = f->mirror;
        if (mirror) elrs_mirror((int8_t *)f->wide, 80000);
        unsigned found = lora_rx_decode((const int8_t *)f->wide, 80000, f->sf, packets, 8, f->scratch);
        if (!found && !f->mirror_known) {
            mirror = true;
            elrs_mirror((int8_t *)f->wide, 80000);
            follow_feed(f);
            found = lora_rx_decode((const int8_t *)f->wide, 80000, f->sf, packets, 8, f->scratch);
        }
        for (unsigned i = 0; i < found; i++) {
            const lora_packet_t *p = &packets[i];
            elrs_sync_t sync;
            if (FOLLOW_DEAF || p->failed || !elrs_sync(p->data, f->uid, &sync)) continue;
            if (f->sequence[sync.index] != ELRS_SYNC_CHANNEL) continue;
            follow_settings(f, &sync);
            f->index = sync.index;
            f->nonce = sync.nonce;
            f->t = r.start_us + p->start / 2;
            f->cfo = p->cfo;
            f->mirror = mirror;
            f->mirror_known = true;
            locked = true;
        }
        follow_pump(f);
#if CONFIG_ESP_SDR_USB_OTG
        /* A request to USB has several steps, and every further capture would delay one by 40 ms. */
        for (int64_t limit = esp_timer_get_time() + 1000000; usb_joystick_busy() && esp_timer_get_time() < limit;)
            usb_joystick_poll();
#endif
    }
    f->acquire_us += esp_timer_get_time() - begin;
    if (locked) {
        char h[64];
        f->locks++;
        follow_line(f, h, (unsigned)snprintf(h, sizeof(h), "HOPLOCK %" PRId64 " %u %u\n", f->t, f->nonce, f->index));
    }
    return locked;
}

/* Even counts of the telemetry ratio are the receiver's turn. */
static bool follow_silent(const follow_t *f, uint8_t nonce) {
    return f->denominator > 1 && nonce % f->denominator == 0;
}
/* May the receiver answer in this slot? With a ratio of 1:2 only where no hop is due. */
static bool follow_answers(const follow_t *f, uint8_t nonce, uint8_t index) {
    return follow_silent(f, nonce) && (f->denominator > 2 || nonce % f->hop) && f->sequence[index] >= FOLLOW_TLM_FIRST;
}
static void follow_tune(follow_t *f, unsigned channel) {
    if (channel == f->channel) return;
    uint32_t begin = esp_cpu_get_cycle_count();
    f->channel = (uint8_t)channel;
    set_rf_freq_offset(0, 2396 + channel, 400);
    unsigned us = (esp_cpu_get_cycle_count() - begin) / CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
    if (us > f->retune_max) f->retune_max = us;
    if (us < 2000) f->retune_us = (7 * f->retune_us + us + 4) / 8;
}
/* The capture has its samples and core 1 is still filtering: move to the next channel now. */
static void follow_rf_done(void *arg) {
    follow_t *f = arg;
    uint8_t nonce = f->nonce, index = f->index;
    do {
        if (++nonce % f->hop == 0) index = (index + 1) % ELRS_HOPS;
    } while (follow_silent(f, nonce));
    follow_tune(f, f->sequence[index]);
}

/* Send the link statistics at f->t on the tuned channel. */
static void follow_answer(follow_t *f) {
    uint8_t data[8];
    const int64_t when = f->t - FOLLOW_TLM_EARLY;
    f->unanswered = 0;
    elrs_link_stats(data, f->uid, f->nonce, f->quality, f->uplink.ack);
    wave_prepare(&f->wave, data, f->cfo, f->mirror);
    const bool ready = tx_begin(2400 + f->channel);
    while (esp_timer_get_time() < when) {}
    const int64_t start = esp_timer_get_time();
    /* Late, it would run into the next control packet. */
    const bool send = ready && start < f->t + 200;
    if (send) tx_packet(&f->wave);
    tx_end();
    f->channel = 255; /* tune again */
    if (!ready) {
        f->telemetry = false;
        follow_line(f, "TERR\n", 5);
    } else if (send) {
        char h[64];
        f->answers++;
        follow_line(f, h, (unsigned)snprintf(h, sizeof(h), "T %" PRId64 " %u %u %u\n", start, f->nonce, f->index, f->quality));
    }
}
static void follow_history(follow_t *f, bool good) {
    f->quality = (uint8_t)(f->quality + good - f->history[f->history_at]);
    f->history[f->history_at] = good;
    f->history_at = (uint8_t)((f->history_at + 1) % sizeof(f->history));
}

/* Receive packets until too many are missing. Returns false when the run is over. */
static bool follow_track(follow_t *f, int64_t end, unsigned pairs) {
    unsigned missed = 0;
    int64_t heard = esp_timer_get_time();
    lora_rx_t *rx = lora_rx_init(f->sf, f->scratch);
    ring_config_t c = {.mode = RING_MODE_IQ, .rate = 6, .iq_dec = 8, .iq_bits = 8, .iq_shift = 6,
                       .iq_rot = true, .iq_buffer = f->narrow, .iq_pairs = pairs,
                       .rf_done = follow_rf_done, .rf_done_arg = f, .keep_input = f->automatic};
    bool more = true;
    f->channel = ELRS_SYNC_CHANNEL;
    rx_filter_apply();
    for (;;) {
        int64_t now = esp_timer_get_time();
        if (now - heard > FOLLOW_HOLD_US) break;
        follow_feed(f);
        if (missed >= FOLLOW_DARK) follow_led(f, false);
        if (now >= end || ((f->automatic || FOLLOW_LOOK) && follow_stop(f))) {
            more = false;
            break;
        }
        /* Next packet that can still be reached, or slot to answer in. */
        const bool due_soon = f->telemetry && missed < 10;
        bool answer = false;
        for (;;) {
            f->nonce++;
            f->t += f->slot_us;
            if (f->nonce % f->hop == 0) f->index = (f->index + 1) % ELRS_HOPS;
            f->unanswered++;
            const bool due = due_soon && f->unanswered >= FOLLOW_TLM_APART;
            if (follow_silent(f, f->nonce)) {
                if (!due || !follow_answers(f, f->nonce, f->index) ||
                    f->t - FOLLOW_TLM_EARLY - FOLLOW_TLM_READY - f->retune_us < now)
                    continue;
                answer = true;
                break;
            }
            f->slots++;
            const uint8_t next = (uint8_t)(f->nonce + 1);
            if (due && follow_answers(f, next, (uint8_t)((f->index + (next % f->hop == 0)) % ELRS_HOPS)))
                continue; /* no time for both */
            unsigned need = FOLLOW_MARGIN_US + f->startup_us + (f->sequence[f->index] != f->channel ? f->retune_us : 0);
            if (f->t - need > now) break;
        }
        follow_tune(f, f->sequence[f->index]);
        if (answer) {
            follow_answer(f);
            continue;
        }
        do follow_pump(f);
        while (esp_timer_get_time() < f->t - FOLLOW_MARGIN_US - f->startup_us);

        ring_result_t r;
        int64_t begin = esp_timer_get_time();
        ring_capture_run(&c, &r);
        int64_t done = esp_timer_get_time();
        f->tried++;
        if (r.stopped_by_host) {
            more = false;
            break;
        }
        if (r.status) {
            f->failed++;
            missed++;
            continue;
        }
        unsigned startup = (unsigned)(r.start_us - begin);
        if (startup > f->startup_max) f->startup_max = startup;
        if (startup < 2000) f->startup_us = (7 * f->startup_us + startup + 4) / 8;
        if (done - begin > f->capture_us) f->capture_us = (unsigned)(done - begin);
        follow_pump(f);

        lora_packet_t p;
        if (f->mirror) elrs_mirror((int8_t *)f->narrow, pairs);
        bool good = lora_rx_track(rx, (const int8_t *)f->narrow, pairs, (int32_t)(2 * (f->t - r.start_us)), &p) &&
                    !p.failed;
        /* Sync packets carry the packet counter, all others are keyed with it. */
        elrs_sync_t sync = {0};
        const bool is_sync = good && (p.data[0] & 3) == 2;
        if (good) good = is_sync ? elrs_sync(p.data, f->uid, &sync) && sync.index == f->index && sync.nonce == f->nonce
                                 : elrs_check(p.data, f->uid, f->nonce);
        unsigned us = (unsigned)(esp_timer_get_time() - done);
        if (us > f->decode_us) f->decode_us = us;
        follow_history(f, good);
        if (FOLLOW_DEAF || !good) {
            missed++;
            continue;
        }
        missed = 0;
        heard = done;
        follow_led(f, true);
        if ((p.data[0] & 3) == 0)
            output_packet(f->channel_out, p.data, f->nonce, f->denominator, f->hybrid);
        else if (is_sync)
            follow_settings(f, &sync);
        else if ((p.data[0] & 3) == 1)
            elrs_uplink(&f->uplink, p.data);
        f->valid++;
        int64_t seen = r.start_us + p.start / 2;
        char h[64];
        int k = snprintf(h, sizeof(h), "H %" PRId64 " %u %u ", seen, f->nonce, f->index);
        for (unsigned j = 0; j < 2 * LORA_RX_BYTES; j++)
            h[k++] = "0123456789abcdef"[j & 1 ? p.data[j / 2] & 15 : p.data[j / 2] >> 4];
        k += snprintf(h + k, sizeof(h) - k, " %u %u\n", p.fixed, p.level);
        follow_line(f, h, (unsigned)k);
        f->t += (seen - f->t) / 2;
    }
    rx_filter_restore();
    follow_led(f, false);
    return more;
}

static bool elrs_telemetry_load(void) {
    nvs_handle_t nvs;
    uint8_t on = 0;
    if (nvs_open(ELRS_NVS_SPACE, NVS_READONLY, &nvs) != ESP_OK) return false;
    if (nvs_get_u8(nvs, "telemetry", &on) != ESP_OK) on = 0;
    nvs_close(nvs);
    return on;
}
static bool elrs_telemetry_save(bool on) {
    nvs_handle_t nvs;
    if (nvs_open(ELRS_NVS_SPACE, NVS_READWRITE, &nvs) != ESP_OK) return false;
    esp_err_t e = nvs_set_u8(nvs, "telemetry", on);
    if (e == ESP_OK) e = nvs_commit(nvs);
    nvs_close(nvs);
    return e == ESP_OK;
}
static bool elrs_telemetry_command(const char *line) {
    if (!strcmp(line, "ELRSTLM?"))
        reply(elrs_telemetry_load() ? "ELRSTLM ON\n" : "ELRSTLM OFF\n");
    else if (!strcmp(line, "ELRSTLM ON") || !strcmp(line, "ELRSTLM OFF"))
        reply(elrs_telemetry_save(line[9] == 'N') ? "OK\n" : "ERR nvs\n");
    else
        return false;
    return true;
}

/* Zero seconds is an automatic run. Returns an error reply, or NULL. */
static const char *follow_run(const uint8_t uid[4], unsigned sf, unsigned seconds) {
    static const struct { uint16_t slot_us, air_us; uint8_t hop; } rates[4] = {
        {2000, 1507, 4}, {4000, 3329, 4}, {6667, 6184, 4}, {20000, 10792, 2}}; /* SF5 to SF8 */
    const unsigned old_mhz = frequency_mhz;
    const int old_fofs = s3_fofs;
    const unsigned pairs = 2 * (rates[sf - 5].air_us + FOLLOW_MARGIN_US + 170);
    const char *error = NULL;
    follow_t *f = heap_caps_calloc(1, sizeof(*f), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (f) {
        f->uid = uid;
        f->sf = sf;
        f->slot_us = rates[sf - 5].slot_us;
        f->hop = rates[sf - 5].hop;
        f->retune_us = 800;
        f->startup_us = 700;
        f->automatic = !seconds;
        f->telemetry = sf == 6 && elrs_telemetry_load();
        f->uplink = (elrs_uplink_t){1, 255, false};
        f->wide = heap_caps_malloc(160000, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        f->queue = heap_caps_malloc(FOLLOW_QUEUE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        f->scratch = heap_caps_aligned_alloc(16, lora_rx_scratch(sf), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        /* The capture itself needs some internal memory too. */
        if (heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) > 2 * pairs + 16384)
            f->narrow = heap_caps_malloc(2 * pairs, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!f->narrow) f->narrow = heap_caps_malloc(2 * pairs, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (!f || !f->wide || !f->queue || !f->scratch || !f->narrow) {
        error = "ERR memory\n";
    } else if (!output_begin()) {
        error = OUTPUT_ERROR;
    } else {
        follow_watchdog(f, true);
        /* Leave the pin alone if a GPIO command drives it. */
        f->led_ours = burst_gpio_unused(FOLLOW_LED_GPIO);
        follow_led(f, false);
        if (f->led_ours) gpio_set_direction(FOLLOW_LED_GPIO, GPIO_MODE_OUTPUT);
        elrs_hop_sequence(uid, f->sequence);
        s3_fofs = 400;
        int64_t end = seconds ? esp_timer_get_time() + (int64_t)seconds * 1000000 : INT64_MAX;
        while (follow_acquire(f, end) && follow_track(f, end, pairs)) {}
        output_end();
        follow_watchdog(f, false);
        if (f->automatic) {
            if (f->midline) (void)burst_serial_try_send("\n", 1);
        } else {
            int64_t deadline = esp_timer_get_time() + 500000;
            while (f->head != f->tail && esp_timer_get_time() < deadline) follow_pump(f);
            char h[160];
            snprintf(h, sizeof(h), "HOPEND %u %u %u %u %u %u %u %u %u %u\n", f->slots, f->tried, f->valid, f->failed,
                     f->locks, (unsigned)(f->acquire_us / 1000), f->retune_max, f->startup_max, f->capture_us,
                     f->decode_us);
            reply(h);
        }
        memset(f->sequence, 0, sizeof(f->sequence));
        if (f->led_ours) gpio_set_direction(FOLLOW_LED_GPIO, GPIO_MODE_DISABLE);
        frequency_mhz = old_mhz;
        s3_fofs = old_fofs;
        rx_ready = false;
        prepare_rx();
    }
    if (f) {
        heap_caps_free(f->wide);
        heap_caps_free(f->queue);
        heap_caps_free(f->scratch);
        heap_caps_free(f->narrow);
        heap_caps_free(f);
    }
    return error;
}

static bool elrs_follow_command(const char *line) {
    if (elrs_telemetry_command(line)) return true;
    if (strncmp(line, "ELRSHOP ", 8)) return false;
    uint8_t uid[4];
    unsigned fields[2] = {0, 0};
    line += 8;
    bool stored = true;
    if (strlen(line) > 9 && line[8] == ' ' && burst_parse_uints(line + 9, fields, 2) == 2) {
        stored = false;
        if (!elrs_hex(line, uid, 4)) fields[0] = 0;
    } else if (burst_parse_uints(line, fields, 2) != 2)
        fields[0] = 0;
    const char *error;
    if (!elrs_scratch(fields[0]) || fields[1] < 1 || fields[1] > 3600)
        error = "ERR args\n";
    else if (stored && !elrs_uid_load(uid))
        error = "ERR uid\n";
    else if (burst_serial_port() != BURST_SERIAL_USB)
        error = "ERR transport\n";
    else if (!ring_capture_dual_active())
        error = "ERR dual\n";
    else
        error = follow_run(uid, fields[0], fields[1]);
    if (error) reply(error);
    memset(uid, 0, sizeof(uid));
    return true;
}

#ifdef JOYSTICK_PROBE
/* TESTUID and DEAF, see joystick_probe.h. */
static uint8_t test_uid[4];
static bool test_uid_set;
static bool follow_probe_command(const char *line) {
    unsigned from, length;
    if (sscanf(line, "DEAF %u %u", &from, &length) == 2) {
        deaf_from = esp_timer_get_time() + (int64_t)from * 1000000;
        deaf_until = deaf_from + (int64_t)length * 1000000;
        reply("OK\n");
        return true;
    }
    if (strncmp(line, "TESTUID ", 8)) return false;
    test_uid_set = strlen(line) == 16 && elrs_hex(line + 8, test_uid, 4);
    reply(test_uid_set ? "OK\n" : "ERR args\n");
    return true;
}
#endif

/* burst_serial_idle: receive with the stored UID until a host sends something. */
static void elrs_autostart(void) {
    uint8_t uid[4];
#ifdef JOYSTICK_PROBE
    if (test_uid_set && ring_capture_dual_active()) {
        (void)follow_run(test_uid, FOLLOW_AUTO_SF, 0);
        return;
    }
#endif
    if (ring_capture_dual_active() && elrs_uid_load(uid)) (void)follow_run(uid, FOLLOW_AUTO_SF, 0);
    memset(uid, 0, sizeof(uid));
}
