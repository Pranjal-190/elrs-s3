/* The waveform of an SF6 packet for a tone generator, and the coding of its data. Portable C, so that
 * it can be tested on a PC. From lora_c3.c and lora_tx.h of ChiplessLRS (ESP32-C3), adapted to the
 * ESP32-S3 at 240 MHz and to both IQ polarities, December 2026. GPL-3.0.
 *
 * Frequencies are in steps of 39.0625 kHz above the LO, times 65536. Time is in CPU cycles. */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define WAVE_PREAMBLE 14
#define WAVE_DATA     22
#define WAVE_SYMBOLS  (WAVE_PREAMBLE + 7 + WAVE_DATA)
#define WAVE_LENGTH   1209895u /* cycles * 64 in a symbol of 78.77 us */
#define WAVE_QUARTER  302474u
#define WAVE_SPEED    227192u  /* 2^32 / cycles in a symbol */
#define WAVE_CENTRE   6710886  /* 4 MHz */
#define WAVE_WIDTH    1363149  /* 812.5 kHz */

enum { WAVE_UP, WAVE_DOWN, WAVE_PART };
typedef struct {
    uint8_t value[WAVE_SYMBOLS], kind[WAVE_SYMBOLS];
    int32_t centre;
    bool falling; /* mirrored spectrum: the preamble chirps fall */
} wave_t;

/* The inverse of the decoding in lora_rx.c. */
static void wave_encode(const uint8_t data[8], uint8_t symbols[WAVE_DATA]) {
    static const uint8_t codes[16] = {0x00, 0xd1, 0x72, 0xa3, 0xb4, 0x65, 0xc6, 0x17,
                                      0xe8, 0x39, 0x9a, 0x4b, 0x5c, 0x8d, 0x2e, 0xff};
    static const uint8_t whitening[8] = {0xff, 0xfe, 0xfc, 0xf8, 0xf0, 0xe1, 0xc2, 0x85};
    memset(symbols, 0, WAVE_DATA);
    for (unsigned k = 0; k < 16; k++) {
        const unsigned code = codes[(data[k / 2] ^ whitening[k / 2]) >> 4 * (k & 1) & 15];
        for (unsigned j = 0, at = k; j < 8; j++, at += 16) symbols[at / 6] |= (uint8_t)((code >> j & 1) << at % 6);
    }
    for (unsigned i = 0; i < WAVE_DATA; i++) {
        unsigned v = symbols[i];
        v ^= v >> 1;
        v ^= v >> 2;
        v ^= v >> 4;
        symbols[i] = (uint8_t)((v + 1) & 63);
    }
}
/* cfo is the carrier offset as lora_packet_t gives it, from a record that elrs_mirror has changed if
 * mirror is set. */
static void wave_prepare(wave_t *w, const uint8_t data[8], int32_t cfo, bool mirror) {
    unsigned n = WAVE_PREAMBLE;
    memset(w, 0, sizeof(*w));
    w->falling = mirror;
    w->centre = WAVE_CENTRE + (mirror ? -cfo : cfo) * 832 / 10;
    w->value[n++] = 8; /* sync word */
    w->value[n++] = 16;
    w->kind[n++] = WAVE_DOWN;
    w->kind[n++] = WAVE_DOWN;
    w->kind[n++] = WAVE_PART;
    w->value[n++] = 1;
    w->value[n++] = 1;
    wave_encode(data, w->value + n);
}
static inline __attribute__((always_inline)) uint32_t wave_length(const wave_t *w, unsigned i) {
    return w->kind[i] == WAVE_PART ? WAVE_QUARTER : WAVE_LENGTH;
}
/* Generator step for a time within symbol i. What rounding leaves is carried over in *rest. */
static inline __attribute__((always_inline)) int32_t wave_step(const wave_t *w, unsigned i, uint32_t cycles,
                                                              int32_t *rest) {
    /* 2^32 is one sweep, so the chirp wraps by itself. */
    const uint32_t place = ((uint32_t)w->value[i] << 26) + cycles * WAVE_SPEED;
    const int32_t f = (int32_t)((int64_t)(int32_t)(place - 0x80000000u) * WAVE_WIDTH >> 32);
    const int32_t want = w->centre + ((w->kind[i] == WAVE_UP) != w->falling ? f : -f) + *rest;
    const int32_t step = (want + 32768) >> 16;
    *rest = want - step * 65536;
    return step;
}
