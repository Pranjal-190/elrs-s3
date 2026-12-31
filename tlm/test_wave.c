/* Runs the transmit waveform through a model of the tone generator, whose frequency changes only when
 * the CPU writes it, and decodes the result with the receiver of ChiplessLRS (lora_rx.c). Both
 * polarities, with carrier offsets of either sign and uneven gaps between the writes. GPL-3.0. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "lora_rx.h"
#include "lora_wave.h"
#include "elrs_link.h"
#define PAIRS 12000
#define LEAD  2000
#define CPU   240.0 /* cycles per us */
static int8_t iq[2 * PAIRS];
static double at[40000], hz[40000]; /* time in us and frequency from the channel on */

static int8_t sample(double v) { return (int8_t)lrint(v + 4.0 * rand() / RAND_MAX - 2); }
int main(void) {
    void *scratch = aligned_alloc(16, (lora_rx_scratch(6) + 15) & ~15u);
    double worst = 0;
    unsigned fewest = 1u << 30;
    for (int n = 0; n < 400; n++) {
        uint8_t data[8];
        for (int i = 0; i < 8; i++) data[i] = rand();
        const bool mirror = n & 1;
        const int32_t cfo = rand() % 1001 - 500; /* up to 25 kHz */
        wave_t w;
        wave_prepare(&w, data, cfo, mirror);
        /* As tx_packet() in elrs_tx.h */
        unsigned writes = 0;
        uint32_t place = 0, now = 0;
        int32_t rest = 0;
        for (unsigned i = 0; i < WAVE_SYMBOLS; i++) {
            const uint32_t next = place + wave_length(&w, i), start = place >> 6, end = next >> 6;
            while (now < end) {
                const int32_t step = wave_step(&w, i, now - start, &rest);
                if (step < 0 || step >= 4096) { printf("step %d outside the register\n", (int)step); return 1; }
                now += 60 + rand() % 60;
                at[writes] = now / CPU;
                hz[writes++] = step * 39062.5 - 4e6;
            }
            place = next;
        }
        const double stop = now / CPU;
        if (writes < fewest) fewest = writes;
        double phase = 0, t = 0;
        unsigned k = 0;
        for (int i = 0; i < PAIRS; i++) {
            const double to = (i - LEAD) * 0.5;
            double a = 0;
            if (to > at[0] && to < stop) {
                if (t < at[0]) t = at[0];
                while (t < to) {
                    while (k + 1 < writes && at[k + 1] <= t) k++;
                    const double until = k + 1 < writes && at[k + 1] < to ? at[k + 1] : to;
                    phase += 2 * M_PI * hz[k] * (until - t) * 1e-6;
                    t = until;
                }
                a = 50;
            }
            iq[2 * i] = sample(a * cos(phase)); /* the receiver delivers (I, -Q) */
            iq[2 * i + 1] = sample(-a * sin(phase));
        }
        lora_packet_t p[4];
        if (mirror) {
            if (lora_rx_decode(iq, PAIRS, 6, p, 4, scratch)) { printf("packet %d has the wrong polarity\n", n); return 1; }
            elrs_mirror(iq, PAIRS);
        }
        const unsigned found = lora_rx_decode(iq, PAIRS, 6, p, 4, scratch);
        if (found != 1 || p[0].failed || memcmp(p[0].data, data, 8)) { printf("packet %d lost, found %u\n", n, found); return 1; }
        if (p[0].symbols != 22) { printf("packet %d is short\n", n); return 1; }
        /* The offset must come back with its sign, or the answers would be off by twice as much. */
        if (abs(p[0].cfo - cfo) > 40) { printf("packet %d offset %d, measured %d\n", n, (int)cfo, p[0].cfo); return 1; }
        if (fabs(p[0].start - LEAD) > worst) worst = fabs(p[0].start - LEAD);
    }
    if (worst > 8) { printf("start off by %.0f samples\n", worst); return 1; }
    printf("OK: 400 packets in both polarities, start within %.1f us, at least %u writes each\n", worst / 2, fewest);
    return 0;
}
