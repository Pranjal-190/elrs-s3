/* Simulated SF6 frames through the decoder of ChiplessLRS (lora_rx.c), plain and with inverted IQ.
 * Checks that exactly one form decodes, and that elrs_mirror makes the other give the same data,
 * in the search (lora_rx_decode) and while tracking (lora_rx_track). GPL-3.0. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "lora_rx.h"
#include "elrs_link.h"
#define FS 2000000.0
#define BW 812500.0
#define N  64
#define PAIRS 12000
#define LEAD 2000
static int8_t plain[2 * PAIRS], inverted[2 * PAIRS], copy[2 * PAIRS];

/* Instantaneous frequency at time t after the start of the frame, 0 outside: *on says which. */
static double frequency(double t, const int *value, int *on) {
    const double T = N / BW;
    double s = t / T;
    int k = 0, down = 0;
    *on = 1;
    if (s < 14) k = 0;
    else if (s < 15) k = 8;
    else if (s < 16) k = 16;
    else if (s < 18.25) { down = 1; s -= 16; }
    else if (s < 20.25) s -= 18.25;
    else if (s < 42.25) { s -= 20.25; k = value[(int)s]; }
    else { *on = 0; return 0; }
    double x = fmod(s - floor(s) + (double)k / N, 1) - 0.5;
    return (down ? -x : x) * BW;
}
static int8_t sample(double v) {
    v += 4.0 * rand() / RAND_MAX - 2;
    return (int8_t)lrint(v);
}
int main(void) {
    void *scratch = aligned_alloc(16, (lora_rx_scratch(6) + 15) & ~15u);
    int which = -1, frames = 0;
    for (int n = 0; n < 200; n++) {
        int value[22];
        for (int i = 0; i < 22; i++) value[i] = rand() % N;
        const double cfo = 20000.0 * rand() / RAND_MAX - 10000;
        double phase = 0;
        for (int i = 0; i < PAIRS; i++) {
            int on = 0;
            double f = 0;
            for (int j = 0; j < 16; j++) { /* finer steps for the jumps of the chirps */
                const double t = (i - LEAD + j / 16.0) / FS;
                f = t < 0 ? 0 : frequency(t, value, &on);
                phase += 2 * M_PI * (f + cfo) / FS / 16;
            }
            const double a = on ? 50 : 0;
            plain[2 * i] = sample(a * cos(phase));
            plain[2 * i + 1] = sample(a * sin(phase));
            inverted[2 * i] = plain[2 * i];
            inverted[2 * i + 1] = (int8_t)-plain[2 * i + 1];
        }
        lora_packet_t a[4], b[4], c[4], t1, t2;
        const unsigned na = lora_rx_decode(plain, PAIRS, 6, a, 4, scratch);
        const unsigned nb = lora_rx_decode(inverted, PAIRS, 6, b, 4, scratch);
        if (na + nb != 1) { printf("frame %d: plain %u inverted %u\n", n, na, nb); return 1; }
        if (which < 0) which = nb;
        if ((int)nb != which) { printf("frame %d: the working form changed\n", n); return 1; }
        const int8_t *good = nb ? inverted : plain, *bad = nb ? plain : inverted;
        const lora_packet_t *g = nb ? b : a;
        memcpy(copy, bad, sizeof(copy));
        elrs_mirror(copy, PAIRS);
        const unsigned nc = lora_rx_decode(copy, PAIRS, 6, c, 4, scratch);
        if (nc != 1 || memcmp(c[0].data, g->data, 8)) { printf("frame %d: mirrored search failed\n", n); return 1; }
        lora_rx_t *rx = lora_rx_init(6, scratch);
        const bool ok1 = lora_rx_track(rx, good, PAIRS, g->start, &t1);
        const bool ok2 = lora_rx_track(rx, copy, PAIRS, g->start, &t2);
        if (!ok1 || !ok2 || memcmp(t1.data, g->data, 8) || memcmp(t2.data, g->data, 8)) {
            printf("frame %d: tracking failed %d %d\n", n, ok1, ok2);
            return 1;
        }
        frames++;
    }
    printf("OK: %d frames, the decoder alone takes the %s form only\n", frames, which ? "inverted" : "plain");
    return 0;
}
