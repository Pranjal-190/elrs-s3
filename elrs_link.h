/* ExpressLRS 4.0 flight link rules on 2.4 GHz: packet CRC, hop sequence and sync. Portable C.
 * Modified from ChiplessLRS, which has the rules of ExpressLRS 3.x, December 2026. GPL-3.0. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define ELRS_HOPS         240
#define ELRS_SYNC_CHANNEL 40
#define ELRS_CHANNELS     12

typedef struct {
    uint8_t index, nonce, rate; /* rate is expresslrs_RFrates_e */
    unsigned denominator;       /* telemetry ratio 1:denominator, 1 if off */
    bool hybrid;                /* switch mode: Hybrid instead of Wide */
} elrs_sync_t;

/* uid is bytes 2 to 5 of the binding UID. Channel n is at 2400.4 + n MHz. */
void elrs_hop_sequence(const uint8_t uid[4], uint8_t sequence[ELRS_HOPS]);
/* Is the CRC right? All packets but sync are keyed with the whole packet counter. */
bool elrs_check(const uint8_t data[8], const uint8_t uid[4], uint8_t nonce);
/* Is this a sync packet of this link, with a good CRC? The model number is not compared. */
bool elrs_sync(const uint8_t data[8], const uint8_t uid[4], elrs_sync_t *sync);
/* Mirrors the spectrum of 8-bit IQ samples in place. ExpressLRS inverts IQ if UID[5] is odd. */
void elrs_mirror(int8_t *iq, unsigned pairs);
/* Pulse lengths in us from an RC packet, as an ExpressLRS receiver computes them. A packet holds
 * channels 1 to 4, the arming state as channel 5, and at most one other, which depends on the
 * nonce in Wide switch mode. The rest of us[] keeps its values. The denominator is not used. */
void elrs_channels(const uint8_t data[8], uint8_t nonce, unsigned denominator, bool hybrid,
                   uint16_t us[ELRS_CHANNELS]);
/* The same in CRSF units, 172 to 1811. They are never 0. */
void elrs_channels_crsf(const uint8_t data[8], uint8_t nonce, unsigned denominator, bool hybrid,
                        uint16_t crsf[ELRS_CHANNELS]);
