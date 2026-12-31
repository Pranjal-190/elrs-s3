/* See elrs_link.h. Follows FHSS.cpp, OTA.cpp and rx_main.cpp of ExpressLRS 4.0.1. */
#include "elrs_link.h"

#define CHANNELS 80
#define OTA_VERSION 4
#define UPLINK_RESYNC 14 /* ELRS_MSP_MAX_PACKAGES */

void elrs_hop_sequence(const uint8_t uid[4], uint8_t sequence[ELRS_HOPS]) {
    uint32_t seed = ((uint32_t)uid[0] << 24 | (uint32_t)uid[1] << 16 | (uint32_t)uid[2] << 8 | uid[3]) ^ OTA_VERSION;
    for (uint8_t *block = sequence; block < sequence + ELRS_HOPS; block += CHANNELS) {
        for (unsigned i = 0; i < CHANNELS; i++) block[i] = (uint8_t)i;
        block[0] = ELRS_SYNC_CHANNEL;
        block[ELRS_SYNC_CHANNEL] = 0;
        for (unsigned i = 1; i < CHANNELS; i++) {
            seed = (214013u * seed + 2531011u) & 0x7fffffffu;
            unsigned j = (seed >> 16) % (CHANNELS - 1) + 1;
            uint8_t t = block[i];
            block[i] = block[j];
            block[j] = t;
        }
    }
}

/* Of data[0] only the packet type counts. */
static unsigned crc14(const uint8_t data[8], const uint8_t uid[4], uint8_t key) {
    unsigned crc = ((unsigned)uid[2] << 8 | uid[3]) ^ OTA_VERSION << 8 ^ key;
    for (unsigned i = 0; i < 7; i++) {
        crc ^= (unsigned)(i ? data[i] : data[0] & 3) << 6;
        for (unsigned b = 0; b < 8; b++) crc = crc & 0x2000 ? crc << 1 ^ 0x2e57 : crc << 1;
        crc &= 0x3fff;
    }
    return crc;
}

bool elrs_check(const uint8_t data[8], const uint8_t uid[4], uint8_t nonce) {
    const bool sync = (data[0] & 3) == 2;
    return crc14(data, uid, sync ? 0 : nonce) == ((unsigned)(data[0] >> 2) << 8 | data[7]);
}

/* index, nonce, rate, then switch mode:1 ratio:3 gemini:1 protocol:2 free:1, UID[4], UID[5]. */
bool elrs_sync(const uint8_t data[8], const uint8_t uid[4], elrs_sync_t *sync) {
    if ((data[0] & 3) != 2 || !elrs_check(data, uid, 0)) return false;
    /* Model match changes the low six bits of the last byte. */
    if (data[5] != uid[2] || (data[6] ^ uid[3]) & 0xc0 || data[1] >= ELRS_HOPS) return false;
    const unsigned ratio = data[4] >> 1 & 7; /* 0 off, 1 is 1:128, 7 is 1:2 */
    sync->index = data[1];
    sync->nonce = data[2];
    sync->rate = data[3];
    sync->denominator = ratio ? 1u << (8 - ratio) : 1;
    sync->hybrid = data[4] & 1;
    return true;
}

void elrs_link_stats(uint8_t data[8], const uint8_t uid[4], uint8_t nonce, unsigned quality, bool ack) {
    data[0] = 0;                              /* link statistics */
    data[1] = (uint8_t)(ack ? 128 : 0);       /* part 0 of a data message: none */
    data[2] = 127;                            /* -dBm */
    data[3] = 128;                            /* no second antenna, the model matches */
    data[4] = (uint8_t)(quality > 100 ? 100 : quality);
    data[5] = data[6] = 0;                    /* SNR, data */
    const unsigned crc = crc14(data, uid, nonce);
    data[0] |= (uint8_t)(crc >> 8 << 2);
    data[7] = (uint8_t)crc;
}

void elrs_uplink(elrs_uplink_t *u, const uint8_t data[8]) {
    const uint8_t part = data[1] & 127;
    if (part == u->last) return;
    if (part == UPLINK_RESYNC || (part == 0 && u->expected > 1))
        u->expected = 1;
    else if (part && part == u->expected)
        u->expected++;
    else if (part == 1)
        u->expected = 2;
    else
        return;
    u->last = part;
    u->ack = !u->ack;
}

void elrs_mirror(int8_t *iq, unsigned pairs) {
    for (int8_t *q = iq + 1, *end = iq + 2 * pairs; q < end; q += 2) *q = (int8_t)(*q == -128 ? 127 : -*q);
}

/* The rounding of crsf_protocol.h, by way of the CRSF scale: 172 to 1811 is 988 to 2012 us. */
static unsigned scale(unsigned x, unsigned in_min, unsigned in_max, unsigned out_min, unsigned out_max) {
    return ((x - in_min) * (out_max - out_min) * 2 / (in_max - in_min) + out_min * 2 + 1) / 2;
}
static uint16_t crsf_us(unsigned crsf) {
    return (uint16_t)scale(crsf, 172, 1811, 988, 2012);
}
static unsigned steps_crsf(unsigned value, unsigned top) {
    return value * (1792 - 191) / top + 191;
}

void elrs_channels_crsf(const uint8_t data[8], uint8_t nonce, unsigned denominator, bool hybrid,
                        uint16_t crsf[ELRS_CHANNELS]) {
    (void)denominator;
    const uint64_t bits = data[1] | data[2] << 8 | (uint64_t)data[3] << 16 | (uint64_t)data[4] << 24 |
                          (uint64_t)data[5] << 32;
    for (unsigned i = 0; i < 4; i++) crsf[i] = (uint16_t)(scale((unsigned)(bits >> 10 * i) & 1023, 0, 1023, 172, 1811));
    crsf[4] = (uint16_t)(data[6] >> 7 ? 1792 : 191); /* armed */
    if (hybrid) {
        const unsigned index = data[6] >> 3 & 7, value = data[6] & 7;
        if (index >= 6)
            crsf[11] = (uint16_t)(steps_crsf(data[6] & 15, 15));
        else
            crsf[5 + index] = (uint16_t)(!value ? 191 : value == 5 ? 1792 : value > 5 ? 992 : value * 240 + 391);
    } else {
        const unsigned index = ((nonce & 7) + (nonce >> 3 & 1)) % 8;
        if (index < 7) crsf[5 + index] = (uint16_t)(steps_crsf(data[6] & 63, 63));
    }
}

void elrs_channels(const uint8_t data[8], uint8_t nonce, unsigned denominator, bool hybrid,
                   uint16_t us[ELRS_CHANNELS]) {
    uint16_t crsf[ELRS_CHANNELS] = {0};
    elrs_channels_crsf(data, nonce, denominator, hybrid, crsf);
    for (unsigned i = 0; i < ELRS_CHANNELS; i++)
        if (crsf[i]) us[i] = crsf_us(crsf[i]);
}
