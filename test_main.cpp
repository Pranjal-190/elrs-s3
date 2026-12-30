// Compares elrs_link.c with the packet and hopping code of ExpressLRS 4.0.1 itself.
// Runs in the native test environment of ExpressLRS. GPL-3.0.
#include <cstdint>
#include <cstring>
#include <unity.h>
#include "CRSFEndpoint.h"
#include "POWERMGNT.h"
#include "common.h"
#include "targets.h"
#include <FHSS.h>
#include <OTA.h>
extern "C" {
#include "elrs_link.h"
}

class MockEndpoint : public CRSFEndpoint
{
public:
    MockEndpoint() : CRSFEndpoint((crsf_addr_e)1) {}
    void handleMessage(const crsf_header_t *message) override {}
};
CRSFEndpoint *crsfEndpoint = new MockEndpoint();
uint32_t ChannelData[CRSF_NUM_CHANNELS];
uint8_t UID[6];
elrsLinkStatistics_t linkStats;

static uint32_t state = 12345;
static uint32_t rnd() { state ^= state << 13; state ^= state >> 17; state ^= state << 5; return state; }
static void newUid() { for (int i = 0; i < 6; i++) UID[i] = rnd(); OtaUpdateCrcInitFromUid(); }

void test_hops()
{
    for (int n = 0; n < 2000; n++) {
        newUid();
        // uidMacSeedGet() of common.cpp, which the native build leaves out
        FHSSrandomiseFHSSsequence(((uint32_t)UID[2] << 24) + ((uint32_t)UID[3] << 16) + ((uint32_t)UID[4] << 8) + (UID[5] ^ OTA_VERSION_ID));
        TEST_ASSERT_EQUAL(ELRS_HOPS, FHSSgetSequenceCount());
        TEST_ASSERT_EQUAL(ELRS_SYNC_CHANNEL, sync_channel);
        uint8_t mine[ELRS_HOPS];
        elrs_hop_sequence(UID + 2, mine);
        TEST_ASSERT_EQUAL_MEMORY(FHSSsequence, mine, ELRS_HOPS);
    }
}

static void rc(OtaSwitchMode_e mode)
{
    OtaUpdateSerializers(mode, OTA4_PACKET_SIZE);
    for (int n = 0; n < 20000; n++) {
        if (n % 64 == 0) newUid();
        OtaNonce = rnd();
        uint32_t sent[CRSF_NUM_CHANNELS];
        for (int i = 0; i < CRSF_NUM_CHANNELS; i++) sent[i] = CRSF_CHANNEL_VALUE_MIN + rnd() % (CRSF_CHANNEL_VALUE_MAX - CRSF_CHANNEL_VALUE_MIN + 1);
        WORD_ALIGNED_ATTR OTA_Packet_s pkt;
        memset(&pkt, 0, sizeof(pkt));
        OtaPackChannelData(&pkt, sent, rnd() & 1);
        OtaGeneratePacketCrc(&pkt);
        uint8_t air[8];
        memcpy(air, &pkt, 8);
        for (int k = 0; k < 256; k++) TEST_ASSERT_EQUAL(k == OtaNonce, elrs_check(air, UID + 2, k));
        for (int b = 0; b < 64; b++) {
            air[b / 8] ^= 1 << b % 8;
            if ((air[0] & 3) != 2) TEST_ASSERT_FALSE(elrs_check(air, UID + 2, OtaNonce));
            air[b / 8] ^= 1 << b % 8;
        }
        uint32_t theirs[CRSF_NUM_CHANNELS] = {0};
        uint16_t mine[ELRS_CHANNELS] = {0}, us[ELRS_CHANNELS] = {0};
        OtaUnpackChannelData(&pkt, theirs);
        elrs_channels_crsf(air, OtaNonce, 2, mode == smHybridOr16ch, mine);
        elrs_channels(air, OtaNonce, 2, mode == smHybridOr16ch, us);
        for (int i = 0; i < ELRS_CHANNELS; i++) {
            TEST_ASSERT_EQUAL(theirs[i], mine[i]);
            TEST_ASSERT_TRUE(mine[i] ? us[i] >= 988 && us[i] <= 2012 : us[i] == 0);
        }
        for (int i = 0; i < 4; i++) TEST_ASSERT_INT_WITHIN(2, sent[i], mine[i]);
    }
}
void test_rc_wide() { rc(smWideOr8ch); }
void test_rc_hybrid() { rc(smHybridOr16ch); }

void test_sync()
{
    OtaUpdateSerializers(smWideOr8ch, OTA4_PACKET_SIZE);
    static const unsigned denominators[] = {1, 128, 64, 32, 16, 8, 4, 2};
    for (int n = 0; n < 20000; n++) {
        newUid();
        OtaNonce = rnd();
        const unsigned ratio = rnd() % 8, hybrid = rnd() & 1, model = rnd() & 0x3f;
        WORD_ALIGNED_ATTR OTA_Packet_s pkt;
        memset(&pkt, 0, sizeof(pkt));
        // As GenerateSyncPacketData() of tx_main.cpp
        pkt.std.type = PACKET_TYPE_SYNC;
        OTA_Sync_s *s = &pkt.std.sync;
        s->fhssIndex = rnd() % ELRS_HOPS;
        s->nonce = OtaNonce;
        s->rfRateEnum = RATE_LORA_2G4_250HZ;
        s->switchEncMode = hybrid;
        s->newTlmRatio = ratio;
        s->geminiMode = rnd() & 1;
        s->otaProtocol = 0;
        s->UID4 = UID[4];
        s->UID5 = UID[5];
        if (n & 1) s->UID5 ^= (~model) & MODELMATCH_MASK;
        OtaGeneratePacketCrc(&pkt);
        uint8_t air[8];
        memcpy(air, &pkt, 8);
        elrs_sync_t got;
        TEST_ASSERT_TRUE(elrs_sync(air, UID + 2, &got));
        TEST_ASSERT_EQUAL(s->fhssIndex, got.index);
        TEST_ASSERT_EQUAL(OtaNonce, got.nonce);
        TEST_ASSERT_EQUAL(RATE_LORA_2G4_250HZ, got.rate);
        TEST_ASSERT_EQUAL(denominators[ratio], got.denominator);
        TEST_ASSERT_EQUAL(hybrid, got.hybrid);
        uint8_t other[4];
        memcpy(other, UID + 2, 4);
        other[2] ^= 1;
        TEST_ASSERT_FALSE(elrs_sync(air, other, &got));
    }
}

void setUp() {}
void tearDown() {}
int main(int argc, char **argv)
{
    UNITY_BEGIN();
    RUN_TEST(test_hops);
    RUN_TEST(test_rc_wide);
    RUN_TEST(test_rc_hybrid);
    RUN_TEST(test_sync);
    return UNITY_END();
}
