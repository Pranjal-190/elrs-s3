// Compares the telemetry packets and the data confirmation of elrs_link.c with ExpressLRS 4.0.1 itself.
// Runs in the native test environment of ExpressLRS. GPL-3.0.
#include <cstdint>
#include <cstring>
#include <unity.h>
#include "CRSFEndpoint.h"
#include "POWERMGNT.h"
#include "common.h"
#include "targets.h"
#include <OTA.h>
#include "stubborn_sender.h"
#include "telemetry_protocol.h"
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

static uint32_t state = 777;
static uint32_t rnd() { state ^= state << 13; state ^= state >> 17; state ^= state << 5; return state; }

void test_link_stats()
{
    OtaUpdateSerializers(smWideOr8ch, OTA4_PACKET_SIZE);
    for (int n = 0; n < 20000; n++) {
        for (int i = 0; i < 6; i++) UID[i] = rnd();
        OtaUpdateCrcInitFromUid();
        OtaNonce = rnd();
        const unsigned quality = rnd() % 101;
        const bool ack = rnd() & 1;
        WORD_ALIGNED_ATTR OTA_Packet_s pkt;
        memset(&pkt, 0, sizeof(pkt));
        elrs_link_stats((uint8_t *)&pkt, UID + 2, OtaNonce, quality, ack);
        OTA_Packet_s copy = pkt;
        TEST_ASSERT_TRUE(OtaValidatePacketCrc(&copy));
        copy = pkt;
        OtaNonce = OtaNonce + 1;
        TEST_ASSERT_FALSE(OtaValidatePacketCrc(&copy));
        TEST_ASSERT_EQUAL(PACKET_TYPE_LINKSTATS, pkt.std.type);
        TEST_ASSERT_EQUAL(0, pkt.std.data_dl.packageIndex);
        TEST_ASSERT_EQUAL(ack, pkt.std.data_dl.stubbornAck);
        const OTA_LinkStats_s *s = &pkt.std.data_dl.ul_link_stats.stats;
        TEST_ASSERT_EQUAL(quality, s->lq);
        TEST_ASSERT_EQUAL(1, s->modelMatch);
        TEST_ASSERT_EQUAL(0, s->trueDiversityAvailable);
        TEST_ASSERT_EQUAL(0, s->SNR);
        TEST_ASSERT_EQUAL(127, s->uplink_RSSI_1);
    }
}

// Messages of all lengths over a link that loses packets both ways must all end, however many parts
// come between two answers.
static_assert(ELRS_MSP_MAX_PACKAGES == 14, "UPLINK_RESYNC in elrs_link.c");
void test_uplink()
{
    StubbornSender sender;
    sender.setMaxPackageIndex(ELRS_MSP_MAX_PACKAGES);
    sender.UpdateTelemetryRate(250, 32, 1);
    elrs_uplink_t u = {1, 255, false};
    uint8_t message[ELRS_DATA_UL_BUFFER] = {0};
    for (int n = 0; n < 6000; n++) {
        if (n % 500 == 499) u = (elrs_uplink_t){1, 255, false}; // the receiver starts again
        sender.SetDataToTransmit(message, 1 + rnd() % sizeof(message));
        const int loss = n / 40 % 3 * 20;
        const int gap = 1 + n % 40;
        int turn = 0;
        while (sender.IsActive()) {
            TEST_ASSERT_LESS_THAN(200000, ++turn);
            uint8_t air[8] = {1};
            air[1] = sender.GetCurrentPayload(air + 2, ELRS4_DATA_UL_BYTES_PER_CALL);
            if ((int)(rnd() % 100) >= loss) elrs_uplink(&u, air);
            if (turn % gap == 0 && (int)(rnd() % 100) >= loss) sender.ConfirmCurrentPayload(u.ack);
        }
    }
}

void setUp() {}
void tearDown() {}
int main(int argc, char **argv)
{
    UNITY_BEGIN();
    RUN_TEST(test_link_stats);
    RUN_TEST(test_uplink);
    return UNITY_END();
}
