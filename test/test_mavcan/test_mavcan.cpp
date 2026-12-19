// Host tests for MAVLink CAN forwarding: pio test -e native
#include <string.h>
#include <vector>

#include <unity.h>

#include "../../src/mavcan.cpp"
#include "../../src/slcan.cpp"
#include "vectors.h"

using slcan::Frame;

struct FakeBus : slcan::CanBackend {
    bool is_open = false;
    uint32_t bitrate = 0;
    uint8_t factor = 0;
    std::vector<Frame> sent;
    bool open(uint32_t b, uint8_t f, bool) override { bitrate = b; factor = f; is_open = true; return true; }
    void close() override { is_open = false; }
    bool send(const Frame &f) override { sent.push_back(f); return true; }
    uint8_t take_status() override { return 0; }
};

static std::vector<uint8_t> out;
static void writer(const uint8_t *s, size_t n, void *) { out.insert(out.end(), s, s + n); }

static FakeBus *b1, *b2;
static mav::Bridge *br;

void setUp() {
    out.clear();
    b1 = new FakeBus();
    b2 = new FakeBus();
    slcan::CanBackend *buses[2] = {b1, b2};
    br = new mav::Bridge(buses, writer, nullptr, 1000000, 4);
}
void tearDown() { delete br; delete b1; delete b2; }

template <size_t N>
static bool feed(const uint8_t (&pkt)[N], uint32_t now = 0) { return br->feed(pkt, N, now); }

template <size_t N>
static void assert_out(const uint8_t (&want)[N]) {
    TEST_ASSERT_EQUAL(N, out.size());
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, out.data(), N);
}

void test_heartbeat_matches_pymavlink() {
    // Sequence numbers 0 and 1 are used up first, as in the vector.
    br->send_heartbeat(); br->send_heartbeat(); out.clear();
    br->send_heartbeat();
    assert_out(kHeartbeat);
}

void test_forward_selects_bus_and_acks() {
    TEST_ASSERT_TRUE(feed(kGcsForwardBus2));
    TEST_ASSERT_EQUAL(1, br->active_bus());
    TEST_ASSERT_TRUE(b2->is_open);
    TEST_ASSERT_FALSE(b1->is_open);
    TEST_ASSERT_EQUAL_UINT32(1000000, b2->bitrate);
    TEST_ASSERT_EQUAL_UINT8(4, b2->factor);
    assert_out(kAckForward);
}

void test_rx_frame_to_host_matches_pymavlink() {
    feed(kGcsForwardBus2);
    out.clear();
    Frame f;
    f.ext = true; f.id = 0x1F2B3C4D; f.len = 2; f.data[0] = 0xDE; f.data[1] = 0xAD;
    br->on_can_rx(1, f);
    assert_out(kBridgeCanFrame);
    // Frames from the other bus are not forwarded.
    out.clear();
    br->on_can_rx(0, f);
    TEST_ASSERT_EQUAL(0, out.size());
}

void test_host_frames_are_sent() {
    feed(kGcsForwardBus2);
    TEST_ASSERT_TRUE(feed(kGcsCanFrameBus1));
    TEST_ASSERT_TRUE(feed(kGcsCanFdFrameBus1));
    TEST_ASSERT_EQUAL(2, b2->sent.size());
    const Frame &a = b2->sent[0];
    TEST_ASSERT_TRUE(a.ext);
    TEST_ASSERT_FALSE(a.fd);
    TEST_ASSERT_EQUAL_HEX32(0x1F2B3C4D, a.id);
    TEST_ASSERT_EQUAL_UINT8(3, a.len);
    TEST_ASSERT_EQUAL_HEX8(0x33, a.data[2]);
    const Frame &d = b2->sent[1];
    TEST_ASSERT_TRUE(d.fd);
    TEST_ASSERT_EQUAL_HEX32(0x10203, d.id);
    TEST_ASSERT_EQUAL_UINT8(12, d.len);
    TEST_ASSERT_EQUAL_HEX8(12, d.data[11]);
}

void test_frames_for_inactive_bus_dropped() {
    TEST_ASSERT_TRUE(feed(kGcsCanFrameBus1));   // nothing forwarding yet
    TEST_ASSERT_EQUAL(0, b1->sent.size() + b2->sent.size());
}

void test_stop_and_timeout() {
    feed(kGcsForwardBus2, 1000);
    feed(kGcsStop, 1500);
    TEST_ASSERT_EQUAL(-1, br->active_bus());
    TEST_ASSERT_FALSE(b2->is_open);

    feed(kGcsForwardBus2, 2000);
    br->poll(6900);
    TEST_ASSERT_EQUAL(1, br->active_bus());
    br->poll(7100);                               // > 5 s since the last command
    TEST_ASSERT_EQUAL(-1, br->active_bus());
}

void test_filter() {
    feed(kGcsForwardBus2);
    feed(kGcsFilterReplace);                      // DroneCAN types 341 and 1
    out.clear();
    Frame ns;  // NodeStatus (341) from node 100, priority 16
    ns.ext = true; ns.id = (16u << 24) | (341u << 8) | 100; ns.len = 7;
    br->on_can_rx(1, ns);
    TEST_ASSERT_TRUE(out.size() > 0);
    out.clear();
    Frame other = ns;
    other.id = (16u << 24) | (1063u << 8) | 100;
    br->on_can_rx(1, other);
    TEST_ASSERT_EQUAL(0, out.size());
    // Service frame: type ID in bits 16-23. GetNodeInfo is 1.
    Frame svc = ns;
    svc.id = (16u << 24) | (1u << 16) | 0x80 | (125u << 8) | 100;
    br->on_can_rx(1, svc);
    TEST_ASSERT_TRUE(out.size() > 0);
}

void test_bad_crc_ignored() {
    uint8_t pkt[sizeof(kGcsForwardBus2)];
    memcpy(pkt, kGcsForwardBus2, sizeof(pkt));
    pkt[sizeof(pkt) - 1] ^= 0xFF;
    TEST_ASSERT_FALSE(br->feed(pkt, sizeof(pkt), 0));
    TEST_ASSERT_EQUAL(-1, br->active_bus());
    // The parser recovers for the next packet.
    TEST_ASSERT_TRUE(feed(kGcsForwardBus2));
}

void test_byte_at_a_time() {
    bool any = false;
    for (size_t i = 0; i < sizeof(kGcsForwardBus2); i++) {
        TEST_ASSERT_TRUE(i == 0 || br->parsing() || any);
        any |= br->feed(&kGcsForwardBus2[i], 1, 0);
    }
    TEST_ASSERT_TRUE(any);
    TEST_ASSERT_FALSE(br->parsing());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_heartbeat_matches_pymavlink);
    RUN_TEST(test_forward_selects_bus_and_acks);
    RUN_TEST(test_rx_frame_to_host_matches_pymavlink);
    RUN_TEST(test_host_frames_are_sent);
    RUN_TEST(test_frames_for_inactive_bus_dropped);
    RUN_TEST(test_stop_and_timeout);
    RUN_TEST(test_filter);
    RUN_TEST(test_bad_crc_ignored);
    RUN_TEST(test_byte_at_a_time);
    return UNITY_END();
}
