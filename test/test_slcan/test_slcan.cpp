// Host tests for the SLCAN engine: pio test -e native
#include <string.h>
#include <string>
#include <vector>

#include <unity.h>

#include "../../src/slcan.cpp"

using slcan::Frame;

struct FakeBackend : slcan::CanBackend {
    bool open_ok = true, send_ok = true, is_open = false, listen = false;
    uint32_t bitrate = 0;
    uint8_t factor = 0, status = 0;
    std::vector<Frame> sent;
    bool open(uint32_t b, uint8_t f, bool l) override {
        bitrate = b; factor = f; listen = l;
        is_open = open_ok;
        return open_ok;
    }
    void close() override { is_open = false; }
    bool send(const Frame &f) override {
        if (send_ok) sent.push_back(f);
        return send_ok;
    }
    uint8_t take_status() override { uint8_t s = status; status = 0; return s; }
};

static std::string out;
static void writer(const char *s, size_t n, void *) { out.append(s, n); }

static FakeBackend *be;
static slcan::Engine *eng;

void setUp() {
    out.clear();
    be = new FakeBackend();
    eng = new slcan::Engine(*be, writer, nullptr, "ABCD");
}
void tearDown() { delete eng; delete be; }

static std::string cmd(const char *s) {
    out.clear();
    eng->feed(s, strlen(s));
    return out;
}

// The exact init sequence pydronecan (DroneCAN GUI Tool) sends.
void test_pydronecan_init() {
    TEST_ASSERT_EQUAL_STRING("\r", cmd("\r").c_str());
    TEST_ASSERT_EQUAL_STRING("\r", cmd("C\r").c_str());
    TEST_ASSERT_EQUAL_STRING("\r", cmd("S8\r").c_str());
    TEST_ASSERT_EQUAL_STRING("\r", cmd("O\r").c_str());
    TEST_ASSERT_TRUE(be->is_open);
    TEST_ASSERT_EQUAL_UINT32(1000000, be->bitrate);
    TEST_ASSERT_EQUAL_UINT8(4, be->factor);
    TEST_ASSERT_FALSE(be->listen);
    TEST_ASSERT_EQUAL_STRING("F00\r", cmd("F\r").c_str());
    // Shutdown: C repeated.
    TEST_ASSERT_EQUAL_STRING("\r\r\r", cmd("C\rC\rC\r").c_str());
    TEST_ASSERT_FALSE(be->is_open);
}

void test_send_ext_and_std() {
    cmd("S6\rO\r");
    TEST_ASSERT_EQUAL_STRING("Z\r", cmd("T1F2B3C4D3010203\r").c_str());
    TEST_ASSERT_EQUAL_STRING("z\r", cmd("t1232AABB\r").c_str());
    TEST_ASSERT_EQUAL(2, be->sent.size());
    const Frame &a = be->sent[0];
    TEST_ASSERT_TRUE(a.ext);
    TEST_ASSERT_FALSE(a.fd);
    TEST_ASSERT_EQUAL_HEX32(0x1F2B3C4D, a.id);
    TEST_ASSERT_EQUAL_UINT8(3, a.len);
    TEST_ASSERT_EQUAL_UINT8(0x03, a.data[2]);
    const Frame &b = be->sent[1];
    TEST_ASSERT_FALSE(b.ext);
    TEST_ASSERT_EQUAL_HEX32(0x123, b.id);
    TEST_ASSERT_EQUAL_UINT8(0xBB, b.data[1]);
}

void test_send_fd() {
    cmd("O\r");
    std::string line = "D0000ABCD9";  // DLC 9 = 12 bytes
    for (int i = 0; i < 12; i++) line += "5A";
    line += "\r";
    TEST_ASSERT_EQUAL_STRING("Z\r", cmd(line.c_str()).c_str());
    TEST_ASSERT_TRUE(be->sent[0].fd);
    TEST_ASSERT_TRUE(be->sent[0].brs);
    TEST_ASSERT_EQUAL_UINT8(12, be->sent[0].len);
}

void test_rejects() {
    TEST_ASSERT_EQUAL_STRING("\a", cmd("T000000010\r").c_str());     // closed
    cmd("O\r");
    TEST_ASSERT_EQUAL_STRING("\a", cmd("O\r").c_str());              // already open
    TEST_ASSERT_EQUAL_STRING("\a", cmd("S8\r").c_str());             // open
    TEST_ASSERT_EQUAL_STRING("\a", cmd("T0000000129\r").c_str());    // wrong data length
    TEST_ASSERT_EQUAL_STRING("\a", cmd("T000000019AA\r").c_str());   // DLC 9 classic
    TEST_ASSERT_EQUAL_STRING("\a", cmd("t8000\r").c_str());          // 11-bit ID > 0x7FF
    TEST_ASSERT_EQUAL_STRING("\a", cmd("T2000000000\r").c_str());    // 29-bit ID too big
    TEST_ASSERT_EQUAL_STRING("\a", cmd("T0000000G0\r").c_str());     // bad hex
    TEST_ASSERT_EQUAL_STRING("\a", cmd("?\r").c_str());
    be->send_ok = false;
    TEST_ASSERT_EQUAL_STRING("\a", cmd("T000000010\r").c_str());
    TEST_ASSERT_EQUAL_STRING("F02\r", cmd("F\r").c_str());          // TX FIFO full
}

void test_listen_only() {
    TEST_ASSERT_EQUAL_STRING("\r", cmd("L\r").c_str());
    TEST_ASSERT_TRUE(be->listen);
    TEST_ASSERT_EQUAL_STRING("\a", cmd("T000000010\r").c_str());
}

void test_data_rate() {
    TEST_ASSERT_EQUAL_STRING("\r\r", cmd("S6\rY2\r").c_str());   // 500k / 2M
    TEST_ASSERT_EQUAL_STRING("\r", cmd("O\r").c_str());
    TEST_ASSERT_EQUAL_UINT8(4, be->factor);
    cmd("C\rS6\rY5\r");                                         // 5M / 500k = 10
    cmd("O\r");
    TEST_ASSERT_EQUAL_UINT8(10, be->factor);
    cmd("C\rS7\rY2\r");                                         // 2M / 800k: not whole
    TEST_ASSERT_EQUAL_STRING("\a", cmd("O\r").c_str());
}

void test_open_failure() {
    be->open_ok = false;
    TEST_ASSERT_EQUAL_STRING("\a", cmd("O\r").c_str());
    TEST_ASSERT_FALSE(eng->is_open());
}

void test_misc_commands() {
    TEST_ASSERT_EQUAL_STRING("NABCD\r", cmd("N\r").c_str());
    TEST_ASSERT_EQUAL_STRING("V1010\r", cmd("V\r").c_str());
    TEST_ASSERT_EQUAL_STRING("\r", cmd("Z0\r").c_str());
    TEST_ASSERT_FALSE(eng->timestamps());
    TEST_ASSERT_EQUAL_STRING("\r", cmd("M00000000\r").c_str());
    // CR LF line endings (CLI-style hosts) give one reply per command.
    TEST_ASSERT_EQUAL_STRING("\r", cmd("C\r\n").c_str());
}

void test_split_feed() {
    cmd("O\r");
    out.clear();
    const char *s = "T00000010";
    eng->feed(s, strlen(s));
    TEST_ASSERT_EQUAL_STRING("", out.c_str());
    eng->feed("0\r", 2);
    TEST_ASSERT_EQUAL_STRING("Z\r", out.c_str());
}

void test_overlong_line() {
    std::string s(400, 'T');
    s += "\r";
    TEST_ASSERT_EQUAL_STRING("\a", cmd(s.c_str()).c_str());
    TEST_ASSERT_EQUAL_STRING("\r", cmd("\r").c_str());
}

static std::string fmt(const Frame &f, int32_t ts) {
    char buf[slcan::kMaxLine];
    const size_t n = slcan::format_frame(f, ts, buf, sizeof(buf));
    return std::string(buf, n);
}

void test_format() {
    Frame f;
    f.ext = true; f.id = 0x18EF1234; f.len = 2; f.data[0] = 0xDE; f.data[1] = 0xAD;
    TEST_ASSERT_EQUAL_STRING("T18EF12342DEAD\r", fmt(f, -1).c_str());
    TEST_ASSERT_EQUAL_STRING("T18EF12342DEADEA5F\r", fmt(f, 59999).c_str());
    TEST_ASSERT_EQUAL_STRING("T18EF12342DEAD0000\r", fmt(f, 60000).c_str());
    Frame s; s.id = 0x7FF; s.len = 0;
    TEST_ASSERT_EQUAL_STRING("t7FF0\r", fmt(s, -1).c_str());
    Frame r; r.rtr = true; r.id = 0x10; r.len = 4;
    TEST_ASSERT_EQUAL_STRING("r0104\r", fmt(r, -1).c_str());
    Frame d; d.fd = true; d.ext = true; d.id = 1; d.len = 10;  // padded to 12
    for (int i = 0; i < 10; i++) d.data[i] = 0x11;
    TEST_ASSERT_EQUAL_STRING("D000000019111111111111111111110000\r", fmt(d, -1).c_str());
}

void test_round_trip_through_pydronecan_rules() {
    // A 64-byte FD frame formatted, then parsed back as a host command.
    Frame d; d.fd = true; d.ext = true; d.id = 0x1ABCDEF0; d.len = 64;
    for (int i = 0; i < 64; i++) d.data[i] = uint8_t(i);
    std::string line = fmt(d, -1);
    TEST_ASSERT_EQUAL(1 + 8 + 1 + 128 + 1, line.size());
    Frame p;
    TEST_ASSERT_TRUE(slcan::parse_frame(line.c_str(), line.size() - 1, p));
    TEST_ASSERT_EQUAL_HEX32(d.id, p.id);
    TEST_ASSERT_EQUAL_UINT8(64, p.len);
    TEST_ASSERT_EQUAL_MEMORY(d.data, p.data, 64);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_pydronecan_init);
    RUN_TEST(test_send_ext_and_std);
    RUN_TEST(test_send_fd);
    RUN_TEST(test_rejects);
    RUN_TEST(test_listen_only);
    RUN_TEST(test_data_rate);
    RUN_TEST(test_open_failure);
    RUN_TEST(test_misc_commands);
    RUN_TEST(test_split_feed);
    RUN_TEST(test_overlong_line);
    RUN_TEST(test_format);
    RUN_TEST(test_round_trip_through_pydronecan_rules);
    return UNITY_END();
}
