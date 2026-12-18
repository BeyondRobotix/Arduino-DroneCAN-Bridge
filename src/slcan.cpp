#include "slcan.h"

#include <string.h>

#ifndef BRIDGE_VERSION_HW
#define BRIDGE_VERSION_HW 0x10
#endif
#ifndef BRIDGE_VERSION_SW
#define BRIDGE_VERSION_SW 0x10
#endif

namespace slcan {

static const uint8_t kDlcLen[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
static const char    kHex[] = "0123456789ABCDEF";

// Data-phase multiplier used when the host never sends Y: 1 Mbit/s
// arbitration with a 4 Mbit/s data phase, the usual DroneCAN FD setting.
static constexpr uint8_t kDefaultDataFactor = 4;

uint8_t dlc_to_len(uint8_t dlc) { return kDlcLen[dlc & 0x0F]; }

int len_to_dlc(uint8_t len) {
    for (int i = 0; i < 16; i++) {
        if (kDlcLen[i] >= len) return i;
    }
    return -1;
}

static int hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static bool parse_hex(const char *s, size_t n, uint32_t &out) {
    out = 0;
    for (size_t i = 0; i < n; i++) {
        const int v = hex_val(s[i]);
        if (v < 0) return false;
        out = (out << 4) | uint32_t(v);
    }
    return true;
}

bool parse_frame(const char *line, size_t n, Frame &out) {
    if (n < 1) return false;
    out = Frame();
    switch (line[0]) {
        case 't': break;
        case 'T': out.ext = true; break;
        case 'r': out.rtr = true; break;
        case 'R': out.ext = true; out.rtr = true; break;
        case 'd': case 'b': out.fd = true; out.brs = true; break;
        case 'D': case 'B': out.fd = true; out.brs = true; out.ext = true; break;
        default: return false;
    }
    const size_t id_len = out.ext ? 8 : 3;
    if (n < 1 + id_len + 1) return false;

    uint32_t id;
    if (!parse_hex(line + 1, id_len, id)) return false;
    if (id > (out.ext ? 0x1FFFFFFFu : 0x7FFu)) return false;
    out.id = id;

    const int dlc = hex_val(line[1 + id_len]);
    if (dlc < 0) return false;
    if (!out.fd && dlc > 8) return false;
    out.len = dlc_to_len(uint8_t(dlc));

    const char  *p    = line + 2 + id_len;
    const size_t rest = n - (2 + id_len);
    if (out.rtr) {
        // A remote frame carries a DLC but no data.
        out.len = uint8_t(dlc);
        return rest == 0;
    }
    if (rest != size_t(out.len) * 2) return false;
    for (uint8_t i = 0; i < out.len; i++) {
        const int hi = hex_val(p[2 * i]);
        const int lo = hex_val(p[2 * i + 1]);
        if (hi < 0 || lo < 0) return false;
        out.data[i] = uint8_t((hi << 4) | lo);
    }
    return true;
}

size_t format_frame(const Frame &f, int32_t ts_ms, char *out, size_t cap) {
    if (cap < kMaxLine) return 0;
    const int dlc = len_to_dlc(f.len);
    if (dlc < 0 || (!f.fd && dlc > 8)) return 0;
    // An FD frame whose length is not a DLC step is padded up to the next one.
    const uint8_t len = dlc_to_len(uint8_t(dlc));

    size_t i = 0;
    char   c;
    if (f.fd)       c = f.ext ? 'D' : 'd';
    else if (f.rtr) c = f.ext ? 'R' : 'r';
    else            c = f.ext ? 'T' : 't';
    out[i++] = c;

    const int id_digits = f.ext ? 8 : 3;
    for (int k = id_digits - 1; k >= 0; k--) out[i++] = kHex[(f.id >> (4 * k)) & 0xF];
    out[i++] = kHex[dlc];
    if (!f.rtr) {
        for (uint8_t k = 0; k < len; k++) {
            const uint8_t b = k < f.len ? f.data[k] : 0;
            out[i++] = kHex[b >> 4];
            out[i++] = kHex[b & 0xF];
        }
    }
    if (ts_ms >= 0) {
        const uint32_t t = uint32_t(ts_ms) % 60000u;
        for (int k = 3; k >= 0; k--) out[i++] = kHex[(t >> (4 * k)) & 0xF];
    }
    out[i++] = '\r';
    return i;
}

uint8_t Engine::data_factor() const {
    if (data_bitrate_ == 0) return kDefaultDataFactor;
    return uint8_t(data_bitrate_ / bitrate_);
}

void Engine::force_close() {
    if (open_) backend_.close();
    open_ = false;
}

void Engine::feed(const char *s, size_t n) {
    for (size_t k = 0; k < n; k++) {
        const char c = s[k];
        if (c == '\r' || c == '\n') {
            // CR ends a command. LF only follows CR from CLI-style hosts
            // ("cmd\r\n"); a bare LF after an empty buffer is ignored.
            if (c == '\n' && line_len_ == 0 && !line_overflow_) continue;
            if (line_overflow_) {
                nack();
            } else {
                handle_line(line_, line_len_);
            }
            line_len_ = 0;
            line_overflow_ = false;
            continue;
        }
        if (line_len_ < sizeof(line_)) {
            line_[line_len_++] = c;
        } else {
            line_overflow_ = true;
        }
    }
}

void Engine::handle_line(const char *line, size_t n) {
    if (n == 0) {
        ack();
        return;
    }
    switch (line[0]) {
        case 'S': {
            // Lawicel bit rate codes S0..S8.
            static const uint32_t kRates[9] = {10000, 20000, 50000, 100000, 125000,
                                               250000, 500000, 800000, 1000000};
            if (open_ || n != 2 || line[1] < '0' || line[1] > '8') { nack(); return; }
            bitrate_ = kRates[line[1] - '0'];
            ack();
            return;
        }
        case 'Y': {
            // Data-phase bit rate in Mbit/s: Y1 Y2 Y4 Y5 Y8 (CANable 2 style).
            // Y0 returns to the default (x4 the arbitration rate).
            if (open_ || n != 2 || hex_val(line[1]) < 0 || line[1] > '9') { nack(); return; }
            data_bitrate_ = uint32_t(line[1] - '0') * 1000000u;
            ack();
            return;
        }
        case 'O':
        case 'L': {
            if (open_ || n != 1) { nack(); return; }
            uint8_t factor = kDefaultDataFactor;
            if (data_bitrate_ != 0) {
                if (data_bitrate_ % bitrate_ != 0) { nack(); return; }
                const uint32_t f = data_bitrate_ / bitrate_;
                if (f < 1 || f > 10) { nack(); return; }
                factor = uint8_t(f);
            }
            listen_only_ = (line[0] == 'L');
            if (!backend_.open(bitrate_, factor, listen_only_)) { nack(); return; }
            open_ = true;
            backend_.take_status();
            local_status_ = 0;
            ack();
            return;
        }
        case 'C':
            // Close is acknowledged even when already closed: hosts send it
            // repeatedly to reset an adapter of unknown state.
            force_close();
            ack();
            return;
        case 't': case 'T': case 'r': case 'R':
        case 'd': case 'D': case 'b': case 'B': {
            Frame f;
            if (!open_ || listen_only_ || !parse_frame(line, n, f)) { nack(); return; }
            if (!backend_.send(f)) {
                local_status_ |= ST_TX_FIFO_FULL;
                nack();
                return;
            }
            reply(f.ext ? "Z\r" : "z\r", 2);
            return;
        }
        case 'F': {
            if (!open_) { nack(); return; }
            const uint8_t st = uint8_t(backend_.take_status() | local_status_);
            local_status_ = 0;
            char buf[4] = {'F', kHex[st >> 4], kHex[st & 0xF], '\r'};
            reply(buf, sizeof(buf));
            return;
        }
        case 'Z':
            if (n != 2 || (line[1] != '0' && line[1] != '1')) { nack(); return; }
            timestamps_ = (line[1] == '1');
            ack();
            return;
        case 'V': {
            char buf[6] = {'V', kHex[BRIDGE_VERSION_HW >> 4], kHex[BRIDGE_VERSION_HW & 0xF],
                           kHex[BRIDGE_VERSION_SW >> 4], kHex[BRIDGE_VERSION_SW & 0xF], '\r'};
            reply(buf, sizeof(buf));
            return;
        }
        case 'v': {
            char buf[6] = {'v', kHex[BRIDGE_VERSION_SW >> 4], kHex[BRIDGE_VERSION_SW & 0xF],
                           '0', '0', '\r'};
            reply(buf, sizeof(buf));
            return;
        }
        case 'N': {
            char buf[6] = {'N', serial_[0], serial_[1], serial_[2], serial_[3], '\r'};
            reply(buf, sizeof(buf));
            return;
        }
        case 'M': case 'm': case 'X': case 'U': case 'W': case 'Q':
            // Acceptance filters, auto-poll, UART rate, mode registers: the
            // bridge forwards every frame and talks USB, so these are no-ops.
            ack();
            return;
        default:
            nack();
            return;
    }
}

}  // namespace slcan
