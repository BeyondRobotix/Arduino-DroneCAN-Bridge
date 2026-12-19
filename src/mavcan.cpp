#include "mavcan.h"

#include <string.h>

namespace mav {

static constexpr uint32_t kForwardTimeoutMs = 5000;
static constexpr uint32_t kIdExtended = 1UL << 31;
static constexpr uint32_t kIdRemote   = 1UL << 30;

uint16_t crc_extra(uint16_t msgid, bool &known) {
    known = true;
    switch (msgid) {
        case MSG_HEARTBEAT:         return 50;
        case MSG_COMMAND_LONG:      return 152;
        case MSG_COMMAND_ACK:       return 143;
        case MSG_CAN_FRAME:         return 132;
        case MSG_CANFD_FRAME:       return 4;
        case MSG_CAN_FILTER_MODIFY: return 8;
        default: known = false; return 0;
    }
}

// CRC-16/MCRF4XX (X.25 accumulate), as MAVLink uses.
static uint16_t crc_acc(uint8_t b, uint16_t crc) {
    uint8_t tmp = b ^ uint8_t(crc & 0xFF);
    tmp ^= uint8_t(tmp << 4);
    return uint16_t((crc >> 8) ^ (uint16_t(tmp) << 8) ^ (uint16_t(tmp) << 3) ^ (tmp >> 4));
}

static uint16_t crc_buf(const uint8_t *p, size_t n, uint16_t crc) {
    for (size_t i = 0; i < n; i++) crc = crc_acc(p[i], crc);
    return crc;
}

// Header layout after STX: len, incompat, compat, seq, sys, comp, msgid[3].
bool Parser::feed(uint8_t c) {
    switch (state_) {
        case IDLE:
            if (c == kStx2) {
                buf_[0] = c;
                have_ = 1;
                state_ = HEADER;
            }
            return false;
        case HEADER:
            buf_[have_++] = c;
            if (have_ == 10) {
                const uint8_t len = buf_[1];
                const bool signed_pkt = (buf_[2] & 0x01) != 0;
                need_ = 10 + size_t(len) + 2 + (signed_pkt ? 13 : 0);
                state_ = BODY;
            }
            return false;
        case BODY:
            buf_[have_++] = c;
            if (have_ < need_) return false;
            state_ = IDLE;
            {
                const uint8_t  len   = buf_[1];
                const uint32_t msgid = uint32_t(buf_[7]) | (uint32_t(buf_[8]) << 8) |
                                       (uint32_t(buf_[9]) << 16);
                bool known;
                const uint16_t extra = crc_extra(uint16_t(msgid), known);
                if (!known || msgid > 0xFFFF) return false;
                uint16_t crc = crc_buf(buf_ + 1, 9 + len, 0xFFFF);
                crc = crc_acc(uint8_t(extra), crc);
                const uint16_t got = uint16_t(buf_[10 + len] | (buf_[11 + len] << 8));
                if (crc != got) return false;
                msg_.msgid  = msgid;
                msg_.sysid  = buf_[5];
                msg_.compid = buf_[6];
                msg_.len    = len;
                memset(msg_.payload, 0, sizeof(msg_.payload));
                memcpy(msg_.payload, buf_ + 10, len);
                return true;
            }
    }
    return false;
}

size_t pack(uint8_t *out, uint8_t seq, uint8_t sysid, uint8_t compid,
            uint16_t msgid, const uint8_t *payload, uint8_t len) {
    while (len > 1 && payload[len - 1] == 0) len--;
    out[0] = kStx2;
    out[1] = len;
    out[2] = 0;  // incompat flags
    out[3] = 0;  // compat flags
    out[4] = seq;
    out[5] = sysid;
    out[6] = compid;
    out[7] = uint8_t(msgid);
    out[8] = uint8_t(msgid >> 8);
    out[9] = 0;
    memcpy(out + 10, payload, len);
    bool known;
    uint16_t crc = crc_buf(out + 1, 9 + len, 0xFFFF);
    crc = crc_acc(uint8_t(crc_extra(msgid, known)), crc);
    out[10 + len] = uint8_t(crc);
    out[11 + len] = uint8_t(crc >> 8);
    return 12 + size_t(len);
}

static uint32_t get_u32(const uint8_t *p) {
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

static float get_f32(const uint8_t *p) {
    const uint32_t u = get_u32(p);
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

void Bridge::send(uint16_t msgid, const uint8_t *payload, uint8_t len) {
    uint8_t pkt[kMaxPacket];
    const size_t n = pack(pkt, seq_++, kSysId, kCompId, msgid, payload, len);
    write_(pkt, n, ctx_);
}

void Bridge::send_heartbeat() {
    // custom_mode, type GENERIC, autopilot INVALID, base_mode, state ACTIVE, version 3
    const uint8_t p[9] = {0, 0, 0, 0, 0, 8, 0, 4, 3};
    send(MSG_HEARTBEAT, p, sizeof(p));
}

bool Bridge::feed(const uint8_t *s, size_t n, uint32_t now_ms) {
    bool any = false;
    for (size_t i = 0; i < n; i++) {
        if (parser_.feed(s[i])) {
            any = true;
            handle(parser_.msg(), now_ms);
        }
    }
    return any;
}

void Bridge::handle(const Message &m, uint32_t now_ms) {
    switch (m.msgid) {
        case MSG_COMMAND_LONG:      handle_command_long(m, now_ms); break;
        case MSG_CAN_FRAME:         handle_frame(m, false); break;
        case MSG_CANFD_FRAME:       handle_frame(m, true); break;
        case MSG_CAN_FILTER_MODIFY: handle_filter(m); break;
        default: break;
    }
}

// COMMAND_LONG wire order: param1..7 (float), command u16, target_system,
// target_component, confirmation.
void Bridge::handle_command_long(const Message &m, uint32_t now_ms) {
    const uint16_t command = uint16_t(m.payload[28] | (m.payload[29] << 8));
    const uint8_t  target  = m.payload[30];
    if (target != 0 && target != kSysId) return;
    if (command != CMD_CAN_FORWARD) return;

    const int bus = int(get_f32(m.payload)) - 1;   // param1 counts from 1
    uint8_t result = 0;                             // MAV_RESULT_ACCEPTED
    if (bus < 0) {
        stop();
    } else if (bus >= kNumBuses || buses_[bus] == nullptr) {
        result = 4;                                 // MAV_RESULT_FAILED
    } else {
        if (bus != active_) {
            stop();
            if (buses_[bus]->open(bitrate_, data_factor_, false)) {
                active_ = bus;
            } else {
                result = 4;
            }
        }
        gcs_sys_  = m.sysid;
        gcs_comp_ = m.compid;
        last_forward_ms_ = now_ms;
    }
    // COMMAND_ACK: command u16, result, progress, result_param2 i32,
    // target_system, target_component.
    uint8_t ack[10] = {uint8_t(command), uint8_t(command >> 8), result, 0, 0, 0, 0, 0,
                       m.sysid, m.compid};
    send(MSG_COMMAND_ACK, ack, sizeof(ack));
}

// CAN_FRAME / CANFD_FRAME wire order: id u32, target_system, target_component,
// bus, len, data.
void Bridge::handle_frame(const Message &m, bool fd) {
    const uint8_t target = m.payload[4];
    if (target != 0 && target != kSysId) return;
    const uint8_t bus = m.payload[6];
    if (int(bus) != active_) return;
    const uint32_t raw = get_u32(m.payload);
    slcan::Frame f;
    f.ext = (raw & kIdExtended) != 0;
    f.rtr = !fd && (raw & kIdRemote) != 0;
    f.id  = raw & (f.ext ? 0x1FFFFFFFu : 0x7FFu);
    f.fd  = fd;
    f.brs = fd;
    uint8_t len = m.payload[7];
    if (fd) {
        const int dlc = slcan::len_to_dlc(len);
        if (dlc < 0) return;
        len = slcan::dlc_to_len(uint8_t(dlc));
    } else if (len > 8) {
        return;
    }
    f.len = len;
    if (!f.rtr) memcpy(f.data, m.payload + 8, len);
    buses_[bus]->send(f);
}

// CAN_FILTER_MODIFY wire order: ids u16[16], target_system, target_component,
// bus (from 1), operation, num_ids.
void Bridge::handle_filter(const Message &m) {
    const uint8_t op  = m.payload[35];
    uint8_t       num = m.payload[36];
    if (num > 16) num = 16;
    uint16_t ids[16];
    for (uint8_t i = 0; i < num; i++) ids[i] = uint16_t(m.payload[2 * i] | (m.payload[2 * i + 1] << 8));

    auto contains = [this](uint16_t id) {
        for (uint8_t k = 0; k < num_filter_; k++) if (filter_[k] == id) return true;
        return false;
    };
    switch (op) {
        case 0:  // CAN_FILTER_REPLACE
            num_filter_ = 0;
            // fall through
        case 1:  // CAN_FILTER_ADD
            for (uint8_t i = 0; i < num; i++) {
                if (!contains(ids[i]) && num_filter_ < kMaxFilter) filter_[num_filter_++] = ids[i];
            }
            break;
        case 2:  // CAN_FILTER_REMOVE
            for (uint8_t i = 0; i < num; i++) {
                for (uint8_t k = 0; k < num_filter_; k++) {
                    if (filter_[k] == ids[i]) { filter_[k] = filter_[--num_filter_]; break; }
                }
            }
            break;
        default:
            break;
    }
}

// Same ID extraction as ArduPilot: DroneCAN data type ID of the frame, 0 for
// anonymous frames.
bool Bridge::filter_pass(const slcan::Frame &f) const {
    if (num_filter_ == 0) return true;
    uint16_t id = 0;
    if ((f.id & 0xFF) != 0) {
        id = (f.id & 0x80) ? uint8_t(f.id >> 16) : uint16_t(f.id >> 8);
    }
    for (uint8_t k = 0; k < num_filter_; k++) if (filter_[k] == id) return true;
    return false;
}

void Bridge::on_can_rx(uint8_t bus, const slcan::Frame &f) {
    if (int(bus) != active_ || !filter_pass(f)) return;
    uint32_t raw = f.id;
    if (f.ext) raw |= kIdExtended;
    if (f.rtr) raw |= kIdRemote;
    uint8_t p[8 + slcan::kMaxData] = {};
    p[0] = uint8_t(raw);
    p[1] = uint8_t(raw >> 8);
    p[2] = uint8_t(raw >> 16);
    p[3] = uint8_t(raw >> 24);
    p[4] = gcs_sys_;
    p[5] = gcs_comp_;
    p[6] = bus;
    p[7] = f.len;
    if (f.fd) {
        memcpy(p + 8, f.data, f.len);
        send(MSG_CANFD_FRAME, p, 8 + slcan::kMaxData);
    } else {
        const uint8_t len = f.len > 8 ? 8 : f.len;
        if (!f.rtr) memcpy(p + 8, f.data, len);
        p[7] = len;
        send(MSG_CAN_FRAME, p, 16);
    }
}

void Bridge::poll(uint32_t now_ms) {
    if (active_ >= 0 && now_ms - last_forward_ms_ > kForwardTimeoutMs) stop();
}

void Bridge::stop() {
    if (active_ >= 0) buses_[active_]->close();
    active_ = -1;
    num_filter_ = 0;
}

}  // namespace mav
