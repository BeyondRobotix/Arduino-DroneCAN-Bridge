// MAVLink CAN forwarding, the protocol DroneCAN GUI Tool's "mavcan" driver and
// ArduPilot speak (MAV_CMD_CAN_FORWARD, CAN_FRAME, CANFD_FRAME,
// CAN_FILTER_MODIFY). It is how the GUI picks a CAN bus: the bridge offers
// both of the node's ports, and the GUI's bus number selects one.
//
// Only the few MAVLink 2 messages this needs are implemented. Like the SLCAN
// engine it knows nothing about USB or FDCAN, so it is tested on the host.
//
// Semantics follow ArduPilot (AP_MAVLinkCAN):
//   - MAV_CMD_CAN_FORWARD param1 = bus number from 1; 0 stops forwarding.
//     The host repeats it every second; forwarding stops after 5 s without.
//   - CAN_FRAME / CANFD_FRAME bus field counts from 0.
//   - Frame id: 29 or 11-bit ID, bit 31 = extended, bit 30 = remote.
//   - CAN_FILTER_MODIFY keeps a list of DroneCAN data type IDs to forward.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "slcan.h"

namespace mav {

static constexpr uint8_t  kStx2 = 0xFD;
static constexpr uint16_t MSG_HEARTBEAT         = 0;
static constexpr uint16_t MSG_COMMAND_LONG      = 76;
static constexpr uint16_t MSG_COMMAND_ACK       = 77;
static constexpr uint16_t MSG_CAN_FRAME         = 386;
static constexpr uint16_t MSG_CANFD_FRAME       = 387;
static constexpr uint16_t MSG_CAN_FILTER_MODIFY = 388;
static constexpr uint16_t CMD_CAN_FORWARD       = 32000;

// Longest packet: 10 header + 255 payload + 2 CRC + 13 signature.
static constexpr size_t kMaxPacket = 280;

uint16_t crc_extra(uint16_t msgid, bool &known);

struct Message {
    uint32_t msgid = 0;
    uint8_t  sysid = 0;
    uint8_t  compid = 0;
    uint8_t  len = 0;              // as received (may be truncated)
    uint8_t  payload[255] = {};    // zero-padded past len
};

// MAVLink 2 stream parser. Messages with an unknown ID (no CRC extra) are
// skipped, since their CRC cannot be checked.
class Parser {
public:
    // Returns true when a complete message with a good CRC is in msg().
    bool feed(uint8_t c);
    const Message &msg() const { return msg_; }
    // True while part of a packet has been read.
    bool busy() const { return state_ != IDLE; }

private:
    enum State { IDLE, HEADER, BODY } state_ = IDLE;
    uint8_t buf_[kMaxPacket] = {};
    size_t  have_ = 0;
    size_t  need_ = 0;
    Message msg_;
};

// Packs a MAVLink 2 packet, dropping trailing zero bytes of the payload as
// MAVLink 2 senders do. Returns its length.
size_t pack(uint8_t *out, uint8_t seq, uint8_t sysid, uint8_t compid,
            uint16_t msgid, const uint8_t *payload, uint8_t len);

class Bridge {
public:
    using Writer = void (*)(const uint8_t *s, size_t n, void *ctx);
    static constexpr uint8_t kNumBuses = 2;
    static constexpr uint8_t kSysId = 1;
    static constexpr uint8_t kCompId = 158;   // MAV_COMP_ID_PERIPHERAL

    Bridge(slcan::CanBackend *buses[kNumBuses], Writer writer, void *ctx,
           uint32_t bitrate, uint8_t data_factor)
        : write_(writer), ctx_(ctx), bitrate_(bitrate), data_factor_(data_factor) {
        for (uint8_t i = 0; i < kNumBuses; i++) buses_[i] = buses[i];
    }

    // Feeds host bytes. Returns true if at least one valid message was seen.
    bool feed(const uint8_t *s, size_t n, uint32_t now_ms);
    // Timeouts. Call often.
    void poll(uint32_t now_ms);
    void send_heartbeat();
    // A frame received on bus index (0-based).
    void on_can_rx(uint8_t bus, const slcan::Frame &f);
    // Stops forwarding and closes the bus.
    void stop();

    bool parsing() const { return parser_.busy(); }

    // Bus being forwarded, from 0, or -1.
    int active_bus() const { return active_; }

private:
    void handle(const Message &m, uint32_t now_ms);
    void handle_command_long(const Message &m, uint32_t now_ms);
    void handle_frame(const Message &m, bool fd);
    void handle_filter(const Message &m);
    bool filter_pass(const slcan::Frame &f) const;
    void send(uint16_t msgid, const uint8_t *payload, uint8_t len);

    slcan::CanBackend *buses_[kNumBuses];
    Writer   write_;
    void    *ctx_;
    uint32_t bitrate_;
    uint8_t  data_factor_;

    Parser   parser_;
    uint8_t  seq_ = 0;
    int      active_ = -1;
    uint32_t last_forward_ms_ = 0;
    uint8_t  gcs_sys_ = 0;
    uint8_t  gcs_comp_ = 0;

    static constexpr uint8_t kMaxFilter = 64;
    uint16_t filter_[kMaxFilter] = {};
    uint8_t  num_filter_ = 0;
};

}  // namespace mav
