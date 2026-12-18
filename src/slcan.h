// SLCAN (Lawicel) protocol engine, independent of the hardware.
//
// The host talks to the bridge in ASCII lines ended by CR. This class turns
// those lines into calls on a CanBackend and formats received frames back into
// SLCAN lines. It knows nothing about USB or FDCAN, so it builds and is tested
// on the host as well as on the board.
//
// Dialect: Lawicel, with the CAN FD frame letters used by ArduPilot's SLCAN
// and pydronecan (the driver behind DroneCAN GUI Tool):
//   tIIILDD..  / TIIIIIIIILDD..   classic data frame, 11 / 29-bit ID
//   rIIIL      / RIIIIIIIIL       classic remote frame
//   dIIILDD..  / DIIIIIIIILDD..   CAN FD frame, sent with bit rate switch
//   bIIILDD..  / BIIIIIIIILDD..   CAN FD frame, same as d / D
// L is the DLC as one hex digit (0-F; 9-F mean 12-64 bytes for FD frames).
// Received FD frames are reported as d / D whether or not they used BRS.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace slcan {

static constexpr uint8_t kMaxData = 64;

struct Frame {
    uint32_t id  = 0;
    uint8_t  len = 0;   // payload bytes
    bool     ext = false;
    bool     rtr = false;
    bool     fd  = false;
    bool     brs = false;
    uint8_t  data[kMaxData] = {};
};

// Lawicel status flag bits, as returned by the F command.
enum StatusBit : uint8_t {
    ST_RX_FIFO_FULL  = 1 << 0,
    ST_TX_FIFO_FULL  = 1 << 1,
    ST_ERROR_WARNING = 1 << 2,
    ST_DATA_OVERRUN  = 1 << 3,
    ST_ERROR_PASSIVE = 1 << 5,
    ST_ARB_LOST      = 1 << 6,
    ST_BUS_ERROR     = 1 << 7,
};

uint8_t dlc_to_len(uint8_t dlc);
// Smallest DLC whose length holds len bytes; -1 if len > 64.
int len_to_dlc(uint8_t len);

// Parses a frame command (t T r R d D b B), without its CR.
bool parse_frame(const char *line, size_t n, Frame &out);

// Formats a received frame as an SLCAN line ending in CR. ts_ms is appended as
// four hex digits (0-59999, Lawicel timestamp) when non-negative. Returns the
// number of characters written, or 0 if cap is too small.
size_t format_frame(const Frame &f, int32_t ts_ms, char *out, size_t cap);

// The longest line format_frame produces: D + 8 ID + DLC + 128 data + 4 ts + CR.
static constexpr size_t kMaxLine = 1 + 8 + 1 + 2 * kMaxData + 4 + 1;

class CanBackend {
public:
    virtual ~CanBackend() = default;
    // Starts the controller. data_factor is the data-phase bit rate over the
    // arbitration bit rate. Returns false if the bit timing cannot be made.
    virtual bool open(uint32_t bitrate, uint8_t data_factor, bool listen_only) = 0;
    virtual void close() = 0;
    // Queues a frame; false if the transmit queue is full.
    virtual bool send(const Frame &f) = 0;
    // Lawicel status bits (StatusBit), cleared by reading.
    virtual uint8_t take_status() = 0;
};

class Engine {
public:
    using Writer = void (*)(const char *s, size_t n, void *ctx);

    Engine(CanBackend &backend, Writer writer, void *ctx, const char *serial4)
        : backend_(backend), write_(writer), ctx_(ctx), serial_(serial4) {}

    // Feeds bytes from the host. Replies go out through the writer.
    void feed(const char *s, size_t n);
    void feed(char c) { feed(&c, 1); }

    bool is_open() const { return open_; }
    bool timestamps() const { return timestamps_; }
    uint32_t bitrate() const { return bitrate_; }
    uint8_t data_factor() const;

    // Closes the channel without a command (host went away).
    void force_close();

    // Status bits the bridge itself raised (USB overrun), merged into F.
    void raise_status(uint8_t bits) { local_status_ |= bits; }

private:
    void handle_line(const char *line, size_t n);
    void ack() { write_("\r", 1, ctx_); }
    void nack() { write_("\a", 1, ctx_); }
    void reply(const char *s, size_t n) { write_(s, n, ctx_); }

    CanBackend &backend_;
    Writer      write_;
    void       *ctx_;
    const char *serial_;

    char   line_[kMaxLine + 8] = {};
    size_t line_len_ = 0;
    bool   line_overflow_ = false;

    bool     open_ = false;
    bool     listen_only_ = false;
    bool     timestamps_ = true;
    uint32_t bitrate_ = 1000000;
    uint32_t data_bitrate_ = 0;   // 0: default factor (x4)
    uint8_t  local_status_ = 0;
};

}  // namespace slcan
