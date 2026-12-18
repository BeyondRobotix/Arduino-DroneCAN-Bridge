// CanBackend on an STM32 FDCAN peripheral, through the ACANFD driver that
// libArduinoDroneCAN bundles. The driver is used directly rather than through
// the DroneCAN wrapper so the bridge passes every frame: 11 and 29-bit IDs,
// remote frames, classic and FD, and can run listen-only.
#pragma once

#include <Arduino.h>

#include "slcan.h"

class ACANFD_STM32;

class FdcanBackend : public slcan::CanBackend {
public:
    // port: 1 = FDCAN1 (CAN port 1), 2 = FDCAN2 (CAN port 2).
    explicit FdcanBackend(uint8_t port);

    bool    open(uint32_t bitrate, uint8_t data_factor, bool listen_only) override;
    void    close() override;
    bool    send(const slcan::Frame &f) override;
    uint8_t take_status() override;

    // Next received frame, if any.
    bool receive(slcan::Frame &f);
    // Call every loop: restarts the controller after bus-off (at most 1 Hz).
    void poll();

    bool is_open() const { return open_; }
    uint32_t last_begin_status() const { return begin_status_; }

private:
    ACANFD_STM32 *drv_;
    FDCAN_GlobalTypeDef *regs_;
    uint32_t      rx_pin_;
    uint32_t      tx_pin_;
    bool          open_ = false;
    uint32_t      begin_status_ = 0;
    uint32_t      last_recover_ms_ = 0;
    uint8_t       sticky_status_ = 0;
    uint32_t      prev_flags_ = 0;
};
