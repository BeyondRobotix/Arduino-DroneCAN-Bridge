#include <Arduino.h>

#include <ACANFD_STM32_from_cpp.h>

#include "fdcan_backend.h"

// The driver objects are defined by libArduinoDroneCAN's FDCAN wrapper
// (canH723.cpp / canH743.cpp), which also splits the message RAM between them.
extern ACANFD_STM32 fdcan1;
extern ACANFD_STM32 fdcan2;

// CAN port pins, as libArduinoDroneCAN's wrapper maps them.
//   MicroNodePlus (H723): FDCAN1 RX PD0 / TX PD1, FDCAN2 RX PB5 / TX PB6.
//   CoreNode (H743):      FDCAN1 RX PH14 / TX PD1, FDCAN2 RX PB5 / TX PB6.
#if defined(ARDUINO_NUCLEO_H743ZI2)
static constexpr uint32_t kPort1Rx = PH_14;
#else
static constexpr uint32_t kPort1Rx = PD_0;
#endif

FdcanBackend::FdcanBackend(uint8_t port)
    : drv_(port == 2 ? &fdcan2 : &fdcan1),
      regs_(port == 2 ? FDCAN2 : FDCAN1),
      rx_pin_(port == 2 ? PB_5 : kPort1Rx),
      tx_pin_(port == 2 ? PB_6 : PD_1) {}

bool FdcanBackend::open(uint32_t bitrate, uint8_t data_factor, bool listen_only) {
    if (open_) close();
    ACANFD_STM32_Settings settings(bitrate, DataBitRateFactor(data_factor));
    if (!settings.mBitSettingOk) {
        // The kernel clock cannot make this rate within tolerance; running
        // anyway would cause bit errors on a real bus.
        begin_status_ = 1UL << 31;
        return false;
    }
    settings.mModuleMode = listen_only ? ACANFD_STM32_Settings::BUS_MONITORING
                                       : ACANFD_STM32_Settings::NORMAL_FD;
    settings.mRxPin = uint8_t(rx_pin_);
    settings.mTxPin = uint8_t(tx_pin_);
    // Deep software queues: the host side (USB) is bursty, and a GCS can
    // send a whole multi-frame transfer at once.
    settings.mDriverReceiveFIFO0Size = 256;
    settings.mDriverTransmitFIFOSize = 64;
    settings.mHardwareRxFIFO0Size    = 24;
    settings.mHardwareRxFIFO1Size    = 0;
    // Every frame goes to FIFO 0, whatever its ID.
    settings.mNonMatchingStandardFrameReception = ACANFD_STM32_FilterAction::FIFO0;
    settings.mNonMatchingExtendedFrameReception = ACANFD_STM32_FilterAction::FIFO0;

    begin_status_ = drv_->beginFD(settings);
    open_ = (begin_status_ == 0);
    sticky_status_ = 0;
    prev_flags_ = 0;
    return open_;
}

void FdcanBackend::close() {
    if (!open_) return;
    drv_->end();
    // end() only stops the driver; put the controller in INIT as well so a
    // closed bridge neither acknowledges nor transmits on the bus.
    regs_->CCCR |= FDCAN_CCCR_INIT;
    const uint32_t t0 = millis();
    while ((regs_->CCCR & FDCAN_CCCR_INIT) == 0 && millis() - t0 < 10) {}
    open_ = false;
}

bool FdcanBackend::send(const slcan::Frame &f) {
    if (!open_) return false;
    CANFDMessage m;
    m.id  = f.id;
    m.ext = f.ext;
    m.len = f.len;
    if (f.fd) {
        m.type = f.brs ? CANFDMessage::CANFD_WITH_BIT_RATE_SWITCH
                       : CANFDMessage::CANFD_NO_BIT_RATE_SWITCH;
    } else {
        m.type = f.rtr ? CANFDMessage::CAN_REMOTE : CANFDMessage::CAN_DATA;
    }
    if (!f.rtr) memcpy(m.data, f.data, f.len);
    return drv_->tryToSendReturnStatusFD(m) == 0;
}

bool FdcanBackend::receive(slcan::Frame &f) {
    if (!open_) return false;
    CANFDMessage m;
    if (!drv_->receiveFD0(m)) return false;
    f = slcan::Frame();
    f.id  = m.id;
    f.ext = m.ext;
    f.len = m.len;
    f.rtr = (m.type == CANFDMessage::CAN_REMOTE);
    f.fd  = (m.type == CANFDMessage::CANFD_NO_BIT_RATE_SWITCH ||
             m.type == CANFDMessage::CANFD_WITH_BIT_RATE_SWITCH);
    f.brs = (m.type == CANFDMessage::CANFD_WITH_BIT_RATE_SWITCH);
    if (f.len > slcan::kMaxData) f.len = slcan::kMaxData;
    if (!f.rtr) memcpy(f.data, m.data, f.len);
    return true;
}

void FdcanBackend::poll() {
    if (!open_) return;
    const uint32_t flags = drv_->statusFlags();
    // Bits 0-3: hardware or driver receive FIFO overflow. The driver keeps
    // these set once raised, so report each one when it first appears.
    if ((flags & ~prev_flags_) & 0x0F) sticky_status_ |= slcan::ST_DATA_OVERRUN;
    if (flags & 0x05) regs_->IR = FDCAN_IR_RF0L | FDCAN_IR_RF1L;  // write 1 to clear
    prev_flags_ = flags & 0x0A;
    if (flags & (1U << 4)) {
        sticky_status_ |= slcan::ST_BUS_ERROR;
        // M_CAN stays off the bus after bus-off until software restarts it.
        // Retry at 1 Hz so a transient fault does not need a reconnect.
        if (millis() - last_recover_ms_ >= 1000U) {
            drv_->recoverFromBusOff();
            last_recover_ms_ = millis();
        }
    }
    const ACANFD_STM32::BusStatus bs = drv_->getStatus();
    if (bs.mProtocolStatus & (1U << 5)) sticky_status_ |= slcan::ST_ERROR_PASSIVE;
    if (bs.mProtocolStatus & (1U << 6)) sticky_status_ |= slcan::ST_ERROR_WARNING;
}

uint8_t FdcanBackend::take_status() {
    poll();
    const uint8_t st = sticky_status_;
    sticky_status_ = 0;
    return st;
}
