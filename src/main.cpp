// USB to CAN bridge for Beyond Robotix nodes.
//
// The node enumerates as a USB CDC serial port and speaks SLCAN, so DroneCAN
// GUI Tool, pydronecan, MAVProxy, python-can and Linux slcand can use it as a
// CAN adapter. It is not a DroneCAN node itself: it never transmits a frame
// the host did not send.
//
// Serial (the debug UART) prints the version and channel events.

#include <Arduino.h>
#include <IWatchdog.h>
#include <app.h>

#include "fdcan_backend.h"
#include "slcan.h"

#ifndef BRIDGE_CAN_PORT
#define BRIDGE_CAN_PORT 1
#endif

static const char kVersion[] = "1.0.0";

static FdcanBackend can(BRIDGE_CAN_PORT);
static char         serial4[5];

// Frames that would not fit in the USB transmit buffer are dropped rather than
// stalling the loop when the host stops reading; F reports it as overrun.
static bool usb_dropped = false;

static void usb_write(const char *s, size_t n, void *) {
    if (SerialUSB.availableForWrite() < int(n)) {
        usb_dropped = true;
        return;
    }
    SerialUSB.write(reinterpret_cast<const uint8_t *>(s), n);
}

static slcan::Engine engine(can, usb_write, nullptr, serial4);

// Four hex digits of the chip's unique ID, for the N command.
static void make_serial() {
    static const char hex[] = "0123456789ABCDEF";
    const uint32_t uid = HAL_GetUIDw0() ^ HAL_GetUIDw1() ^ HAL_GetUIDw2();
    const uint16_t s = uint16_t(uid ^ (uid >> 16));
    for (int i = 0; i < 4; i++) serial4[i] = hex[(s >> (12 - 4 * i)) & 0xF];
    serial4[4] = 0;
}

// LED: on while the channel is open, blinks off briefly on traffic.
static uint32_t led_traffic_ms = 0;
static void led_update() {
    const bool traffic = millis() - led_traffic_ms < 20;
    digitalWrite(LED_BUILTIN, (engine.is_open() && !traffic) ? HIGH : LOW);
}

void setup() {
    app_setup();  // must run first when started by the bootloader
    IWatchdog.begin(2000000);

    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, LOW);

    make_serial();
    Serial.begin(115200);
    SerialUSB.begin();

    Serial.print("Beyond Robotix SLCAN bridge ");
    Serial.print(kVersion);
    Serial.print(", CAN port ");
    Serial.println(BRIDGE_CAN_PORT);
}

void loop() {
    IWatchdog.reload();

    // Host -> CAN.
    char buf[64];
    int n;
    while ((n = SerialUSB.available()) > 0) {
        if (n > int(sizeof(buf))) n = sizeof(buf);
        n = SerialUSB.readBytes(buf, n);
        const bool was_open = engine.is_open();
        engine.feed(buf, size_t(n));
        if (engine.is_open() != was_open) {
            Serial.print(engine.is_open() ? "Channel open, " : "Channel closed");
            if (engine.is_open()) {
                Serial.print(engine.bitrate());
                Serial.print(" bit/s, data x");
                Serial.println(engine.data_factor());
            } else {
                Serial.println();
            }
        }
        led_traffic_ms = millis();
    }

    // The host closed the port without sending C: stop using the bus.
    static bool dtr_was = false;
    const bool dtr = SerialUSB.dtr();
    if (dtr_was && !dtr && engine.is_open()) {
        engine.force_close();
        Serial.println("Channel closed (port closed by host)");
    }
    dtr_was = dtr;

    // CAN -> host.
    can.poll();
    slcan::Frame f;
    char line[slcan::kMaxLine];
    for (int i = 0; i < 32 && can.receive(f); i++) {
        if (!engine.is_open()) continue;
        const int32_t ts = engine.timestamps() ? int32_t(millis() % 60000u) : -1;
        const size_t len = slcan::format_frame(f, ts, line, sizeof(line));
        if (len) usb_write(line, len, nullptr);
        led_traffic_ms = millis();
    }
    if (usb_dropped) {
        engine.raise_status(slcan::ST_DATA_OVERRUN);
        usb_dropped = false;
    }

    led_update();
}
