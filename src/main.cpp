// USB to CAN bridge for Beyond Robotix nodes.
//
// The node enumerates as a USB CDC serial port and speaks two protocols on it,
// chosen by what the host sends first on each connection:
//
//   SLCAN   - the Zubax Babel / Lawicel protocol: DroneCAN GUI Tool (slcan:),
//             pydronecan, python-can, Linux slcand. One CAN port,
//             BRIDGE_CAN_PORT.
//   MAVLink - CAN forwarding as ArduPilot does it (MAV_CMD_CAN_FORWARD,
//             CAN_FRAME). DroneCAN GUI Tool picks this by itself when it opens
//             the port, and its "bus number" selects CAN port 1 or 2.
//
// Until the host sends something the bridge sends a MAVLink HEARTBEAT once a
// second, which is what makes DroneCAN GUI Tool choose MAVLink. The first
// SLCAN command stops it for the rest of the connection.
//
// The bridge is not a DroneCAN node: it never sends a frame the host did not.
// Serial (the debug UART) prints the version and connection events.

#include <Arduino.h>
#include <IWatchdog.h>
#include <app.h>

#include "fdcan_backend.h"
#include "mavcan.h"
#include "slcan.h"

#ifndef BRIDGE_CAN_PORT
#define BRIDGE_CAN_PORT 1           // SLCAN's port
#endif
#ifndef BRIDGE_MAVCAN_BITRATE
#define BRIDGE_MAVCAN_BITRATE 1000000
#endif
#ifndef BRIDGE_MAVCAN_DATA_FACTOR
#define BRIDGE_MAVCAN_DATA_FACTOR 4  // CAN FD data phase: 4 Mbit/s at 1 Mbit/s
#endif

static const char kVersion[] = "1.1.0";

static FdcanBackend can1(1);
static FdcanBackend can2(2);
static FdcanBackend *const ports[2] = {&can1, &can2};
static FdcanBackend &slcan_port = (BRIDGE_CAN_PORT == 2) ? can2 : can1;
static char serial4[5];

// Output that would not fit in the USB transmit buffer is dropped rather than
// stalling the loop when the host stops reading; SLCAN's F reports it.
static bool usb_dropped = false;

static void usb_write_bytes(const uint8_t *s, size_t n, void *) {
    if (SerialUSB.availableForWrite() < int(n)) {
        usb_dropped = true;
        return;
    }
    SerialUSB.write(s, n);
}

static void usb_write_chars(const char *s, size_t n, void *ctx) {
    usb_write_bytes(reinterpret_cast<const uint8_t *>(s), n, ctx);
}

static slcan::Engine engine(slcan_port, usb_write_chars, nullptr, serial4);
static slcan::CanBackend *mav_buses[2] = {&can1, &can2};
static mav::Bridge mavlink(mav_buses, usb_write_bytes, nullptr,
                           BRIDGE_MAVCAN_BITRATE, BRIDGE_MAVCAN_DATA_FACTOR);

enum class Mode { AUTO, SLCAN, MAVLINK };
static Mode     mode = Mode::AUTO;
static uint32_t last_host_ms = 0;      // last byte (SLCAN) or valid message (MAVLink)
static uint32_t next_heartbeat_ms = 0;

static const char *mode_name(Mode m) {
    switch (m) {
        case Mode::SLCAN:   return "SLCAN";
        case Mode::MAVLINK: return "MAVLink";
        default:            return "auto";
    }
}

static void set_mode(Mode m) {
    if (m == mode) return;
    if (mode == Mode::SLCAN) engine.force_close();
    if (mode == Mode::MAVLINK) mavlink.stop();
    mode = m;
    next_heartbeat_ms = millis() + 250;
    Serial.print("Mode: ");
    Serial.println(mode_name(m));
}

// Four hex digits of the chip's unique ID, for the SLCAN N command.
static void make_serial() {
    static const char hex[] = "0123456789ABCDEF";
    const uint32_t uid = HAL_GetUIDw0() ^ HAL_GetUIDw1() ^ HAL_GetUIDw2();
    const uint16_t s = uint16_t(uid ^ (uid >> 16));
    for (int i = 0; i < 4; i++) serial4[i] = hex[(s >> (12 - 4 * i)) & 0xF];
    serial4[4] = 0;
}

// LED: on while a bus is in use, blinks off briefly on traffic.
static uint32_t led_traffic_ms = 0;
static void led_update() {
    const bool in_use = engine.is_open() || mavlink.active_bus() >= 0;
    const bool traffic = millis() - led_traffic_ms < 20;
    digitalWrite(LED_BUILTIN, (in_use && !traffic) ? HIGH : LOW);
}

static void report_slcan_change(bool was_open) {
    if (engine.is_open() == was_open) return;
    if (engine.is_open()) {
        Serial.print("SLCAN open on CAN");
        Serial.print(BRIDGE_CAN_PORT);
        Serial.print(", ");
        Serial.print(engine.bitrate());
        Serial.print(" bit/s, data x");
        Serial.println(engine.data_factor());
    } else {
        Serial.println("SLCAN closed");
    }
}

static void report_mavlink_change(int was_bus) {
    const int bus = mavlink.active_bus();
    if (bus == was_bus) return;
    if (bus >= 0) {
        Serial.print("MAVLink forwarding CAN");
        Serial.println(bus + 1);
    } else {
        Serial.println("MAVLink forwarding stopped");
    }
}

// Routes host bytes by mode. In AUTO, a byte that starts or continues a
// MAVLink 2 packet goes to the MAVLink parser; any other byte means SLCAN.
static void handle_host_bytes(const uint8_t *buf, size_t n, uint32_t now) {
    const bool was_open = engine.is_open();
    const int  was_bus  = mavlink.active_bus();
    size_t i = 0;
    while (i < n && mode == Mode::AUTO) {
        if (buf[i] == mav::kStx2 || mavlink.parsing()) {
            if (mavlink.feed(&buf[i], 1, now)) {
                set_mode(Mode::MAVLINK);
                last_host_ms = now;
            }
            i++;
        } else {
            set_mode(Mode::SLCAN);
        }
    }
    if (i < n) {
        if (mode == Mode::SLCAN) {
            engine.feed(reinterpret_cast<const char *>(buf + i), n - i);
            last_host_ms = now;
        } else if (mode == Mode::MAVLINK) {
            if (mavlink.feed(buf + i, n - i, now)) last_host_ms = now;
        }
    }
    report_slcan_change(was_open);
    report_mavlink_change(was_bus);
}

void setup() {
    app_setup();  // must run first when started by the bootloader
    IWatchdog.begin(2000000);

    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, LOW);

    make_serial();
    Serial.begin(115200);
    SerialUSB.begin();

    Serial.print("Beyond Robotix CAN bridge ");
    Serial.print(kVersion);
    Serial.print(", SLCAN on CAN");
    Serial.print(BRIDGE_CAN_PORT);
    Serial.println(", MAVLink on CAN1/CAN2");
}

void loop() {
    IWatchdog.reload();
    const uint32_t now = millis();

    // Host opened or closed the port: start each connection in AUTO.
    static bool dtr_was = false;
    const bool dtr = SerialUSB.dtr();
    if (dtr != dtr_was) {
        const bool was_open = engine.is_open();
        const int  was_bus  = mavlink.active_bus();
        set_mode(Mode::AUTO);
        engine.force_close();
        mavlink.stop();
        report_slcan_change(was_open);
        report_mavlink_change(was_bus);
        dtr_was = dtr;
    }

    // Host -> bridge.
    uint8_t buf[64];
    int n;
    while ((n = SerialUSB.available()) > 0) {
        if (n > int(sizeof(buf))) n = sizeof(buf);
        n = SerialUSB.readBytes(reinterpret_cast<char *>(buf), n);
        handle_host_bytes(buf, size_t(n), now);
        led_traffic_ms = now;
    }

    // A host that does not use DTR: fall back to AUTO once it goes quiet.
    if (mode == Mode::SLCAN && !engine.is_open() && now - last_host_ms > 3000) {
        set_mode(Mode::AUTO);
    }
    if (mode == Mode::MAVLINK && now - last_host_ms > 6000) {
        const int was_bus = mavlink.active_bus();
        set_mode(Mode::AUTO);
        report_mavlink_change(was_bus);
    }

    // MAVLink: forwarding timeout, and the heartbeat that lets DroneCAN GUI
    // Tool detect it.
    {
        const int was_bus = mavlink.active_bus();
        mavlink.poll(now);
        report_mavlink_change(was_bus);
    }
    if (dtr && mode != Mode::SLCAN && int32_t(now - next_heartbeat_ms) >= 0) {
        mavlink.send_heartbeat();
        next_heartbeat_ms = now + 1000;
    }

    // CAN -> host.
    slcan::Frame f;
    char line[slcan::kMaxLine];
    for (uint8_t p = 0; p < 2; p++) {
        FdcanBackend &port = *ports[p];
        port.poll();
        for (int i = 0; i < 32 && port.receive(f); i++) {
            if (mode == Mode::SLCAN && &port == &slcan_port && engine.is_open()) {
                const int32_t ts = engine.timestamps() ? int32_t(now % 60000u) : -1;
                const size_t len = slcan::format_frame(f, ts, line, sizeof(line));
                if (len) usb_write_chars(line, len, nullptr);
            } else if (mode == Mode::MAVLINK) {
                mavlink.on_can_rx(p, f);
            }
            led_traffic_ms = now;
        }
    }
    if (usb_dropped) {
        engine.raise_status(slcan::ST_DATA_OVERRUN);
        usb_dropped = false;
    }

    led_update();
}
