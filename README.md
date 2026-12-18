# Arduino-DroneCAN-Bridge

USB to CAN bridge firmware for Beyond Robotix nodes. Flash it on a Micro Node
Plus and the node becomes a USB CAN adapter, like a Zubax Babel: it enumerates
as a USB serial port and speaks SLCAN, so these tools work with it unchanged:

- DroneCAN GUI Tool (pick the port, bit rate 1000000)
- pydronecan: `dronecan.make_node("/dev/ttyACM0", node_id=125, bitrate=1000000)`
- MAVProxy / ArduPilot tools that use SLCAN
- python-can (`interface="slcan"`)
- Linux SocketCAN via `slcand -o -s8 /dev/ttyACM0 can0`

The bridge is not a DroneCAN node. It never sends a frame the host did not
send, and passes every frame: 11 and 29-bit IDs, remote frames, classic CAN and
CAN FD.

## Hardware

| Board | CAN port | Env |
|-------|----------|-----|
| Micro Node Plus (STM32H723) | CAN 1 | `Micro-Node-Plus-App` |
| Micro Node Plus (STM32H723) | CAN 2 | `Micro-Node-Plus-CAN2-App` |

USB is the node's USB connector. The node needs CAN termination and power as
usual; the bridge does not switch termination.

The LED is on while the channel is open and flickers with traffic. The debug
UART prints the version and channel open/close events at 115200.

## Build and flash

The app boots through BR_bootloader (app at 0x08020000), like Arduino-DroneCAN.

```sh
pio run                                  # build Micro-Node-Plus-App
pio run -t upload                        # bootloader + app over ST-Link
pio test -e native                       # host tests for the SLCAN engine
```

On Linux the port shows up as
`/dev/serial/by-id/usb-Beyond_Robotix_BR_SLCAN_Bridge_<serial>-if00`.

## SLCAN commands

Lawicel SLCAN, with the CAN FD letters used by ArduPilot and pydronecan.
Every command ends with CR. Replies: CR = OK, BEL (0x07) = error.

| Command | Meaning |
|---------|---------|
| `S0`-`S8` | Bit rate 10k, 20k, 50k, 100k, 125k, 250k, 500k, 800k, 1M (channel closed) |
| `Y1` `Y2` `Y4` `Y5` `Y8` | CAN FD data-phase rate in Mbit/s; must be a whole multiple (1-10x) of the bit rate. Default: 4x |
| `O` | Open the channel |
| `L` | Open listen-only (no ACKs, no transmit) |
| `C` | Close the channel (the controller leaves the bus) |
| `tIIILDD..` / `TIIIIIIIILDD..` | Send a classic frame, 11 / 29-bit ID. Reply `z` / `Z` |
| `rIIIL` / `RIIIIIIIIL` | Send a remote frame |
| `dIIILDD..` / `DIIIIIIIILDD..` | Send a CAN FD frame with bit rate switch (`b` / `B` too) |
| `F` | Status flags, `Fxx` (Lawicel bits: 1 TX queue full, 2 error warning, 3 overrun, 5 error passive, 7 bus error) |
| `Z0` / `Z1` | Timestamps off / on (on by default: 4 hex digits, ms, wraps at 60000) |
| `V` / `v` / `N` | Hardware+software version / software version / serial number |
| `M` `m` `X` `U` `W` `Q` | Accepted and ignored |

Received frames are sent to the host as `t` `T` `r` `R`, and `d` / `D` for CAN
FD frames, with the timestamp appended when timestamps are on. If the host does
not read fast enough, frames are dropped and `F` reports overrun.

The channel also closes if the host drops DTR (closes the port) without
sending `C`. After bus-off the controller is restarted once a second.

## Bench check

`tools/bridge_check.py` checks the bridge through pydronecan: it lists the
DroneCAN nodes heard, asks each for GetNodeInfo through the bridge, and with
`--reference` compares against another SLCAN adapter on the same bus.

```sh
uv run tools/bridge_check.py /dev/serial/by-id/usb-Beyond_Robotix_BR_SLCAN_Bridge_*-if00 \
    --reference /dev/serial/by-id/usb-Zubax_Robotics_Zubax_Babel_*-if00
```

## Layout

- `src/slcan.{h,cpp}`: SLCAN parser, formatter and command handling. No
  hardware code; built for the host by the native tests.
- `src/fdcan_backend.{h,cpp}`: FDCAN through the ACANFD driver bundled in
  libArduinoDroneCAN.
- `src/main.cpp`: USB CDC and the main loop.
