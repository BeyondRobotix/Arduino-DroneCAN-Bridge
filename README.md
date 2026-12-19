# Arduino-DroneCAN-Bridge

USB to CAN bridge firmware for Beyond Robotix nodes. Flash it on a Micro Node
Plus and the node becomes a USB CAN adapter, like a Zubax Babel. It enumerates
as one USB serial port and speaks two protocols on it, chosen by what the host
sends first on each connection:

| Protocol | CAN ports | Used by |
|----------|-----------|---------|
| MAVLink CAN forwarding (as ArduPilot) | CAN 1 and CAN 2, chosen by the host | DroneCAN GUI Tool (picks it by itself), pydronecan `mavcan:` |
| SLCAN (Lawicel) | one, CAN 1 by default | pydronecan `slcan:`, python-can (`interface="slcan"`), Linux `slcand -o -s8 /dev/ttyACM0 can0` |

**DroneCAN GUI Tool:** select the port and set the **bus number** to 1 or 2
for the node's CAN 1 or CAN 2 connector. The bus number can be changed while
connected. The GUI detects MAVLink from the bridge's heartbeat, so no prefix
is needed. CAN runs at 1 Mbit/s (4 Mbit/s CAN FD data phase) in this mode;
the GUI has no bit rate setting for MAVLink.

To use SLCAN in the GUI or pydronecan instead, prefix the port with `slcan:`,
e.g. `dronecan.make_node("slcan:/dev/ttyACM0", node_id=125, bitrate=1000000)`.
SLCAN has no bus number, so it uses one port, set at build time.

The bridge is not a DroneCAN node. It never sends a frame the host did not
send, and passes every frame: 11 and 29-bit IDs, remote frames, classic CAN and
CAN FD.

## Hardware

| Board | CAN port | Env |
|-------|----------|-----|
| Micro Node Plus (STM32H723) | SLCAN on CAN 1 | `Micro-Node-Plus-App` |
| Micro Node Plus (STM32H723) | SLCAN on CAN 2 | `Micro-Node-Plus-CAN2-App` |

Both envs offer CAN 1 and CAN 2 over MAVLink.

USB is the node's USB connector. The node needs CAN termination and power as
usual; the bridge does not switch termination.

The LED is on while a CAN port is in use and flickers with traffic. The debug
UART prints the version and connection events at 115200.

Only the selected CAN port is on the bus. The other controller is held in
init mode, off the bus, so it does not acknowledge frames.

## Build and flash

The app boots through BR_bootloader (app at 0x08020000), like Arduino-DroneCAN.

```sh
pio run                                  # build Micro-Node-Plus-App
pio run -t upload                        # bootloader + app over ST-Link
pio test -e native                       # host tests (SLCAN and MAVLink)
```

On Linux the port shows up as
`/dev/serial/by-id/usb-Beyond_Robotix_BR_CAN_Bridge_<serial>-if00`.

## How the protocol is chosen

Each time the host opens the port (DTR rises) the bridge starts in auto mode
and sends a MAVLink HEARTBEAT once a second. The first byte from the host
decides: a valid MAVLink 2 packet means MAVLink, any other byte means SLCAN,
and the heartbeats stop. Closing the port (DTR falls) closes the CAN port and
returns to auto. A host that never sets DTR falls back to auto after a few
seconds of silence.

SLCAN hosts send their commands as soon as they open the port, so they never
see more than a stray heartbeat; pydronecan flushes it during its init.

## MAVLink CAN forwarding

Messages and behaviour follow ArduPilot (`AP_MAVLinkCAN`):

- `COMMAND_LONG` `MAV_CMD_CAN_FORWARD` (32000): param1 = bus from 1; 0 stops.
  The host repeats it every second; forwarding stops after 5 s without it.
  Answered with `COMMAND_ACK`.
- `CAN_FRAME` (386) / `CANFD_FRAME` (387) both ways. The `bus` field counts
  from 0; the ID has bit 31 set for 29-bit IDs and bit 30 for remote frames.
- `CAN_FILTER_MODIFY` (388): forward only the listed DroneCAN data type IDs.
- The bridge is MAVLink system 1, component 158.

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
`--reference` compares against another SLCAN adapter on the same bus. By
default it opens the port the way DroneCAN GUI Tool does (MAVLink, `--bus`);
`--protocol slcan` tests SLCAN.

```sh
uv run tools/bridge_check.py /dev/serial/by-id/usb-Beyond_Robotix_BR_CAN_Bridge_*-if00 \
    --reference /dev/serial/by-id/usb-Zubax_Robotics_Zubax_Babel_*-if00 --bus 1
```

## Layout

- `src/slcan.{h,cpp}`: SLCAN parser, formatter and command handling. No
  hardware code; built for the host by the native tests.
- `src/mavcan.{h,cpp}`: MAVLink 2 parser/packer and CAN forwarding. No
  hardware code either; its tests check packets against pymavlink output.
- `src/fdcan_backend.{h,cpp}`: FDCAN through the ACANFD driver bundled in
  libArduinoDroneCAN.
- `src/main.cpp`: USB CDC, protocol detection and the main loop.
