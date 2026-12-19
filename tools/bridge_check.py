# /// script
# requires-python = ">=3.10"
# dependencies = ["dronecan", "pyserial", "pymavlink"]
# ///
"""Bench check for the CAN bridge, through pydronecan (DroneCAN GUI Tool's driver).

--protocol auto opens the bare port as DroneCAN GUI Tool does: pydronecan
hears the bridge's MAVLink heartbeat and uses MAVLink CAN forwarding on
--bus. --protocol slcan forces SLCAN (the bridge's SLCAN port).

1. Listens on the bridge and lists the DroneCAN nodes it hears.
2. Runs a DroneCAN node on the bridge and asks each node for GetNodeInfo, so
   frames go both ways through the bridge.
3. With --reference (another SLCAN adapter on the same bus, e.g. a Zubax
   Babel), compares what both adapters hear and checks the reference hears
   the frames the bridge sent.

    uv run tools/bridge_check.py /dev/serial/by-id/usb-Beyond_Robotix_BR_CAN_Bridge_*-if00 \
        --reference /dev/serial/by-id/usb-Zubax_Robotics_Zubax_Babel_*-if00
"""

import argparse
import collections
import sys
import threading
import time

import dronecan
from dronecan.driver import make_driver

NODE_STATUS_DTID = 341


def node_status_source(frame):
    """Source node ID of a single-frame NodeStatus message, or None."""
    if not frame.extended:
        return None
    if (frame.id >> 7) & 1:  # service frame
        return None
    dtid = (frame.id >> 8) & 0xFFFF
    src = frame.id & 0x7F
    if dtid != NODE_STATUS_DTID or src == 0:
        return None
    return src


def listen(driver, seconds):
    counts = collections.Counter()
    sources = collections.Counter()
    fd = 0
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        f = driver.receive(0.05)
        if f is None:
            continue
        counts[f.id & 0x7F if f.extended else -1] += 1
        if getattr(f, "canfd", False):
            fd += 1
        s = node_status_source(f)
        if s:
            sources[s] += 1
    return counts, sources, fd


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bridge")
    ap.add_argument("--reference", help="another SLCAN adapter on the same bus")
    ap.add_argument("--bitrate", type=int, default=1000000)
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--node-id", type=int, default=125, help="our node ID on the bridge")
    ap.add_argument("--protocol", choices=["auto", "slcan"], default="auto")
    ap.add_argument("--bus", type=int, default=1, help="CAN port for MAVLink (1 or 2)")
    args = ap.parse_args()

    if args.protocol == "slcan":
        dev = "slcan:" + args.bridge
        kw = dict(bitrate=args.bitrate)
    else:
        dev = args.bridge
        kw = dict(bitrate=args.bitrate, bus_number=args.bus)

    ok = True
    print(f"Opening bridge {dev} ({args.protocol}, bus {args.bus})")
    bridge = make_driver(dev, **kw)
    print(f"  pydronecan driver: {type(bridge).__name__}")

    ref = None
    ref_frames = []
    ref_stop = threading.Event()
    if args.reference:
        print(f"Opening reference {args.reference}")
        ref = make_driver(args.reference, bitrate=args.bitrate)

        def ref_rx():
            while not ref_stop.is_set():
                f = ref.receive(0.05)
                if f is not None:
                    ref_frames.append(f)

        threading.Thread(target=ref_rx, daemon=True).start()

    # 1. Passive listen.
    counts, sources, fd = listen(bridge, args.seconds)
    total = sum(counts.values())
    print(f"Bridge heard {total} frames in {args.seconds:.0f} s ({fd} CAN FD)")
    for src, n in sorted(sources.items()):
        print(f"  node {src}: {n} NodeStatus")
    if not sources:
        print("FAIL: no DroneCAN nodes heard through the bridge")
        ok = False

    if ref:
        ref_sources = collections.Counter(s for s in map(node_status_source, ref_frames) if s)
        print(f"Reference heard {len(ref_frames)} frames; nodes {sorted(ref_sources)}")
        if set(ref_sources) != set(sources):
            print("FAIL: bridge and reference heard different nodes")
            ok = False
    bridge.close()

    # 2. Active: GetNodeInfo through the bridge.
    node = dronecan.make_node(dev, node_id=args.node_id, **kw)
    replies = {}

    def make_cb(target):
        def cb(event):
            if event is None:
                replies[target] = None
            else:
                replies[target] = event.response
        return cb

    ref_frames.clear()
    for target in sorted(sources):
        node.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), target,
                     make_cb(target), timeout=1.0)
    end = time.monotonic() + 2.0
    while time.monotonic() < end and len(replies) < len(sources):
        node.spin(0.05)
    for target in sorted(sources):
        r = replies.get(target)
        if r is None:
            print(f"FAIL: node {target}: no GetNodeInfo reply")
            ok = False
        else:
            name = r.name.decode() if isinstance(r.name, (bytes, bytearray)) else str(r.name)
            sw = r.software_version
            print(f"  node {target}: {name} sw {sw.major}.{sw.minor} "
                  f"uptime {r.status.uptime_sec} s")
    node.spin(0.3)
    node.close()

    if ref:
        time.sleep(0.2)
        ref_stop.set()
        ours = [f for f in ref_frames if f.extended and (f.id & 0x7F) == args.node_id]
        print(f"Reference heard {len(ours)} frames from our node {args.node_id}")
        if not ours:
            print("FAIL: frames sent through the bridge did not reach the reference")
            ok = False
        ref.close()

    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
