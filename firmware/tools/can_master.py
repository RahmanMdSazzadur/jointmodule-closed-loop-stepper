#!/usr/bin/env python3
"""PC-side controller for JointModule nodes over a USB-CAN adapter (python-can; slcan/CANable, PCAN, gs_usb, socketcan).
   pip install python-can
   examples:
     python can_master.py --iface slcan --channel COM5 scan
     python can_master.py --iface slcan --channel COM5 enable 1
     python can_master.py --iface slcan --channel COM5 move 1 90.0
     python can_master.py --iface socketcan --channel can0 monitor
"""
import argparse, struct, time
import can

CMD = dict(ENABLE=0x01, TARGET=0x02, VMAX=0x03, AMAX=0x04, CURRENT=0x05, ZERO=0x06, STOP=0x07, GET_STATUS=0x08,
           SET_ID=0x09, CLEAR_FAULT=0x0A, GEAR=0x0B, HEARTBEAT=0x0C)
FLAGS = ["ENABLED", "MOVING", "FOLLOW_ERR", "ENC_ERR", "DRV_OTPW", "DRV_FAULT", "VM_LOW", "TIMEOUT"]


def send(bus, node, cmd, payload=b""):
    bus.send(can.Message(arbitration_id=0x200 + node, data=bytes([CMD[cmd]]) + payload, is_extended_id=False))


def decode(msg):
    i = msg.arbitration_id
    if 0x181 <= i <= 0x1BF:
        pos, vel, flags, ferr = struct.unpack("<ihBB", msg.data[:8])
        f = ",".join(n for k, n in enumerate(FLAGS) if flags >> k & 1) or "-"
        return f"node {i - 0x180:2d}  pos {pos / 100:9.2f} deg  vel {vel / 10:8.1f} deg/s  follow-err {ferr / 10:4.1f} deg  [{f}]"
    if 0x281 <= i <= 0x2BF:
        vm, ma, st = struct.unpack("<HHI", msg.data[:8])
        return f"node {i - 0x280:2d}  VM {vm / 1000:5.2f} V  I {ma} mA  DRV_STATUS 0x{st:08X}"
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--iface", default="slcan"); ap.add_argument("--channel", default="COM5")
    ap.add_argument("--bitrate", type=int, default=500000)
    ap.add_argument("cmd", choices=["scan", "monitor", "enable", "disable", "move", "zero", "stop", "current", "gear",
                                     "vmax", "amax", "setid", "clear"])
    ap.add_argument("args", nargs="*")
    a = ap.parse_args()
    bus = can.Bus(interface=a.iface, channel=a.channel, bitrate=a.bitrate)
    n = int(a.args[0]) if a.args and a.cmd not in ("scan", "monitor") else 0
    if a.cmd == "scan":
        send(bus, 0, "GET_STATUS"); t = time.time(); seen = set()
        while time.time() - t < 0.5:
            m = bus.recv(0.1)
            if m and 0x181 <= m.arbitration_id <= 0x1BF:
                seen.add(m.arbitration_id - 0x180)
        print("nodes found:", sorted(seen) or "none")
    elif a.cmd == "monitor":
        while True:
            m = bus.recv(1.0)
            if m and (s := decode(m)):
                print(s)
    elif a.cmd == "enable": send(bus, n, "ENABLE", b"\x01")
    elif a.cmd == "disable": send(bus, n, "ENABLE", b"\x00")
    elif a.cmd == "move": send(bus, n, "TARGET", struct.pack("<i", round(float(a.args[1]) * 100)))
    elif a.cmd == "zero": send(bus, n, "ZERO")
    elif a.cmd == "stop": send(bus, n, "STOP")
    elif a.cmd == "current": send(bus, n, "CURRENT", struct.pack("<HB", int(a.args[1]), int(a.args[2]) if len(a.args) > 2 else 50))
    elif a.cmd == "gear": send(bus, n, "GEAR", struct.pack("<HB", round(float(a.args[1]) * 100), int(a.args[2]) if len(a.args) > 2 else 0))
    elif a.cmd == "vmax": send(bus, n, "VMAX", struct.pack("<I", round(float(a.args[1]) * 100)))
    elif a.cmd == "amax": send(bus, n, "AMAX", struct.pack("<I", round(float(a.args[1]) * 100)))
    elif a.cmd == "setid": send(bus, n, "SET_ID", bytes([int(a.args[1])]))
    elif a.cmd == "clear": send(bus, n, "CLEAR_FAULT")
    bus.shutdown()


if __name__ == "__main__":
    main()
