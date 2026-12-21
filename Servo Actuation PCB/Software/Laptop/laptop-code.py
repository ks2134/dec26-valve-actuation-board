#!/usr/bin/env python3
"""
Bench-test console for the Servo Actuation Board over CAN (SH-C31G / candleLight).

Install:   pip install python-can gs_usb pyusb
Run:       python ground_station.py              (gs_usb adapter, Windows or Linux)
           python ground_station.py --socketcan  (Linux, after: sudo ip link set can0 up type can bitrate 125000)

While this script runs it sends a heartbeat every 100 ms. If you close it, or it
crashes, the heartbeat stops and an ARMED board goes to its FAILSAFE positions.

Commands:
  arm                 arm the board (key must be on)
  disarm              disarm (always accepted)
  clear               clear latched faults
  set <ch> <us>       set one channel (1-4) to a pulse width in microseconds
  all <us1> <us2> <us3> <us4>   set all four ('-' leaves a channel unchanged)
  status              print the latest status
  quit
"""

import argparse
import struct
import threading
import time

import can

BITRATE = 125_000

ID_HEARTBEAT = 0x100
ID_COMMAND = 0x101
ID_SERVO_SET = 0x102
ID_STATUS = 0x180
ID_SERVO_POS = 0x181

CMD_ARM, CMD_DISARM, CMD_CLEAR = 0x01, 0x02, 0x03
MAGIC = (0xA5, 0x5A)
NO_CHANGE = 0xFFFF

STATES = {0: "DISARMED", 1: "ARMING", 2: "ARMED", 3: "FAILSAFE"}
FAULTS = ["COMMS_LOST", "ARM_TIMEOUT(key off?)", "RAIL_LOST", "LOW_BATT",
          "BOOT_ABNORMAL", "CAN_BUS_OFF"]
LIVE = ["RAIL", "LOW_BATT_WARN", "HEARTBEAT_OK", "PWM_ON", "CAN_ERR_PASSIVE"]
RESULTS = {0: "-", 1: "OK", 2: "BAD_MAGIC", 3: "NO_HEARTBEAT", 4: "FAULTS_ACTIVE",
           5: "WRONG_STATE", 6: "UNKNOWN_CMD"}


def bits(value, names):
    return ",".join(n for i, n in enumerate(names) if value & (1 << i)) or "none"


class Station:
    def __init__(self, bus):
        self.bus = bus
        self.running = True
        self.lock = threading.Lock()
        self.status = None
        self.positions = None
        self.last_rx = 0.0
        self.last_state = None
        self.last_faults = None

    # ---- background threads -------------------------------------------------
    def heartbeat_loop(self):
        counter = 0
        while self.running:
            self.send(ID_HEARTBEAT, [counter & 0xFF])
            counter += 1
            time.sleep(0.1)

    def receive_loop(self):
        while self.running:
            msg = self.bus.recv(timeout=0.2)
            if msg is None or msg.is_extended_id:
                continue
            if msg.arbitration_id == ID_STATUS and len(msg.data) >= 8:
                d = msg.data
                st = {
                    "state": STATES.get(d[0], str(d[0])),
                    "faults": d[1],
                    "rail_v": (d[2] | d[3] << 8) / 1000.0,
                    "hb_age_ms": d[4] * 10 if d[4] != 255 else None,
                    "result": RESULTS.get(d[5], str(d[5])),
                    "live": d[7],
                }
                with self.lock:
                    self.status = st
                    self.last_rx = time.time()
                if st["state"] != self.last_state or st["faults"] != self.last_faults:
                    print(f"\n>>> {st['state']}  faults: {bits(st['faults'], FAULTS)}  "
                          f"rail {st['rail_v']:.2f} V  last cmd: {st['result']}")
                    self.last_state, self.last_faults = st["state"], st["faults"]
            elif msg.arbitration_id == ID_SERVO_POS and len(msg.data) >= 8:
                with self.lock:
                    self.positions = struct.unpack("<4H", bytes(msg.data[:8]))

    # ---- sending -----------------------------------------------------------
    def send(self, can_id, data):
        try:
            self.bus.send(can.Message(arbitration_id=can_id, data=data, is_extended_id=False))
        except can.CanError as e:
            print(f"send failed: {e}")

    def command(self, cmd):
        self.send(ID_COMMAND, [cmd, *MAGIC])

    def set_servos(self, values):
        self.send(ID_SERVO_SET, list(struct.pack("<4H", *values)))

    def print_status(self):
        with self.lock:
            st, pos, age = self.status, self.positions, time.time() - self.last_rx
        if st is None:
            print("No status received from the board yet - check wiring, termination and bitrate.")
            return
        print(f"state {st['state']} | rail {st['rail_v']:.2f} V | faults {bits(st['faults'], FAULTS)} | "
              f"live {bits(st['live'], LIVE)} | last cmd {st['result']} | "
              f"board heard us {st['hb_age_ms']} ms ago | status age {age*1000:.0f} ms")
        if pos:
            print("servo us: " + "  ".join(f"ch{i+1}={v}" for i, v in enumerate(pos)))


def open_bus(args):
    if args.socketcan:
        return can.Bus(interface="socketcan", channel=args.channel or "can0")
    return can.Bus(interface="gs_usb", channel="canable", index=args.index, bitrate=BITRATE)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--socketcan", action="store_true", help="use Linux SocketCAN instead of gs_usb")
    ap.add_argument("--channel", default=None, help="SocketCAN interface name (default can0)")
    ap.add_argument("--index", type=int, default=0, help="gs_usb device index (default 0)")
    args = ap.parse_args()

    bus = open_bus(args)
    st = Station(bus)
    threading.Thread(target=st.heartbeat_loop, daemon=True).start()
    threading.Thread(target=st.receive_loop, daemon=True).start()
    print(__doc__.split("Commands:")[1])

    try:
        while True:
            parts = input("> ").strip().split()
            if not parts:
                continue
            c = parts[0].lower()
            if c == "arm":
                st.command(CMD_ARM)
            elif c == "disarm":
                st.command(CMD_DISARM)
            elif c == "clear":
                st.command(CMD_CLEAR)
            elif c == "set" and len(parts) == 3:
                ch, us = int(parts[1]), int(parts[2])
                if not 1 <= ch <= 4:
                    print("channel must be 1-4")
                    continue
                vals = [NO_CHANGE] * 4
                vals[ch - 1] = us
                st.set_servos(vals)
            elif c == "all" and len(parts) == 5:
                st.set_servos([NO_CHANGE if p == "-" else int(p) for p in parts[1:]])
            elif c == "status":
                st.print_status()
            elif c in ("quit", "exit"):
                break
            else:
                print("commands: arm | disarm | clear | set <ch> <us> | all <us1> <us2> <us3> <us4> | status | quit")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        # Deliberately no automatic DISARM here: cutting servo power would freeze the
        # valves wherever they are. Stopping the heartbeat makes an armed board move
        # to its FAILSAFE positions instead. Type 'disarm' first if that's what you want.
        st.running = False
        time.sleep(0.3)
        bus.shutdown()


if __name__ == "__main__":
    main()