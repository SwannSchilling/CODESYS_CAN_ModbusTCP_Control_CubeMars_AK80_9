#!/usr/bin/env python3
"""
Python MASTER for the two-motor CODESYS PLC (Modbus TCP slave)
==============================================================

Drives the same two-motor synchronized demo as drive_two_motors.py (see the
CubeMars-AK80-9 project), but routes ALL CAN traffic through the PLC:

    +----------------+     Modbus TCP      +--------------------+
    | this script    | ------------------> | PLC_MULTI_MOTOR    |
    | (master)       | <------------------ | (CODESYS, slave)   |
    +----------------+    telemetry / ACK  +----------+---------+
                                                       | CAN 1 Mbps
                                             +---------v----------+
                                             | shared CAN bus      |
                                             | AK80-9 @ 0x68 / M1  |
                                             | AK10-9 @ 0x69 / M2  |
                                             +---------------------+

The PLC owns the real-time part: 20 Hz synchronized command frames,
per-motor heartbeat watchdog, 15 s move timeout, E-stop. This script only
sets targets/limits/control words and reads back telemetry.

Register map (matches MULTI_MOTOR_CAN.st and the README "Multi-Motor
Program" section):
    Motor 1: input 30001-30012 / holding 40001-40012
    Motor 2: input 30013-30024 / holding 40013-40024

Usage:
    pip3 install pymodbus
    python3 modbus_two_motors.py --plc-ip 192.168.2.152

Options:
    --plc-ip IP          PLC address (default 192.168.2.152)
    --port PORT          Modbus TCP port (default 502)
    --speed1 / --speed2  max speed per motor in ERPM  (default 1000 / 2000)
    --accel1 / --accel2  max accel per motor in ERPM/s^2 (default 1000 / 2000)
    --tolerance DEG      arrival tolerance (default 2.0)
    --timeout SEC        per-move arrival timeout (default 20)
    --no-origin          skip the set-origin step
    --telemetry-only     stream telemetry only, do not move
    --reset              pulse RESET (clear PLC fault/timeout latches) first
    --yes                skip the "Press Enter" safety prompt

SAFETY: on exit the script sends E-STOP (motors parked, drives left
enabled). It deliberately does NOT send the Mode-15 disable command -
after a disable the drives need a power cycle to come back.
"""

import argparse
import struct
import time

from pymodbus.client import ModbusTcpClient

# ----------------------------------------------------------------------------
# Register map (12 registers per motor block)
# ----------------------------------------------------------------------------
TELEMETRY_BASE = 30001     # input registers
HOLDING_BASE = 40001       # holding registers
BLOCK = 12                 # registers per motor

# control word bits (holding offset +6)
CTRL_START = 0x0001        # rising edge: arm motion
CTRL_RESET = 0x0008        # rising edge: clear fault/timeout latches
CTRL_ORIGIN_TEMP = 0x0010  # rising edge: set temporary origin
CTRL_ESTOP = 0x0100        # level, self-clearing: stop motion
CTRL_DISABLE = 0x0200      # rising edge: Mode 15 (power cycle to recover!)

# telemetry flag bits (input offset +7)
FLAG_ALIVE = 0x0001
FLAG_REACHED = 0x0002
FLAG_FAULT = 0x0004
FLAG_ARMED = 0x0008
FLAG_TIMEOUT = 0x0010
FLAG_ESTOP = 0x0040
FLAG_DISABLED = 0x0080

ERROR_NAMES = {
    0: "no fault", 1: "over-temperature", 2: "over-current",
    3: "over-voltage", 4: "under-voltage", 5: "encoder fault",
    6: "MOSFET over-temperature", 7: "motor lock-up", 119: "disabled OK",
}


def encode_float(val):
    """float -> two big-endian Modbus registers (high word first)."""
    b = struct.pack('>f', val)
    return [(b[0] << 8) | b[1], (b[2] << 8) | b[3]]


def decode_float(regs):
    """two big-endian registers -> float."""
    return struct.unpack('>f', struct.pack('>HH', regs[0], regs[1]))[0]


class ModbusTwoMotors:
    """Modbus TCP master for the two-motor PLC program."""

    def __init__(self, plc_ip, port=502):
        self.ip = plc_ip
        self.port = port
        self.client = ModbusTcpClient(plc_ip, port=port)

    def connect(self):
        if not self.client.connect():
            raise ConnectionError("cannot connect to PLC at %s:%d" % (self.ip, self.port))

    def close(self):
        self.client.close()

    # ------------------------------------------------------------------
    # write
    # ------------------------------------------------------------------
    def write_motion(self, target, speed, accel, start=False, reset=False,
                     origin_temp=False, estop=False, disable=False):
        """
        One atomic 24-register write covering both motor blocks.
        target/speed/accel are per-motor tuples: (motor1, motor2).
        Returns the control word that was sent.
        """
        ctrl = 0
        if start:       ctrl |= CTRL_START
        if reset:       ctrl |= CTRL_RESET
        if origin_temp: ctrl |= CTRL_ORIGIN_TEMP
        if estop:       ctrl |= CTRL_ESTOP
        if disable:     ctrl |= CTRL_DISABLE
        vals = [0] * 2 * BLOCK
        for m in range(2):
            b = m * BLOCK
            vals[b:b + 2] = encode_float(target[m])
            vals[b + 2:b + 4] = encode_float(speed[m])
            vals[b + 4:b + 6] = encode_float(accel[m])
            vals[b + 6] = ctrl
        res = self.client.write_registers(address=HOLDING_BASE, values=vals)
        if res.isError():
            raise IOError("write of holding registers failed: %s" % res)
        return ctrl

    # ------------------------------------------------------------------
    # read
    # ------------------------------------------------------------------
    def read_all(self):
        """Telemetry for both motors as a list of dicts, or None on error."""
        res = self.client.read_input_registers(address=TELEMETRY_BASE, count=2 * BLOCK)
        if res.isError():
            return None
        r = res.registers
        out = []
        for m in range(2):
            b = m * BLOCK
            te = r[b + 6]  # high byte: temp (signed), low byte: error
            out.append(dict(
                pos=decode_float(r[b:b + 2]),
                speed=decode_float(r[b + 2:b + 4]),
                current=decode_float(r[b + 4:b + 6]),
                temp=(te >> 8) - 256 if te >> 15 else (te >> 8),
                error=te & 0xFF,
                flags=r[b + 7],
                target=decode_float(r[b + 8:b + 10]),
                rx_count=r[b + 10],
                cob_id=r[b + 11],
            ))
        return out

    @staticmethod
    def _fmt(m, fb, targets=None):
        err = " [ERR:%s]" % ERROR_NAMES.get(fb['error'], fb['error']) if fb['error'] else ""
        tgt = " (target %7.1f)" % targets[m] if targets else ""
        return ("  M%d: pos %7.1f deg%s | %7.0f ERPM | %6.2f A | %3d C%s"
                % (m + 1, fb['pos'], tgt, fb['speed'], fb['current'], fb['temp'], err))

    # ------------------------------------------------------------------
    # high-level operations (mirror drive_two_motors.py)
    # ------------------------------------------------------------------
    def stream_telemetry(self, duration=3.0):
        """Liveness check: stream feedback from both motors. Returns True if
        both motors reported alive within the window."""
        print("Streaming telemetry for %.0f s..." % duration)
        end = time.time() + duration
        last = 0.0
        saw = [False, False]
        while time.time() < end:
            fb = self.read_all()
            if fb is not None:
                for m in range(2):
                    if fb[m]['flags'] & FLAG_ALIVE:
                        saw[m] = True
                if time.time() - last > 0.5:
                    for m in range(2):
                        print(self._fmt(m, fb[m]))
                    last = time.time()
            time.sleep(0.05)
        ok = True
        for m in range(2):
            if not saw[m]:
                print("  [WARN] Motor %d not alive - check PLC debug_m%d_alive, "
                      "drive ID, periodic feedback in the app, wiring" % (m + 1, m + 1))
                ok = False
        if ok:
            print("  [OK] Both motors responding.")
        return ok

    def wait_for_arrival(self, targets, tolerance=2.0, timeout=20.0):
        """Block until BOTH motors are within tolerance of their targets
        (the PLC already parks the motors once they arrive). Returns True on
        synchronized arrival, False on timeout."""
        end = time.time() + timeout
        last = 0.0
        while time.time() < end:
            fb = self.read_all()
            if fb is not None:
                if time.time() - last > 0.5:
                    for m in range(2):
                        print(self._fmt(m, fb[m], targets))
                    last = time.time()
                ok = all((fb[m]['flags'] & FLAG_ALIVE) and
                         abs(fb[m]['pos'] - targets[m]) <= tolerance
                         for m in range(2))
                if ok:
                    print("    [OK] Both reached target "
                          "(M1=%.1f deg, M2=%.1f deg)" % (fb[0]['pos'], fb[1]['pos']))
                    return True
            time.sleep(0.05)
        print("    [WARN] Timed out after %.0f s (M1 target %.1f deg, "
              "M2 target %.1f deg)" % (timeout, targets[0], targets[1]))
        print("           If a motor shows the timeout flag, the PLC parked it "
              "(15 s move timeout). Pulse --reset, then re-issue the target.")
        return False


# ----------------------------------------------------------------------------
# demo sequence (same shape as drive_two_motors.py)
# ----------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plc-ip", default="192.168.2.152", help="PLC address")
    ap.add_argument("--port", type=int, default=502, help="Modbus TCP port")
    ap.add_argument("--speed1", type=float, default=1000.0, help="M1 max speed, ERPM")
    ap.add_argument("--speed2", type=float, default=2000.0, help="M2 max speed, ERPM")
    ap.add_argument("--accel1", type=float, default=1000.0, help="M1 max accel, ERPM/s^2")
    ap.add_argument("--accel2", type=float, default=2000.0, help="M2 max accel, ERPM/s^2")
    ap.add_argument("--tolerance", type=float, default=2.0, help="arrival tolerance, deg")
    ap.add_argument("--timeout", type=float, default=20.0, help="per-move timeout, s")
    ap.add_argument("--no-origin", action="store_true", help="skip set-origin step")
    ap.add_argument("--telemetry-only", action="store_true",
                    help="stream telemetry only, do not move")
    ap.add_argument("--reset", action="store_true",
                    help="pulse RESET (clear PLC fault/timeout latches) before starting")
    ap.add_argument("--yes", action="store_true", help="skip the start confirmation prompt")
    args = ap.parse_args()

    do_move = not args.telemetry_only

    print("=" * 64)
    print(" Two-motor Modbus master (PLC_MULTI_MOTOR slave)")
    print("   PLC @ %s:%d" % (args.plc_ip, args.port))
    print("=" * 64)
    print("WARNING: the AK80-9 produces up to ~22 N.m of torque.")
    print("         SECURE THE HARDWARE BEFORE POWERING ON.")
    if do_move and not args.yes:
        try:
            input("Press Enter to start (or Ctrl+C to abort)...")
        except (KeyboardInterrupt, EOFError):
            print("\nAborted before start.")
            return 1

    plc = ModbusTwoMotors(args.plc_ip, args.port)
    ok = False
    try:
        plc.connect()
        print("[+] Connected to PLC %s:%d\n" % (args.plc_ip, args.port))

        print("[1/3] Liveness check - streaming telemetry from both motors")
        if not plc.stream_telemetry(3.0):
            print("[ERROR] One or both motors not responding. "
                  "Aborting without moving anything.")
            return 1

        if args.telemetry_only:
            print("\n[OK] Telemetry-only run complete.")
            ok = True
            return 0

        if args.reset:
            print("\n[2a/3] Pulsing RESET (clear fault/timeout latches)")
            plc.write_motion((0.0, 0.0), (0.0, 0.0), (0.0, 0.0), reset=True)
            time.sleep(0.5)

        print("[2b/3] Setting temporary origins at current position")
        if args.no_origin:
            print("        (skipped via --no-origin)")
        else:
            plc.write_motion((0.0, 0.0), (0.0, 0.0), (0.0, 0.0), origin_temp=True)
            time.sleep(0.8)

        # arm both motors IN PLACE: read current position first so arming
        # does not trigger a move to 0 deg
        fb = plc.read_all()
        t_now = (fb[0]['pos'] if fb else 0.0, fb[1]['pos'] if fb else 0.0)
        print("\n[3/3] Arming both motors in place at %s / %s deg, "
              "then synchronized position test" % ("%.1f" % t_now[0], "%.1f" % t_now[1]))
        spd = (args.speed1, args.speed2)
        acc = (args.accel1, args.accel2)
        plc.write_motion(t_now, spd, acc, start=True)
        time.sleep(0.5)

        # same synchronized test sequence as drive_two_motors.py
        pairs = [(30.0, 30.0), (0.0, 0.0), (60.0, -30.0), (0.0, 0.0)]
        all_ok = True
        for i, (t1, t2) in enumerate(pairs, 1):
            print("\n--- Move %d/%d: M1 -> %.1f deg, M2 -> %.1f deg ---"
                  % (i, len(pairs), t1, t2))
            plc.write_motion((t1, t2), spd, acc)
            all_ok = all_ok and plc.wait_for_arrival((t1, t2),
                                                     tolerance=args.tolerance,
                                                     timeout=args.timeout)
            time.sleep(0.5)

        print("\n" + "=" * 64)
        print(" [OK] Two-motor Modbus demo complete!" if all_ok
              else " [WARN] Demo finished with one or more moves not reaching target.")
        print("=" * 64)
        ok = all_ok

    except KeyboardInterrupt:
        print("\n[STOP] Interrupted by user")
    except Exception as e:
        print("\n[ERROR] %s" % e)
    finally:
        try:
            if do_move:
                print("Sending E-STOP (park both motors, drives stay enabled)...")
                plc.write_motion((0.0, 0.0), (0.0, 0.0), (0.0, 0.0), estop=True)
        except Exception:
            pass
        try:
            plc.close()
        except Exception:
            pass
        print("[OK] Connection closed")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
