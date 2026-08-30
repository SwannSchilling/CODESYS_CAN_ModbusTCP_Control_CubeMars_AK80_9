"""
End-to-end regression test for modbus_two_motors.py (master side).

Runs the full two-motor demo against a FAKE PLC_MULTI_MOTOR slave: a local
Modbus TCP server whose register space behaves like the real ST program
(20 Hz scan: edge-detect START/RESET/ORIGIN/ESTOP, move simulated motors
toward targets, publish telemetry/flags/ACK). No PLC or motors required.

    pip3 install pymodbus
    python3 test_modbus_two_motors.py

Expected: the demo sequence completes, both motors park at 0 deg, exit 0.
"""
import asyncio
import struct
import threading
import time

from pymodbus.simulator import SimData, SimDevice, DataType
from pymodbus.server import ModbusTcpServer

PORT = 15020
TOL = 2.0
HR_OFF = 10000   # merged-register-list offset of holding register 40001
DI_OFF = 0       # merged-register-list offset of input register 30001


def enc_f(v):
    b = struct.pack('>f', v)
    return [(b[0] << 8) | b[1], (b[2] << 8) | b[3]]


class FakePLC:
    """Register-level model of PLC_MULTI_MOTOR (see MULTI_MOTOR_CAN.st)."""

    def __init__(self, regs):
        self.regs = regs
        self.pos = [0.0, 0.0]
        self.armed = [False, False]
        self.estop_seen = [False, False]   # latched: estop was ever applied
        self.timeout = [False, False]
        self.fault = [False, False]
        self.prev_ctrl = [0, 0]
        self.speed = [1000.0, 2000.0]
        self.accel = [1000.0, 2000.0]
        self.target = [0.0, 0.0]
        self.rx_count = [0, 0]
        self.tx_count = [0, 0]
        self.drive = [104, 105]

    def _dec(self, off):
        r = self.regs
        return struct.unpack('>f', struct.pack('>HH', r[HR_OFF + off], r[HR_OFF + off + 1]))[0]

    def tick(self):
        r = self.regs
        for m in (0, 1):
            b = m * 12
            self.target[m] = self._dec(b)
            s = self._dec(b + 2)
            a = self._dec(b + 4)
            self.speed[m] = s if 0.0 < s <= 327670.0 else self.speed[m]
            self.accel[m] = a if 0.0 < a <= 327670.0 else self.accel[m]
            ctrl = r[HR_OFF + b + 6]

            # edge detection (same as the ST program)
            if (ctrl & 0x0001) and not (self.prev_ctrl[m] & 0x0001):
                self.armed[m] = True
                self.timeout[m] = False
            if (ctrl & 0x0008) and not (self.prev_ctrl[m] & 0x0008):
                self.fault[m] = False
                self.timeout[m] = False
            if (ctrl & 0x0010) and not (self.prev_ctrl[m] & 0x0010):
                self.pos[m] = 0.0                      # set origin
            self.prev_ctrl[m] = ctrl

            if ctrl & 0x0100:                          # E-stop, self-clearing
                self.estop_seen[m] = True
                self.armed[m] = False
                r[HR_OFF + b + 6] = ctrl & 0xFEFF

            want = self.armed[m] and not self.timeout[m]
            if want:
                step = self.speed[m] / 10.0 * 0.05     # sim: ERPM/10 = deg/s
                d = self.target[m] - self.pos[m]
                self.pos[m] += max(-step, min(step, d))
                self.tx_count[m] += 1
            reached = abs(self.pos[m] - self.target[m]) <= TOL

            flags = 0x0001                             # alive (always in sim)
            if reached:
                flags |= 0x0002
            if self.fault[m]:
                flags |= 0x0004
            if self.armed[m]:
                flags |= 0x0008
            if self.timeout[m]:
                flags |= 0x0010
            self.rx_count[m] += 5

            r[DI_OFF + b:DI_OFF + b + 2] = enc_f(self.pos[m])
            r[DI_OFF + b + 2:DI_OFF + b + 4] = enc_f(0.0 if reached else self.speed[m])
            r[DI_OFF + b + 4:DI_OFF + b + 6] = enc_f(1.23 + m)
            r[DI_OFF + b + 6] = (45 << 8) | 0          # 45 degC, no error
            r[DI_OFF + b + 7] = flags
            r[DI_OFF + b + 8:DI_OFF + b + 10] = enc_f(self.target[m])
            r[DI_OFF + b + 10] = self.rx_count[m] & 0xFFFF
            r[DI_OFF + b + 11] = 0x2900 + self.drive[m]

            ack = 0x0001 | 0x0004
            if self.armed[m]:
                ack |= 0x0002
            if reached:
                ack |= 0x0008
            if self.timeout[m]:
                ack |= 0x0020
            r[HR_OFF + b + 7] = ack
            for j in range(8, 12):
                r[HR_OFF + b + j] = 0

    def run(self, stop):
        while not stop():
            try:
                self.tick()
            except Exception as e:
                print('[fake-plc] tick error:', type(e).__name__, e)
            time.sleep(0.05)


def main():
    di = SimData(address=30001, count=24, values=[0] * 24, datatype=DataType.REGISTERS)
    hr = SimData(address=40001, count=24, values=[0] * 24, datatype=DataType.REGISTERS)
    dev = SimDevice(id=1, simdata=[di, hr])

    regs_holder = {}
    regs_ready = threading.Event()

    async def run_server():
        server = ModbusTcpServer(dev, address=("127.0.0.1", PORT))
        start, count, regs, _ = server.context.devices[1].block["x"]
        assert start == 30001, start
        regs_holder["regs"] = regs
        regs_ready.set()
        await server.serve_forever()

    threading.Thread(target=lambda: asyncio.run(run_server()), daemon=True).start()
    assert regs_ready.wait(5.0), "fake server did not start"
    fake = FakePLC(regs_holder["regs"])
    stop_flag = threading.Event()
    threading.Thread(target=fake.run, args=(stop_flag.is_set,), daemon=True).start()
    time.sleep(0.3)

    import sys
    import modbus_two_motors as M

    sys.argv = ["modbus_two_motors.py",
                "--plc-ip", "127.0.0.1", "--port", str(PORT),
                "--tolerance", "2.0", "--timeout", "20", "--yes"]
    rc = M.main()

    time.sleep(0.5)
    assert rc == 0, "demo did not complete successfully"
    assert not fake.armed[0] and not fake.armed[1], "motors still armed after E-stop"
    assert fake.estop_seen[0] and fake.estop_seen[1], "E-stop was never applied"
    assert fake.pos[0] == 0.0 and fake.pos[1] == 0.0, fake.pos
    stop_flag.set()
    print("[test] ALL PASS - demo completed, both motors parked at 0 deg")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
