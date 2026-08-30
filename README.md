# CODESYS CAN Control for CubeMars AK80-9 Servo Motor

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)

Production-ready CODESYS implementation for controlling CubeMars AK80-9 servo motors via **CAA CAN Layer 2 Low Level** interface with Modbus TCP.

## Overview

CODESYS implementation for controlling CubeMars AK-series servo motors via the
**CAA CAN Layer 2 Low Level** (CL2) interface with Modbus TCP:

- **CAA Low Level Extern** (CL2) for CAN communication
- CAN 2.0B with 29-bit extended identifiers
- Modbus TCP for SCADA/HMI integration
- Direct motor control via the CubeMars AK-series CAN protocol (manual V3.2.0)

## Programs in this repository

| File | Program | Purpose |
|------|---------|---------|
| `MODBUS_TCP_CAN.st` | `PLC_PRG` | Original single-motor position control (drive ID 0x68) + Modbus |
| `SIMPLE_SWEEP.st` | `PRG_PLC` | Standalone 0°↔180° continuous sweep test |
| `modbus_two_motors.py` | Python (pymodbus) | Master-side driver tool for the multi-motor program (Modbus TCP client) |
| `MULTI_MOTOR_CAN.st` | `PLC_MULTI_MOTOR` (+ UDT `T_AKMOTOR`) | **Two (up to four) motors on ONE shared CAN bus, synchronized, + Modbus** |

> ⚠ Only one of these programs should open the CAN driver in a project at a
> time — they all call `CL2.DriverOpenH()` on interface 0. For two-motor
> control use `MULTI_MOTOR_CAN.st` and remove/ignore the others.

## Multi-Motor Program (PLC_MULTI_MOTOR)

`MULTI_MOTOR_CAN.st` drives **two CubeMars AK actuators over a single CAN
bus** — the PLC port of the `drive_two_motors.py` demo from the
CubeMars-AK80-9 Python project. Both motors speak the same wire protocol and
are distinguished only by their CAN **drive ID** (the low byte of every frame
ID), so one CAA CL2 driver carries both:

- Motor 1 — AK80-9 — drive ID `0x68` / 104 → feedback `0x2968`, command `0x0668`
- Motor 2 — AK10-9 — drive ID `0x69` / 105 → feedback `0x2969`, command `0x0669`

The control loop runs on **one shared 20 Hz tick**: every tick the PLC sends
one Mode-6 position-velocity frame to each armed motor and polls each
motor's 0x29xx feedback, so both motors move **in lockstep** (the same
pattern as Python's `synchronized_move()`). When both are within their
tolerance the frames stop and `debug_allReached` goes TRUE; the drives hold
position.

### Prerequisites

- Both motors configured in the CubeMars upper-computer app with **unique
  CAN IDs** (default 0x68 / 0x69), 1 Mbps, **periodic feedback enabled**
  (the PLC watches a 500 ms heartbeat per motor).
- Both on the same CAN bus (CAN_H/CAN_L, 120 Ω termination at each end).
- Motor parameter identification + encoder calibration done in the app.
- ⚠ The AK80-9 develops up to ~22 N·m — **secure the hardware before
  powering on.**

### Register map (12 registers per motor)

| Block | Input registers | Holding registers |
|-------|-----------------|-------------------|
| Motor 1 | 30001-30012 | 40001-40012 |
| Motor 2 | 30013-30024 | 40013-40024 |

**Input registers (read-only telemetry), offsets within each block:**

| Offset | Description | Encoding |
|--------|-------------|----------|
| +0 / +1 | Motor position (degrees) | IEEE754 Float, Big-Endian |
| +2 / +3 | Motor speed (ERPM, electrical) | IEEE754 Float, Big-Endian |
| +4 / +5 | Motor current (A) | IEEE754 Float, Big-Endian |
| +6 | High byte: temperature (°C, signed) · Low byte: error code | WORD |
| +7 | Status flags (see below) | WORD |
| +8 / +9 | Target position the PLC is driving (degrees) | IEEE754 Float, Big-Endian |
| +10 | Telemetry frame counter (rolling) | WORD |
| +11 | Telemetry COB-ID (0x29xx) | WORD |

**Status flags (+7):**

| Bit | Value | Meaning |
|-----|-------|---------|
| 0 | 0x0001 | Motor alive (feedback received within 500 ms) |
| 1 | 0x0002 | Target reached (within 2.0° tolerance) |
| 2 | 0x0004 | Fault latched (error code 1-7 seen since power-up/RESET) |
| 3 | 0x0008 | Motion armed (START issued) |
| 4 | 0x0010 | Move timed out (no arrival within 15 s) |
| 6 | 0x0040 | E-stop active |
| 7 | 0x0080 | Drive disabled (0x77 disable-confirmation received) |

**Holding registers (commands), offsets within each block:**

| Offset | Description | Range / Encoding |
|--------|-------------|------------------|
| +0 / +1 | Target position | IEEE754 Float, −36000…36000° |
| +2 / +3 | Max speed | IEEE754 Float, ERPM (0 = use built-in default: 1000 for motor 1, 2000 for motor 2) |
| +4 / +5 | Max acceleration | IEEE754 Float, ERPM/s² (0 = built-in default) |
| +6 | Control word | WORD (see below) |
| +7 | Status/ACK (PLC writes) | WORD (see below) |
| +8…+11 | Reserved (PLC forces 0) | — |

**Control word (+6):**

| Bit | Value | Action |
|-----|-------|--------|
| 0 | 0x0001 | START (rising edge): arm this motor — begin continuous 20 Hz command frames toward the target |
| 3 | 0x0008 | RESET (rising edge): clear the PLC's latched-fault and move-timeout flags |
| 4 | 0x0010 | SET ORIGIN temporary (rising edge): Mode 5, zero = current position (lost on power-off) |
| 8 | 0x0100 | E-STOP (level, self-clearing): stop this motor's motion immediately |
| 9 | 0x0200 | DISABLE (rising edge): Mode 15, drive output off (drive confirms with a 0x77 frame) |
| 10 | 0x0400 | SET ORIGIN permanent (rising edge): Mode 5, zero saved to flash |

**Status/ACK (+7, written by the PLC):**

| Bit | Value | Meaning |
|-----|-------|---------|
| 0 | 0x0001 | PLC initialized (CAN driver + receivers ready) |
| 1 | 0x0002 | Motion armed |
| 2 | 0x0004 | Motor alive |
| 3 | 0x0008 | Target reached |
| 4 | 0x0010 | Fault latched |
| 5 | 0x0020 | Move timed out |
| 6 | 0x0040 | E-stop active |
| 7 | 0x0080 | Drive disabled |

### Operating sequence

1. Power both motors up (drives are enabled by default at power-up — there
   is **no enable command** in the CubeMars protocol; the old single-motor
   program's 0x6040 "enable" write was a no-op to a non-existent drive ID).
2. Optionally write SET ORIGIN (bit 4) to zero both motors where they are.
3. Write the target/speed/accel pairs for **both** motors and pulse START
   (bit 0) in **one** Modbus transaction → both motors start moving in sync.
4. New targets: just write new target floats to 40001-40002 / 40013-40014 —
   the motors follow on the next tick, no re-arming needed.
5. Watch `debug_allReached` (or the +7 flags) to detect synchronized
   arrival. A move that does not arrive within 15 s stops that motor's
   frames and sets the timeout flag; clear it with RESET (bit 3).

> Note: after a DISABLE (Mode 15) the drive stays off. Re-enable by
> power-cycling the drive, or try issuing START again — verify on your
> hardware which behavior your firmware shows.

### Python (pymodbus) example — synchronized two-motor moves

```python
import struct
import time
from pymodbus.client import ModbusTcpClient

PLC_IP = '192.168.2.152'  # adjust to your PLC's IP

def encode_float(val):
    b = struct.pack('>f', val)
    return [(b[0] << 8) | b[1], (b[2] << 8) | b[3]]

def decode_float(regs):
    return struct.unpack('>f', struct.pack('>HH', regs[0], regs[1]))[0]

def write_both(client, t1, s1, a1, t2, s2, a2, start=False,
               origin_temp=False, reset=False, e_stop=False, disable=False):
    """One atomic 24-register write covering both motor blocks."""
    ctrl = 0
    if start:       ctrl |= 0x0001
    if reset:       ctrl |= 0x0008
    if origin_temp: ctrl |= 0x0010
    if e_stop:      ctrl |= 0x0100
    if disable:     ctrl |= 0x0200
    vals = [0] * 24
    for m, (t, s, a) in enumerate(((t1, s1, a1), (t2, s2, a2))):
        b = m * 12
        vals[b:b + 2] = encode_float(t)
        vals[b + 2:b + 4] = encode_float(s)
        vals[b + 4:b + 6] = encode_float(a)
        vals[b + 6] = ctrl
    client.write_registers(address=40001, values=vals)

def read_both(client):
    res = client.read_input_registers(address=30001, count=24)
    if res.isError():
        return None
    r = res.registers
    out = []
    for m in range(2):
        b = m * 12
        out.append(dict(
            pos=decode_float(r[b:b + 2]),
            speed=decode_float(r[b + 2:b + 4]),
            current=decode_float(r[b + 4:b + 6]),
            temp=(r[b + 6] >> 8) - 256 if (r[b + 6] >> 15) else (r[b + 6] >> 8),
            error=r[b + 6] & 0xFF,
            flags=r[b + 7],
        ))
    return out

def wait_both(client, t1, t2, tol=2.0, timeout=20.0):
    end = time.time() + timeout
    while time.time() < end:
        fb = read_both(client)
        if fb:
            ok = all(abs(f['pos'] - t) <= tol for f, t in zip(fb, (t1, t2)))
            print(f"  M1: {fb[0]['pos']:8.1f} deg (err {fb[0]['error']}) | "
                  f"M2: {fb[1]['pos']:8.1f} deg (err {fb[1]['error']})")
            if ok:
                return True
        time.sleep(0.5)
    return False

def main():
    client = ModbusTcpClient(PLC_IP, port=502)
    assert client.connect(), "cannot connect to PLC"
    print("[+] connected to", PLC_IP)

    # Arm both motors (first call only - START is edge-triggered and
    # stays latched in the PLC until E-stop).
    write_both(client, 0, 1000, 1000, 0, 2000, 2000, start=True)
    time.sleep(0.5)

    # Optional: zero both motors at their current position
    # write_both(client, 0, 0, 0, 0, 0, 0, origin_temp=True)

    # Same synchronized test sequence as drive_two_motors.py
    for t1, t2 in ((30.0, 30.0), (0.0, 0.0), (60.0, -30.0), (0.0, 0.0)):
        print(f"--- move: M1 -> {t1:.1f} deg, M2 -> {t2:.1f} deg ---")
        write_both(client, t1, 1000, 1000, t2, 2000, 2000)
        wait_both(client, t1, t2)
        time.sleep(0.5)

    client.close()

if __name__ == "__main__":
    main()
```

### Configuring in CODESYS

1. Add `MULTI_MOTOR_CAN.st` to the project (it contains the `T_AKMOTOR`
   UDT and the `PLC_MULTI_MOTOR` program).
2. In the Modbus TCP server configuration, bulk-link
   `PLC_MULTI_MOTOR.mb_Telemetry` to input registers **30001-30024** and
   `PLC_MULTI_MOTOR.mb_Holding` to holding registers **40001-40024**
   (big-endian word order, same as the single-motor program).
3. Adjust `MOTOR_COUNT` (1-4) and the per-motor `driveId` / speed defaults
   in **SECTION 0** of the program to match your setup.

### Standalone Python master script

`modbus_two_motors.py` (repository root) is the ready-to-run master-side
tool that drives the PLC over Modbus TCP. It mirrors the
`drive_two_motors.py` demo from the CubeMars-AK80-9 project, but all CAN
traffic flows through the PLC:

    pip3 install pymodbus
    python3 modbus_two_motors.py --plc-ip 192.168.2.152

Sequence: telemetry liveness check (3 s) → set temporary origins → arm both
motors in place → synchronized position test (30,30) → (0,0) → (60,-30) →
(0,0), waiting for both motors to arrive after every move. On exit it sends
E-STOP (motors parked, drives left enabled) — it deliberately does NOT send
the Mode-15 disable, which would require a power cycle to recover. Useful
flags: `--telemetry-only`, `--no-origin`, `--speed1/--speed2`,
`--accel1/--accel2`, `--tolerance`, `--timeout`, `--reset`, `--yes`.

The inline example under "Python (pymodbus) example" above is the minimal
building block (one 24-register write + read); the script is the full demo
with arrival waiting and error handling.

### Scaling beyond two motors (and the four-motor cap)

The `ARRAY[1..4] OF T_AKMOTOR` bound and the 24-wide Modbus tables are a
**design choice, not a protocol limit** — the 1-byte drive ID allows up to
127 drives on one bus, and all per-motor logic in the program is already
loop-based. To drive N motors:

1. widen `motor : ARRAY[1..N] OF T_AKMOTOR;` (and `prev_CtrlWord`) and set
   `MOTOR_COUNT := N`;
2. grow the Modbus tables to `ARRAY[0..12*N-1] OF WORD` and bulk-link the
   matching ranges (input 30001..30001+12*N-1, holding 40001..40001+12*N-1);
3. raise `ctMessages` in `CL2.DriverOpenH` to at least `N + 4` (one message
   slot per receiver plus in-flight TX messages);
4. extend the SECTION 9 debug variables — or just watch `motor[k].positionDeg`
   directly in the CODESYS watch window.

The practical ceilings are the PLC scan time (N command frames per 20 Hz
tick) and the CAA CL2 message pool of your target.

### CAN protocol reference (CubeMars AK manual V3.2.0)

Extended (29-bit) frames, `ID = (FunctionID << 8) | DriveID`:

| Direction | ID | Payload |
|-----------|----|---------|
| RX | `0x29xx` | 8 B: int16 position (×0.1 = °, ±3200°) · int16 speed (×10 = ERPM) · int16 current (×0.01 = A) · int8 temperature · uint8 error code |
| TX | `0x06xx` | 8 B: int32 position (×10⁴ = °) · int16 speed (×10 = ERPM) · int16 accel (×10 = ERPM/s²) — must be re-sent continuously |
| TX | `0x05xx` | 1 B: 0 = temporary origin, 1 = permanent origin |
| TX | `0x0Fxx` | motor disable — drive answers one `0x29xx` frame with `DATA[7] = 0x77` |

## Hardware Requirements

- **Motor:** CubeMars AK80-9 (tested configuration)
- **PLC:** Any CODESYS controller with CAN interface and CAA CAN Layer 2 library support
- **CAN bus:** 120Ω termination resistors or EATON XC-303/203 with adjustable jumpers

## Modbus Register Map (single-motor program PLC_PRG)

### Input Registers (30001-30012) - Read-Only Telemetry

| Register | Description | Data Type | Encoding |
|----------|-------------|-----------|----------|
| 30001-30002 | Motor Position (degrees) | IEEE754 Float | Big-Endian |
| 30003-30004 | Motor Speed (deg/sec) | IEEE754 Float | Big-Endian |
| 30005-30006 | Motor Current (Amps) | IEEE754 Float | Big-Endian |
| 30007 | Status Word + Error Code | WORD | High byte: Status bits (see below)<br>Low byte: Error Code |
| 30008 | Status Flags | WORD | Bitfield (see below) |
| 30009-30010 | Motor Temperature (°C) | INT | Big-Endian, scale 1.0 |
| 30011 | Telemetry Counter | WORD | Rolling counter (0-65535) |
| 30012 | CAN COB-ID | WORD | Fixed: 0x2968 |

**Register 30007 - Status Word Layout:**
- High Byte (bits 8-15): Motor status from CAN message
  - Bit0 (value 1): Ready to Switch On
  - Bit1 (value 2): Switched On  
  - Bit2 (value 4): Operation Enabled
  - Bit3 (value 8): Fault
- Low Byte (bits 0-7): Error Code (0=No fault, 1-7 defined in code)

**Register 30008 - Status Flags:**
| Bit | Value | Meaning |
|-----|-------|---------|
| 0 | 0x0001 | Motor Alive (receiving CAN telemetry) |
| 2 | 0x0004 | Fault Active |
| 4 | 0x0010 | Operation Enabled |
| 5 | 0x0020 | Motor Enabled by PLC |
| 6 | 0x0040 | System Active (motion enabled) |

### Holding Registers (40001-40012) - Writeable Commands

| Register | Description | Data Type | Range | Encoding |
|----------|-------------|-----------|-------|----------|
| 40001-40002 | Target Position | IEEE754 Float | 0.0 - 180.0° | Big-Endian |
| 40003-40004 | Speed Command | IEEE754 Float | 1.0 - 1000.0 deg/s | Big-Endian |
| 40005-40006 | Acceleration | IEEE754 Float | 1.0 - 2000.0 deg/s² | Big-Endian |
| 40007 | Control Word | WORD | Bitfield | Big-Endian |
| 40008 | Status/ACK (READ-ONLY) | WORD | Bitfield | Big-Endian |
| 40009-40012 | Reserved | - | - | Returns 0 |

**Register 40007 - Control Word Bits:**
| Bit | Value | Function |
|-----|-------|----------|
| 0 | 0x0001 | Start Motion (rising edge enables systemActive) |
| 3 | 0x0008 | Reset Fault (rising edge clears fault state) |
| 8 | 0x0100 | Emergency Stop (self-clearing, disables systemActive) |

**Register 40008 - Status/ACK Bits:**
| Bit | Value | Meaning |
|-----|-------|---------|
| 0 | 0x0001 | PLC Initialized (xInit = TRUE) |
| 1 | 0x0002 | Motor Enabled |
| 2 | 0x0004 | Fault Condition |
| 3 | 0x0008 | System Active |

## Getting Started

### 1. CAN Bus Configuration

Configure your CODESYS CAN with:
- **Baud rate:** 1000 kbit/s
- **29-bit identifiers:** Enabled

### 2. Motor Configuration (CubeMars AK80-9)

Using CubeMars configuration tool, set:
- **Transmit CAN ID:** 0x2968 (adjust to your motors can id)
- **Control mode:** Position mode
- **Position scaling:** As per motor defaults (code uses 10,000 counts = 180°)

### 3. CODESYS Library Dependencies

Add to your project:
- **CAA CAN Layer 2** (CL2) - Low Level Extern
- **Standard CODESYS libraries**

## Modbus Communication Examples

### Python (pymodbus)

```python
import struct
import time
import sys
from pymodbus.client import ModbusTcpClient

PLC_IP = '192.168.2.152' # adjust to your PLCs ip

def encode_float(val):
    b = struct.pack('>f', val)
    return [(b[0] << 8) | b[1], (b[2] << 8) | b[3]]

def build_control_word(start=False, set_manual=False, reset_fault=False, e_stop=False):
    w = 0
    if start:       w |= 0x0001
    if set_manual:  w |= 0x0004
    if reset_fault: w |= 0x0008
    if e_stop:      w |= 0x0100
    return w

def read_telemetry(client):
    """Read and display telemetry data from PLC"""
    res = client.read_input_registers(address=30001, count=12)
    if not res.isError():
        regs = res.registers
        pos = struct.unpack('>f', struct.pack('>HH', regs[0], regs[1]))[0]
        speed = struct.unpack('>f', struct.pack('>HH', regs[2], regs[3]))[0]
        current = struct.unpack('>f', struct.pack('>HH', regs[4], regs[5]))[0]
        temp = regs[6]
        # Error code is low byte, status word low byte is high byte of register 7
        error_code = regs[7] & 0xFF
        print(f"   Position: {pos:.2f}° | Speed: {speed:.2f}°/s | Current: {current:.2f}A | Temp: {temp}°C")
        print(f"   Error Code: {error_code} (0=OK, 1=Over-temp, 2=Over-current, 3=Over-voltage, 4=Under-voltage, 5=Encoder, 6=MOSFET, 7=Lock-up)")
        return pos, speed, current, temp, error_code
    return None, None, None, None, None

def main():
    client = ModbusTcpClient(PLC_IP, port=502)
    if not client.connect():
        print(f"[!] Failed to connect to {PLC_IP}")
        sys.exit(1)
    
    print(f"[+] Connected to {PLC_IP}\n")
    print("Commands:")
    print("  Enter position (0-180) to move motor")
    print("  't' to read telemetry")
    print("  'q' to quit\n")
    
    try:
        # Switch to MANUAL mode
        print("Sending: Toggle to Manual Mode...")
        cmd_manual = build_control_word(set_manual=True)
        hold_regs = [0]*6 + [cmd_manual, 0, 0, 0, 0, 0]
        client.write_registers(address=40001, values=hold_regs)
        time.sleep(0.5)
        
        # Initial telemetry
        pos, _, _, _, _ = read_telemetry(client)
        if pos is not None:
            print(f"   Current Position: {pos:.2f}°\n")
        
        # Main loop - interactive position commands
        while True:
            user_input = input("\nEnter command (position 0-180, 't' for telemetry, 'q' to quit): ").strip()
            
            if user_input.lower() == 'q':
                print("[+] Quitting...")
                break
            elif user_input.lower() == 't':
                read_telemetry(client)
                continue
            
            try:
                target_pos = float(user_input)
                if target_pos < 0 or target_pos > 180:
                    print("[!] Position must be between 0 and 180 degrees")
                    continue
                
                # Send position command with start
                TARGET_SPD = 200.0
                TARGET_ACC = 50.0
                
                cmd_start = build_control_word(start=True)
                hold_regs = encode_float(target_pos) + encode_float(TARGET_SPD) + encode_float(TARGET_ACC)
                hold_regs.extend([cmd_start, 0, 0, 0, 0, 0])
                
                client.write_registers(address=40001, values=hold_regs)
                print(f"Sent: Position={target_pos:.1f}°")
                
                # Just report the command - user can type 't' to check telemetry
                print("   Motor moving... type 't' to check telemetry")
                    
            except ValueError:
                print("[!] Invalid input. Enter a number 0-180, 't' for telemetry, or 'q' to quit")
        
    except KeyboardInterrupt:
        print("\n[!] Interrupted by user")
    finally:
        client.close()
        print("[+] Connection closed")

if __name__ == "__main__":
    main()
```

## Debug Variables (single-motor program PLC_PRG - monitor in CODESYS)

| Variable | Description |
|----------|-------------|
| `debug_xInit` | CAN initialization complete |
| `debug_motorAlive` | Receiving telemetry from motor |
| `debug_motorEnabled` | Motor enable sequence complete |
| `debug_currentPosition` | Actual position (degrees) |
| `debug_targetPosition` | Commanded position (degrees) |
| `debug_targetReached` | Within tolerance (1.0° default) |
| `debug_motorSpeed` | Actual speed (deg/s) |
| `debug_motorCurrent` | Motor current (A) |
| `debug_motorTemp` | Temperature (°C) |
| `debug_motorErrorCode` | Fault code (0=no fault) |
| `debug_errorCodeMeaning` | Fault description |
| `debug_sendCount` | CAN messages sent |
| `debug_lastError` | Last CAN error code |

## Configurable Parameters (single-motor program PLC_PRG)

Modify in PLC code:

```iecst
SPEED_DEG_PER_SEC := 500;     // Default speed (deg/s)
RPA := 500;                   // Default acceleration (deg/s²)
POSITION_TOLERANCE := 1.0;    // Position deadband (degrees)
SEND_INTERVAL_MS := T#50MS;   // Command rate (20Hz default)
```

## CAN Protocol Details (as implemented; per CubeMars manual V3.2.0)

**Telemetry Reception - CAN ID: 0x2968 (29-bit)**
- 8-byte data payload
- Bytes 0-1: Position (signed int16, scale 0.1°/count, ±3200°)
- Bytes 2-3: Speed (signed int16, scale 10 counts = 1 ERPM)
- Bytes 4-5: Current (signed int16, scale 0.01A/count)
- Byte 6: Temperature (signed int8, °C)
- Byte 7: Error code

**Position-Velocity Command - CAN ID: 0x668 (29-bit)**
- 8-byte data payload
- Bytes 0-3: Target position (int32, scale: 10000 counts = 1°)
- Bytes 4-5: Max speed (int16, scale: 10 counts = 1 ERPM)
- Bytes 6-7: Max acceleration (int16, scale: 10 counts = 1 ERPM/s²)
- Must be re-sent continuously (~20 Hz); the drive stops following when frames stop.

**Motor "Enable" - CAN ID: 0x6040 (29-bit) - NOT part of the CubeMars protocol**
- 2-byte data payload
- Bytes 0-1: Control word (0x0F00)
- ⚠ 0x6040 = mode 0x60 + drive ID 0x40, which does not exist, so the drives
  ignore this frame (it is a no-op). CubeMars AK drives are enabled by default
  at power-up; the protocol has no enable command. Use Mode 15 (0x0Fxx) to
  disable a drive.

## Troubleshooting

| Issue | Check |
|-------|-------|
| `debug_xInit = FALSE` | CAN driver loaded? Hardware detected? |
| `debug_motorAlive = FALSE` | Motor transmitting on 0x2968? Baud rate 1000k? Termination resistors? |
| Motor won't enable | Any fault active? Write 0x0008 to 40007 to reset |
| No Modbus access | Modbus TCP server enabled in CODESYS device configuration |
| Multi-motor: debug_m1_alive / debug_m2_alive FALSE | Is periodic feedback enabled in the app for BOTH drives? Unique drive IDs (0x68/0x69)? 1 Mbps? 120 ohm termination? |
| Multi-motor: one motor moves, the other does | START bit written to that motor control word (40007/40019)? Drive not disabled (flag bit 7)? Target within 3200 deg of its origin? |
| Multi-motor: timeout flag keeps setting | Speed/accel limits sensible for the axis? Obstruction? Check debug_m1_error / debug_m2_error (0x77 = disabled) |
| Position telemetry jumps 3200 deg | 0x29 position is int16 (3200 deg); enable the optional 4-byte position frame (Mode 16, param 0x8000) for multi-turn use |

## License

MIT License

## Disclaimer

This code is provided as-is based on the actual implementation shown. Test thoroughly with your specific hardware before production use.
