# CODESYS CAN Control for CubeMars AK80-9 Servo Motor

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)

Production-ready CODESYS implementation for controlling CubeMars AK80-9 servo motors via **CAA CAN Layer 2 Low Level** interface with Modbus TCP.

## Overview

This program provides position control for CubeMars AK80-9 servo motors using:
- **CAA Low Level Extern** (CL2) for CAN communication
- CAN 2.0B with 29-bit identifiers
- Modbus TCP for SCADA/HMI integration
- Direct motor control via proprietary CubeMars CAN protocol

## Hardware Requirements

- **Motor:** CubeMars AK80-9 (tested configuration)
- **PLC:** Any CODESYS controller with CAN interface and CAA CAN Layer 2 library support
- **CAN bus:** 120Ω termination resistors or EATON XC-303/203 with adjustable jumpers

## Modbus Register Map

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

## Debug Variables (Monitor in CODESYS)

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

## Configurable Parameters

Modify in PLC code:

```iecst
SPEED_DEG_PER_SEC := 500;     // Default speed (deg/s)
RPA := 500;                   // Default acceleration (deg/s²)
POSITION_TOLERANCE := 1.0;    // Position deadband (degrees)
SEND_INTERVAL_MS := T#50MS;   // Command rate (20Hz default)
```

## CAN Protocol Details (As Implemented)

**Telemetry Reception - CAN ID: 0x2968 (29-bit)**
- 8-byte data payload
- Bytes 0-1: Position (signed integer, scale 0.1°/bit)
- Bytes 2-3: Speed (integer, deg/s)
- Bytes 4-5: Current (integer, scale 0.01A/bit)  
- Byte 6: Temperature (integer, °C)
- Byte 7: Error code

**Position Command - CAN ID: 0x668 (29-bit)**
- 8-byte data payload
- Bytes 0-3: Target position (32-bit integer, scale: 10000 = 180°)
- Bytes 4-5: Speed command (integer, scale: deg/s × 10)
- Bytes 6-7: Acceleration RPA (integer, scale: deg/s² × 10)

**Motor Enable - CAN ID: 0x6040 (29-bit)**
- 2-byte data payload
- Bytes 0-1: Control word (0x0F00 to enable)

## Troubleshooting

| Issue | Check |
|-------|-------|
| `debug_xInit = FALSE` | CAN driver loaded? Hardware detected? |
| `debug_motorAlive = FALSE` | Motor transmitting on 0x2968? Baud rate 1000k? Termination resistors? |
| Motor won't enable | Any fault active? Write 0x0008 to 40007 to reset |
| No Modbus access | Modbus TCP server enabled in CODESYS device configuration |

## License

MIT License

## Disclaimer

This code is provided as-is based on the actual implementation shown. Test thoroughly with your specific hardware before production use.
