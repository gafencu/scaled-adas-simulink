#!/usr/bin/env python3
# Reads the BNO055 CHIP_ID (0xA0) over UART. Optional argument: port.

import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/serial0"
BAUD = 115200


def read_reg(ser, reg, length=1):
    # UART read frame: 0xAA 0x01 <reg> <len>
    ser.reset_input_buffer()
    ser.write(bytes([0xAA, 0x01, reg, length]))
    time.sleep(0.05)
    return ser.read(2 + length)


def main():
    print(f"Opening {PORT} @ {BAUD} ...")
    try:
        ser = serial.Serial(PORT, BAUD, timeout=1)
    except Exception as e:
        print(f"FAILED to open port: {e}")
        return

    time.sleep(0.8)  # BNO055 boot ~650 ms

    resp = b""
    for attempt in range(5):  # first read often returns 0xEE 0x07
        resp = read_reg(ser, 0x00, 1)  # CHIP_ID
        if len(resp) >= 3 and resp[0] == 0xBB:
            break
        time.sleep(0.1)

    print("Raw response:", resp.hex() if resp else "(nothing)")

    if len(resp) >= 3 and resp[0] == 0xBB:
        chip_id = resp[2]
        print(f"CHIP_ID = 0x{chip_id:02X} (expected 0xA0)")
        if chip_id == 0xA0:
            print("OK: BNO055 responding over UART.")
        else:
            print("Unexpected CHIP_ID.")
    elif resp[:1] == b"\xEE":
        print(f"Bus error/status from chip ({resp.hex()}).")
    else:
        print("No response (check PS1 high, TX/RX, port, 3.3 V and GND).")

    ser.close()


if __name__ == "__main__":
    main()
