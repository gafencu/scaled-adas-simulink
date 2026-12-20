#!/usr/bin/env python3
# Direct Pi -> Arduino serial test (gateway in Pi mode, wheels off the ground). Optional argument: port.

import sys, time, serial

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
baud = 115200

print(f"Opening {port} @ {baud} ...")
s = serial.Serial(port, baud, timeout=0.1)
time.sleep(3.5)


def send(throttle, steering, secs):
    print(f"  throttle={throttle}  steering={steering}   ({secs}s)")
    t0 = time.time()
    while time.time() - t0 < secs:
        s.write(f"{throttle},{steering}\n".encode("ascii"))
        time.sleep(0.05)


try:
    send(1500, 1500, 1.5)
    send(1500, 1200, 1.5)
    send(1500, 1800, 1.5)
    send(1500, 1500, 1.0)
    send(1600, 1500, 2.0)           # wheels off the ground
    send(1500, 1500, 1.0)
    print("Test complete.")
except KeyboardInterrupt:
    pass
finally:
    for _ in range(5):
        s.write(b"1500,1500\n")
        time.sleep(0.02)
    s.close()
    print("Neutral sent, port closed.")
