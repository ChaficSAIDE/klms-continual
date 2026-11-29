"""
capture_serial.py - Record the board's serial output with elapsed-time stamps.

Resets the board through RTS so the recording starts at boot, then writes
every line as "<seconds since start> <line>" for SECONDS seconds.

Usage:
    python tools/capture_serial.py --port COM6 --seconds 600 --out live_run.log
"""
import argparse
import time

import serial


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM6")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--seconds", type=float, default=300)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0.5)
    ser.dtr = False                     # reset the board so we capture boot
    ser.rts = True
    time.sleep(0.1)
    ser.rts = False
    t0 = time.time()
    with open(args.out, "w", encoding="utf-8") as f:
        while time.time() - t0 < args.seconds:
            line = ser.readline().decode("utf-8", "replace")
            if line:
                f.write("%7.2f %s" % (time.time() - t0, line))
                f.flush()
    ser.close()


if __name__ == "__main__":
    main()
