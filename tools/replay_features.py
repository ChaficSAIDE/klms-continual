"""Replay FEAT lines from a live-sensor log through the board in serial mode.

Usage: python tools/replay_features.py LOG --port COM6 --relearn 117
         [--offset 70 --faults 150-270,390-510]
Labels: 1 inside the fault intervals (seconds on the user's timeline,
shifted by --offset to log time), else 0. The board's own output is saved
next to the log as <log>_replay.log.
"""
import argparse, re, time, serial

ap = argparse.ArgumentParser()
ap.add_argument("log")
ap.add_argument("--port", default="COM6")
ap.add_argument("--warmup", type=int, default=100)
ap.add_argument("--relearn", type=int, default=117)
ap.add_argument("--offset", type=float, default=0.0)
ap.add_argument("--faults", default="")
args = ap.parse_args()

faults = []
for part in filter(None, args.faults.split(",")):
    a, b = part.split("-")
    faults.append((float(a) + args.offset, float(b) + args.offset))

rows = []
for line in open(args.log, encoding="utf-8"):
    m = re.match(r"\s*([\d.]+) FEAT,\d+,(.*)", line)
    if m:
        t = float(m[1])
        lab = int(any(a <= t < b for a, b in faults))
        rows.append(f"{m[2].strip()},{lab}")

ser = serial.Serial(args.port, 115200, timeout=0.2)
time.sleep(2.5)
ser.reset_input_buffer()
out_path = args.log.replace(".log", "_replay.log")
with open(out_path, "w", encoding="utf-8") as out:
    def drain():
        while True:
            l = ser.readline()
            if not l:
                return
            out.write(l.decode("utf-8", "replace"))
    for cmd in ("RESET", f"WARMUP {args.warmup}", f"RELEARN {args.relearn}"):
        ser.write((cmd + "\n").encode()); time.sleep(0.2); drain()
    for r in rows:
        ser.write((r + "\n").encode())
        time.sleep(0.02)
        drain()
    ser.write(b"STATS\n"); time.sleep(0.5); drain()
print("sent", len(rows), "windows ->", out_path)
