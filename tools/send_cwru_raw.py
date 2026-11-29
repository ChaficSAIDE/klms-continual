"""
send_cwru_raw.py - Stream REAL CWRU bearing vibration to the ESP32-S3.

Unlike send_cwru.py (simulated feature vectors), this sends raw
accelerometer windows; the board computes the 6 features itself with
features.c, exactly as it will with the GY-91 sensor.

Data: CWRU Bearing Data Center, 12 kHz drive-end, 0 HP, 1797 rpm
      97.mat  normal baseline
      105.mat inner race fault, 0.007"
      118.mat ball fault,       0.007"
      130.mat outer race fault, 0.007" @6:00
      (download from https://engineering.case.edu/bearingdatacenter)

Packet per window: 0xA5 0x5A <label:int8> <512 x float32 little-endian>
The script waits for the board's reply line before sending the next
window, so the UART buffer never overflows.

Usage:
    python send_cwru_raw.py --port COM6
"""

import argparse
import struct
import time
from pathlib import Path

import numpy as np
import serial
from scipy.io import loadmat

WIN = 512  # must match FEAT_WINDOW_SIZE in firmware/main/features.h
DATA_DIR = Path(__file__).resolve().parent.parent / "data" / "cwru"


def load_de(file_id):
    m = loadmat(DATA_DIR / f"{file_id}.mat")
    key = next(k for k in m if k.endswith("_DE_time"))
    return np.asarray(m[key], dtype=np.float32).ravel()


def windows(sig, start, count):
    out = []
    for i in range(count):
        a = start + i * WIN
        if a + WIN > len(sig):
            raise ValueError(f"not enough samples: need {a + WIN}, have {len(sig)}")
        out.append(sig[a:a + WIN])
    return out


def windows_spread(sig, count):
    """count windows spread evenly over the whole record (overlap if needed)."""
    hop = (len(sig) - WIN) // (count - 1)
    return [sig[i * hop:i * hop + WIN] for i in range(count)]


def build_severity_stream(n=700):
    """Software-paper protocol: normal -> IR007 -> IR014 -> IR021, n windows
    each, drift at n, 2n, 3n. Files 169 (IR014) and 209 (IR021)."""
    return [
        ("normal",  windows_spread(load_de("97"), n),  0),
        ("IR007",   windows_spread(load_de("105"), n), 1),
        ("IR014",   windows_spread(load_de("169"), n), 1),
        ("IR021",   windows_spread(load_de("209"), n), 1),
    ]


def build_stream():
    normal = load_de("97")
    ir, ball, outer = load_de("105"), load_de("118"), load_de("130")
    # (name, windows, label). Normal data is split so the recurrence phase
    # uses samples the model has not seen.
    return [
        ("normal",     windows(normal, 0, 200),        0),
        ("inner race", windows(ir, 0, 150),            1),
        ("normal (recurrence)", windows(normal, 250 * WIN, 150), 0),
        ("ball",       windows(ball, 0, 150),          1),
        ("outer race", windows(outer, 0, 150),         1),
    ]


def read_reply(ser, timeout=5.0):
    """Read lines until the per-window result line (starts with 't=')."""
    lines, t_end = [], time.time() + timeout
    while time.time() < t_end:
        ln = ser.readline().decode("utf-8", errors="replace").strip()
        if not ln:
            continue
        lines.append(ln)
        if ln.startswith("t="):
            break
    return lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM6")
    ap.add_argument("--baud", default=115200, type=int)
    ap.add_argument("--warmup", default=100, type=int,
                    help="normal windows used to set the threshold")
    ap.add_argument("--protocol", choices=["types", "severity"], default="types",
                    help="types: multi-fault + recurrence; severity: IR007->IR014->IR021")
    ap.add_argument("--relearn", type=int, default=None,
                    help="re-learn run length in windows (default: firmware value; 0 = off)")
    args = ap.parse_args()

    stream = build_stream() if args.protocol == "types" else build_severity_stream()
    ser = serial.Serial(args.port, args.baud, timeout=0.5)
    time.sleep(2.5)                     # board resets when the port opens
    ser.reset_input_buffer()

    cmds = ["RESET", f"WARMUP {args.warmup}"]
    if args.relearn is not None:
        cmds.append(f"RELEARN {args.relearn}")
    for cmd in cmds:
        ser.write((cmd + "\n").encode())
        time.sleep(0.2)
        print("[ESP32]", ser.read_all().decode("utf-8", errors="replace").strip())

    t = 0
    for name, wins, label in stream:
        print(f"\n>>> PHASE: {name} (label={label}, {len(wins)} windows) starts at t={t} <<<\n")
        for w in wins:
            pkt = bytes([0xA5, 0x5A, label & 0xFF]) + struct.pack(f"<{WIN}f", *w)
            ser.write(pkt)
            for ln in read_reply(ser):
                print("[ESP32]", ln)
            t += 1

    ser.write(b"STATS\n")
    time.sleep(0.5)
    print("[ESP32]", ser.read_all().decode("utf-8", errors="replace").strip())
    ser.close()
    print("\nDone.")


if __name__ == "__main__":
    main()
