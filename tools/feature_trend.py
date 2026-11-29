"""
feature_trend.py - Median of each feature per time bin from a live log.

Usage:
    python tools/feature_trend.py live_run.log --bin 15
"""
import argparse
import re
import statistics as st

NAMES = ["mean", "std", "rms", "kurt", "crest", "p2p"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--bin", type=float, default=15.0, help="bin width in seconds")
    args = ap.parse_args()

    rows = []
    for line in open(args.log, encoding="utf-8"):
        m = re.match(r"\s*([\d.]+) FEAT,(\d+),(.*)", line)
        if m:
            rows.append((float(m[1]), [float(v) for v in m[3].split(",")]))
    print("t0    " + " ".join(f"{n:>9s}" for n in NAMES))
    t = 0.0
    while rows and t < rows[-1][0]:
        seg = [f for (tt, f) in rows if t <= tt < t + args.bin]
        if seg:
            print(f"{t:5.0f} " + " ".join(f"{st.median(s[i] for s in seg):9.5f}" for i in range(6)))
        t += args.bin


if __name__ == "__main__":
    main()
