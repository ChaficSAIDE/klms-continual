"""
summarize_cwru.py - Per-phase accuracy, F1 and timing from a CWRU replay log
(output of send_cwru_raw.py redirected to a file).

Usage:
    python tools/send_cwru_raw.py --port COM6 --protocol severity --relearn 4160 > severity.log
    python tools/summarize_cwru.py severity.log --phases normal:700,IR007:700,IR014:700,IR021:700
"""
import argparse
import re
import statistics as st

LINE = re.compile(r"t=\s*(\d+) \| dict=\s*(\d+) \(c=(\d+) b=(\d+)\) \| drift=(\d+) \| "
                  r"res=([\d.]+) \| pred=(\d) truth=(\d)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--phases", default="normal:200,inner race:150,normal (recurrence):150,ball:150,outer race:150",
                    help="name:windows list in stream order (default: fault-type protocol)")
    args = ap.parse_args()

    rows, feat_us, model_us = [], [], []
    for line in open(args.log, encoding="utf-8", errors="replace"):
        m = LINE.search(line)
        if m:
            rows.append(dict(t=int(m[1]), d=int(m[2]), c=int(m[3]), b=int(m[4]), drift=int(m[5]),
                             res=float(m[6]), p=int(m[7]), y=int(m[8])))
        m = re.search(r"us feat=(\d+) model=(\d+)", line)
        if m:
            feat_us.append(int(m[1]))
            model_us.append(int(m[2]))
        if "THRESHOLD" in line or "RELEARN" in line or "STATS" in line:
            print(line.strip())

    start = 0
    for item in args.phases.split(","):
        name, n = item.rsplit(":", 1)
        r = [x for x in rows if start <= x["t"] < start + int(n)]
        start += int(n)
        if r:
            ok = sum(x["p"] == x["y"] for x in r)
            print(f"{name:20s} {ok}/{len(r)}  residual median {st.median(x['res'] for x in r):.2f} "
                  f"min {min(x['res'] for x in r):.2f} max {max(x['res'] for x in r):.2f}")
    tp = sum(x["p"] and x["y"] for x in rows)
    fp = sum(x["p"] and not x["y"] for x in rows)
    fn = sum((not x["p"]) and x["y"] for x in rows)
    if tp + fp + fn:
        print(f"TP {tp} FP {fp} FN {fn} F1 {2 * tp / (2 * tp + fp + fn):.4f}")
    if rows:
        print("final:", rows[-1])
    if feat_us:
        print(f"features {st.mean(feat_us):.1f} us mean ({max(feat_us)} max); "
              f"model {st.mean(model_us):.1f} us mean ({max(model_us)} max)")


if __name__ == "__main__":
    main()
