"""
summarize_live.py - Score a live-sensor log recorded with capture_serial.py.

Phases are given on the operator's timeline (seconds) as alternating
normal/fault boundaries; --offset shifts them to log time (use it when the
recording started before the operator's clock).

Usage:
    python tools/summarize_live.py live_run.log --faults 120-165,225-270 --offset 69
"""
import argparse
import re
import statistics as st

LINE = re.compile(
    r"\s*([\d.]+) w=\s*(\d+) \| dict=\s*(\d+) \(c=(\d+) b=(\d+)\) \| drift=(\d+) \| "
    r"res=([\d.]+) \| (\w+)\s*\| alarms=(\d+) \| us feat=(\d+) model=(\d+) \| lost=(\d+)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--faults", default="", help="fault intervals, e.g. 120-165,225-270")
    ap.add_argument("--offset", type=float, default=0.0)
    args = ap.parse_args()

    rows = []
    for line in open(args.log, encoding="utf-8"):
        if "SELFTEST" in line or "SENSOR]" in line or "THRESHOLD" in line or "RELEARN" in line:
            print(line.rstrip())
        m = LINE.match(line)
        if m:
            rows.append(dict(t=float(m[1]), w=int(m[2]), d=int(m[3]), c=int(m[4]), b=int(m[5]),
                             drift=int(m[6]), res=float(m[7]), st=m[8], feat=int(m[10]),
                             model=int(m[11]), lost=int(m[12])))
    if not rows:
        raise SystemExit("no window lines found")

    edges = [0.0]
    for part in filter(None, args.faults.split(",")):
        a, b = part.split("-")
        edges += [float(a) + args.offset, float(b) + args.offset]
    edges.append(float("inf"))
    for i in range(len(edges) - 1):
        name = "fault " if i % 2 else "normal"
        r = [x for x in rows if edges[i] <= x["t"] < edges[i + 1] and x["st"] not in ("WARMUP", "ADAPT")]
        if not r:
            continue
        f = sum(x["st"] == "FAULT" for x in r)
        print(f"{name} {edges[i]:7.1f}-{edges[i + 1]:7.1f} s: flagged {f}/{len(r)} "
              f"({100 * f / len(r):5.1f}%), residual median {st.median(x['res'] for x in r):.3f}")

    prev = None
    for x in rows:
        if x["st"] != prev:
            print(f"t={x['t']:7.1f} w={x['w']:5d} -> {x['st']:6s} res={x['res']:.3f} "
                  f"dict={x['d']} (c={x['c']} b={x['b']}) drift={x['drift']}")
            prev = x["st"]
    feat = [x["feat"] for x in rows]
    model = [x["model"] for x in rows if x["st"] != "WARMUP"]
    print(f"features: {st.mean(feat):.1f} us mean, {max(feat)} us max; "
          f"model: {st.mean(model):.1f} us mean, {max(model)} us max; lost samples: {rows[-1]['lost']}")


if __name__ == "__main__":
    main()
