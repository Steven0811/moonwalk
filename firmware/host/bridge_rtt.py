"""Round-trip test of the bus bridge over USB or Wi-Fi (PING, optional CYCLE read of the 6 servos).

    python3 bridge_rtt.py --port udp:192.168.4.1            # Wi-Fi: 2000 PINGs at 100 Hz
    python3 bridge_rtt.py --port udp:192.168.4.1 --cycle    # plus a 6-servo position read per round (bus traffic)
    python3 bridge_rtt.py --port /dev/ttyACM0               # USB baseline

Writes firmware/bench/wifi_latency/<stamp>_bridge_<usb|udp>[_label]/ (rtt.csv, summary.json).
"""
import argparse
import csv
import datetime as dt
import json
import pathlib
import time

from bridge import FLAG_READ, FLAG_SYNC_READ, CMD_CYCLE, BridgeError, open_bridge

OUT = pathlib.Path(__file__).resolve().parents[1] / "bench" / "wifi_latency"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="udp:192.168.4.1")
    ap.add_argument("--n", type=int, default=2000)
    ap.add_argument("--hz", type=float, default=100.0)
    ap.add_argument("--cycle", action="store_true", help="CYCLE read of ids 1-6 instead of PING")
    ap.add_argument("--label", default="")
    a = ap.parse_args()
    br = open_bridge(a.port)
    info = br.info()
    print("bridge:", info)
    rows, fails = [], 0
    t_next = time.perf_counter()
    for i in range(a.n):
        t_next += 1.0 / a.hz
        t0 = time.perf_counter()
        try:
            if a.cycle:
                p = br.request(CMD_CYCLE, bytes([FLAG_READ | FLAG_SYNC_READ, 6, 1, 2, 3, 4, 5, 6]))
                ok = p[8]
            else:
                br.request(0x03, bytes(32))
                ok = 1
            rtt = (time.perf_counter() - t0) * 1000
        except BridgeError:
            rtt, ok = None, 0
            fails += 1
        rows.append({"i": i, "rtt_ms": None if rtt is None else round(rtt, 3), "ok": ok})
        d = t_next - time.perf_counter()
        if d > 0:
            time.sleep(d)
    r = sorted(x["rtt_ms"] for x in rows if x["rtt_ms"] is not None)
    q = lambda f: r[min(len(r) - 1, int(f * len(r)))] if r else None  # noqa: E731
    summ = {"date": dt.datetime.now().isoformat(timespec="seconds"), "port": a.port, "info": info, "n": a.n,
            "hz": a.hz, "mode": "cycle6" if a.cycle else "ping32", "failed": fails,
            "link_stats": getattr(br, "stats", None),
            "rtt_ms": {"min": q(0), "p50": q(0.5), "p90": q(0.9), "p99": q(0.99), "p999": q(0.999), "max": r[-1] if r else None},
            "late": {f">{k}ms": sum(1 for v in r if v > k) for k in (5, 10, 20, 50)}}
    link = "udp" if a.port.startswith("udp:") else "usb"
    out = OUT / f"{dt.datetime.now():%Y%m%d_%H%M%S}_bridge_{link}{'_' + a.label if a.label else ''}"
    out.mkdir(parents=True, exist_ok=True)
    with open(out / "rtt.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["i", "rtt_ms", "ok"])
        w.writeheader()
        w.writerows(rows)
    (out / "summary.json").write_text(json.dumps(summ, indent=2))
    print(json.dumps({k: summ[k] for k in ("failed", "link_stats", "rtt_ms", "late")}, indent=1))
    print("->", out)


if __name__ == "__main__":
    main()
