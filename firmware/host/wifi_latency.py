"""Round-trip latency of the MANGO X4 over Wi-Fi (UDP) and over USB CDC, for firmware/wifi_latency.

Sends fixed-size requests at a fixed rate (default 100 Hz, the control-loop rate), one outstanding at a time, and
records each round trip. The board appends its receive / send times (us) to every UDP reply, so its own handling
time is reported separately from the air + host-stack time.

    python3 wifi_latency.py --info                       # USB: print the board's Wi-Fi status line (IP etc.)
    python3 wifi_latency.py --host 192.168.4.1          # Wi-Fi, 2000 requests at 100 Hz, 32 bytes
    python3 wifi_latency.py --usb                        # USB CDC baseline, same pacing
    python3 wifi_latency.py --host 192.168.4.1 --size 64 --n 6000 --label after_move

Results: firmware/bench/wifi_latency/<stamp>_<link>[_label]/ (rtt.csv, summary.json); a summary is printed.
WSL2: UDP to the board leaves through Windows' NAT and the replies come back the same way; if no reply ever
arrives, run this script with Windows' own Python, or check the Windows firewall.
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import pathlib
import socket
import statistics
import struct
import time

OUT = pathlib.Path(__file__).resolve().parents[1] / "bench" / "wifi_latency"
USB_FRAME = 32


def pct(v: list[float], p: float) -> float:
    s = sorted(v)
    k = (len(s) - 1) * p / 100.0
    lo = int(k)
    hi = min(lo + 1, len(s) - 1)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def stats(v: list[float]) -> dict:
    if not v:
        return {}
    return {"n": len(v), "min": round(min(v), 3), "p50": round(pct(v, 50), 3), "p90": round(pct(v, 90), 3),
            "p99": round(pct(v, 99), 3), "p99.9": round(pct(v, 99.9), 3), "max": round(max(v), 3),
            "mean": round(statistics.fmean(v), 3), "stdev": round(statistics.pstdev(v), 3)}


def run_udp(a) -> tuple[list[dict], dict]:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(a.timeout_ms / 1000.0)
    dst = (a.host, a.port)
    pad = bytes(max(0, a.size - 12))
    rows, period, t_next = [], 1.0 / a.hz, time.perf_counter()
    for seq in range(a.n):
        while time.perf_counter() < t_next:
            pass
        t_next += period
        req = b"LT" + struct.pack("<IIH", seq, 0, a.size) + pad
        t0 = time.perf_counter_ns()
        s.sendto(req, dst)
        row = {"seq": seq, "t_s": round(t0 / 1e9, 6), "rtt_ms": None, "board_us": None}
        deadline = t0 + a.timeout_ms * 1_000_000
        while True:
            try:
                data, _ = s.recvfrom(2048)
            except socket.timeout:
                break
            t1 = time.perf_counter_ns()
            if len(data) >= 14 and data[:2] == b"LT" and struct.unpack_from("<I", data, 2)[0] == seq:
                trx, ttx = struct.unpack_from("<II", data, len(data) - 8)
                row["rtt_ms"] = round((t1 - t0) / 1e6, 4)
                row["board_us"] = (ttx - trx) & 0xFFFFFFFF
                break
            if t1 > deadline:                    # stale replies of earlier (timed-out) requests: skip them
                break
        rows.append(row)
    s.close()
    return rows, {"link": "wifi_udp", "host": a.host, "port": a.port}


def run_usb(a) -> tuple[list[dict], dict]:
    import serial                                 # pyserial (already used by servo_ui)
    sp = serial.Serial(a.port_usb, 115200, timeout=a.timeout_ms / 1000.0)
    sp.reset_input_buffer()
    rows, period, t_next = [], 1.0 / a.hz, time.perf_counter()
    for seq in range(a.n):
        while time.perf_counter() < t_next:
            pass
        t_next += period
        req = bytes([0xA5]) + struct.pack("<I", seq) + bytes(USB_FRAME - 5)
        t0 = time.perf_counter_ns()
        sp.write(req)
        data = sp.read(USB_FRAME)
        t1 = time.perf_counter_ns()
        ok = len(data) == USB_FRAME and data[0] == 0xA5 and struct.unpack_from("<I", data, 1)[0] == seq
        rows.append({"seq": seq, "t_s": round(t0 / 1e9, 6), "rtt_ms": round((t1 - t0) / 1e6, 4) if ok else None,
                     "board_us": None})
        if not ok:
            sp.reset_input_buffer()
    sp.close()
    return rows, {"link": "usb_cdc", "port": a.port_usb}


def info(a) -> None:
    import serial
    sp = serial.Serial(a.port_usb, 115200, timeout=1.0)
    sp.reset_input_buffer()
    sp.write(b"info\n")
    print(sp.readline().decode(errors="replace").strip() or "(no reply: is firmware/wifi_latency flashed?)")
    sp.close()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", help="board IP (Wi-Fi test); see --info")
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--usb", action="store_true", help="USB CDC baseline instead of Wi-Fi")
    ap.add_argument("--port-usb", default="/dev/ttyACM0")
    ap.add_argument("--info", action="store_true", help="print the board's status line over USB and exit")
    ap.add_argument("--n", type=int, default=2000)
    ap.add_argument("--hz", type=float, default=100.0)
    ap.add_argument("--size", type=int, default=32, help="UDP request bytes (reply = size + 8)")
    ap.add_argument("--timeout-ms", type=float, default=100.0)
    ap.add_argument("--label", default="")
    a = ap.parse_args()
    if a.info:
        info(a)
        return
    if not a.usb and not a.host:
        ap.error("give --host <board IP> (or --usb, or --info to read the IP)")
    a.size = max(14, min(512, a.size))
    rows, meta = run_usb(a) if a.usb else run_udp(a)
    rtt = [r["rtt_ms"] for r in rows if r["rtt_ms"] is not None]
    brd = [r["board_us"] / 1000.0 for r in rows if r["board_us"] is not None]
    lost = sum(r["rtt_ms"] is None for r in rows)
    late = {f">{t}ms": sum(1 for v in rtt if v > t) for t in (5, 10, 20, 50)}
    summ = {"date": dt.datetime.now().isoformat(timespec="seconds"), **meta,
            "conditions": {"n": a.n, "rate_hz": a.hz, "request_bytes": a.size if not a.usb else USB_FRAME,
                           "timeout_ms": a.timeout_ms, "one outstanding request at a time": True,
                           "host": "WSL2 (perf_counter_ns)", "label": a.label},
            "lost": lost, "lost_pct": round(100.0 * lost / len(rows), 3), "late_counts": late,
            "rtt_ms": stats(rtt), "board_handling_ms": stats(brd)}
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    out = OUT / f"{stamp}_{meta['link']}{'_' + a.label if a.label else ''}"
    out.mkdir(parents=True, exist_ok=True)
    with open(out / "rtt.csv", "w") as f:
        f.write("seq,t_s,rtt_ms,board_us\n")
        for r in rows:
            f.write(f"{r['seq']},{r['t_s']},{'' if r['rtt_ms'] is None else r['rtt_ms']},"
                    f"{'' if r['board_us'] is None else r['board_us']}\n")
    (out / "summary.json").write_text(json.dumps(summ, indent=2))
    R = summ["rtt_ms"]
    print(f"{meta['link']}: {len(rows)} requests at {a.hz:g} Hz, lost {lost} ({summ['lost_pct']} %)")
    if R:
        print(f"  RTT ms: min {R['min']}  p50 {R['p50']}  p90 {R['p90']}  p99 {R['p99']}  p99.9 {R['p99.9']}  "
              f"max {R['max']}  (late {late})")
    if summ["board_handling_ms"]:
        print(f"  board handling ms: p50 {summ['board_handling_ms']['p50']}  max {summ['board_handling_ms']['max']}")
    print(f"  -> {out}")


if __name__ == "__main__":
    main()
