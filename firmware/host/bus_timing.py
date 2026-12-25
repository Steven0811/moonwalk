"""Step 2 (HANDOFF.md): bus timing — can the host run the 100 Hz loop through firmware/bus_bridge?

Measures, N repetitions each, at 1 Mbps:
  usb_ping      USB round trip only (no bus traffic)                      -> baseline of the link
  a_sync_write  one SYNC WRITE of 6 goal positions                         (HANDOFF item a)
  b_single_read position + speed of all 6 by 6 single READs               (item b)
  b_sync_read   the same with one SYNC READ, if the servos support it      (item b)
  c_full        write + read back to back                                  (item c, IMU not included yet)
  c_paced       the same, paced at 100 Hz (10 ms period) as the real loop would run

  b_status      SYNC READ of the full status block (registers 40-70: position, speed, load, voltage, temperature,
                current) — what steps 4/5 log every tick                                     (item b, logging)
  c_full_status SYNC WRITE + SYNC READ of the status block, two bridge transactions per tick, paced at 100 Hz

--pose stand (after step 1): the goals are the standing pose of handoff/data/params.json converted with
calibration.yaml, and the run is refused unless every joint is already within 2 deg of it (robot holding the
standing pose, torque on), so nothing jumps.

Every repetition records the host round trip (time.perf_counter around request/reply) and the bridge's own
on-board bus times (micros()). Safety: the goals written are the servos' present positions read at the start,
so nothing moves; torque state is read before and after and restored if the writes changed it.

Usage: python3 bus_timing.py [--port /dev/ttyACM0] [--n 1000] [--pose present|stand]
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import pathlib
import platform
import time

import math

import yaml

from bridge import Bridge, INST_WRITE, servo_packet

FIRMWARE = pathlib.Path(__file__).resolve().parents[1]
DEG = 360 / 4096

REG_RETURN_DELAY, REG_TORQUE, REG_VOLTAGE, REG_TEMP, REG_POS = 7, 40, 62, 63, 56


def stats(xs: list[float]) -> dict:
    s = sorted(xs)
    n = len(s)
    if n == 0:
        return {"n": 0}
    pct = lambda q: s[min(n - 1, int(round(q * (n - 1))))]
    return {"n": n, "mean": sum(s) / n, "p50": pct(0.5), "p99": pct(0.99), "max": s[-1], "min": s[0]}


def fmt(st: dict) -> str:
    if not st.get("n"):
        return "n/a"
    return f"mean {st['mean']:.3f}  p50 {st['p50']:.3f}  p99 {st['p99']:.3f}  max {st['max']:.3f}  (n={st['n']})"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--n", type=int, default=1000)
    ap.add_argument("--ids", default="1,2,3,4,5,6")
    ap.add_argument("--pose", choices=["present", "stand"], default="present",
                    help="goals = present positions (default) or the calibrated standing pose")
    ap.add_argument("--out", default=str(pathlib.Path(__file__).resolve().parents[1] / "bench" / "bus_timing"))
    args = ap.parse_args()
    ids = [int(x) for x in args.ids.split(",")]
    N = args.n

    br = Bridge(args.port)
    info = br.info()
    print(f"bridge: {info}")

    # --- state before ---
    before = {}
    for sid in ids:
        rd = br.read_reg(sid, REG_RETURN_DELAY, 1)
        tq = br.read_reg(sid, REG_TORQUE, 1)
        vt = br.read_reg(sid, REG_VOLTAGE, 2)
        ps = br.read_reg(sid, REG_POS, 2)
        if None in (rd, tq, vt, ps):
            raise SystemExit(f"servo {sid} does not answer; stop")
        before[sid] = {"return_delay_reg": rd[0], "torque": tq[0], "voltage_V": vt[0] / 10, "temp_C": vt[1],
                       "pos": ps[0] | (ps[1] << 8)}
    print("before:", json.dumps(before))
    goals = [before[s]["pos"] for s in ids]
    calib = None
    if args.pose == "stand":
        cal = yaml.safe_load((FIRMWARE / "calibration.yaml").read_text())["joints"]
        prm = json.loads((FIRMWARE / "handoff" / "data" / "params.json").read_text())
        stand = {n: math.degrees(q) for n, q in zip(prm["joint_order"], prm["q_stand_rad"])}
        by_id = {v["id"]: (n, v) for n, v in cal.items()}
        goals, calib = [], {}
        for sid in ids:
            n, v = by_id[sid]
            g = round(v["raw_zero"] + v["sign"] * stand[n] / DEG)
            off = abs(before[sid]["pos"] - g) * DEG
            if not before[sid]["torque"] or off > 2.0:
                raise SystemExit(f"{n} (ID {sid}): torque {before[sid]['torque']}, {off:.2f} deg from the standing "
                                 "pose — move the robot to the standing pose with torque on first; nothing written")
            goals.append(g)
            calib[sid] = {"joint": n, "raw_zero": v["raw_zero"], "sign": v["sign"], "goal_deg": round(stand[n], 2),
                          "goal_counts": g, "start_offset_deg": round(off, 2)}
        print("standing-pose goals:", json.dumps(calib))

    def status_read():
        per = 6 + 31
        pkt = servo_packet(0xFE, 0x82, bytes([40, 31]) + bytes(ids))
        ok, _, rx = br.raw(pkt, expect=per * len(ids), timeout_ms=8)
        return {"raw": True, "n_ok": len(rx) // per}

    def sync_write_raw():
        par = bytes([42, 2])
        for sid, g in zip(ids, goals):
            par += bytes([sid, g & 0xFF, (g >> 8) & 0x7F])
        br.raw(servo_packet(0xFE, 0x83, par), expect=0)

    def write_then_status():
        sync_write_raw()
        return status_read()

    rows: dict[str, list[dict]] = {}

    def run(name: str, fn, n=N, period=None):
        out = []
        t_next = time.perf_counter()
        for i in range(n):
            if period:
                t_next += period
            t0 = time.perf_counter()
            r = fn()
            t1 = time.perf_counter()
            row = {"i": i, "t_host_ms": (t1 - t0) * 1e3, "t_start_s": t0}
            if isinstance(r, dict) and r.get("raw"):  # raw transactions: no on-board timing
                row["n_ok"] = r["n_ok"]
            elif isinstance(r, dict):
                row.update({"t_write_ms": r["t_write_us"] / 1e3, "t_read_ms": r["t_read_us"] / 1e3,
                            "n_ok": r["n_ok"]})
                for k, sid in enumerate(ids):
                    row[f"pos_{sid}"] = r["pos"][k]
            out.append(row)
            if period:
                while time.perf_counter() < t_next:
                    pass
        rows[name] = out
        return out

    run("usb_ping", lambda: br.ping())
    run("a_sync_write", lambda: br.cycle(ids, goals=goals, read=False))
    run("b_single_read", lambda: br.cycle(ids, read=True))
    probe = br.cycle(ids, read=True, sync_read=True)
    sync_ok = probe["n_ok"] == len(ids)
    print(f"SYNC READ probe: {probe['n_ok']}/{len(ids)} answered")
    if sync_ok:
        run("b_sync_read", lambda: br.cycle(ids, read=True, sync_read=True))
    run("b_status", status_read)
    run("c_full", lambda: br.cycle(ids, goals=goals, read=True, sync_read=sync_ok))
    run("c_paced", lambda: br.cycle(ids, goals=goals, read=True, sync_read=sync_ok), period=0.010)
    run("c_full_status", write_then_status, period=0.010)

    # --- state after; restore torque if the writes switched it on ---
    after = {}
    for sid in ids:
        tq = br.read_reg(sid, REG_TORQUE, 1)
        vt = br.read_reg(sid, REG_VOLTAGE, 2)
        after[sid] = {"torque": tq[0] if tq else None, "voltage_V": vt[0] / 10 if vt else None,
                      "temp_C": vt[1] if vt else None}
        if tq and tq[0] != before[sid]["torque"]:
            br.raw(servo_packet(sid, INST_WRITE, bytes([REG_TORQUE, before[sid]["torque"]])), expect=6)
            after[sid]["torque_restored_to"] = before[sid]["torque"]
    print("after:", json.dumps(after))
    br.close()

    # --- summary ---
    summary = {}
    for name, rs in rows.items():
        summary[name] = {"host_ms": stats([r["t_host_ms"] for r in rs])}
        if "n_ok" in rs[0] and name != "a_sync_write":
            summary[name]["read_failures"] = sum(1 for r in rs if r["n_ok"] < len(ids))
        if "t_write_ms" in rs[0]:
            summary[name]["board_write_ms"] = stats([r["t_write_ms"] for r in rs])
            summary[name]["board_read_ms"] = stats([r["t_read_ms"] for r in rs])
    for name in ("c_paced", "c_full_status"):
        paced = rows[name]
        periods = [(b["t_start_s"] - a["t_start_s"]) * 1e3 for a, b in zip(paced, paced[1:])]
        summary[name]["period_ms"] = stats(periods)
    moved = 0
    for name in ("b_single_read", "c_full", "c_paced"):
        for r in rows[name]:
            for k, sid in enumerate(ids):
                p = r.get(f"pos_{sid}")
                if p is not None:
                    moved = max(moved, abs(p - goals[k]))
    summary["max_abs_pos_minus_goal_counts"] = moved

    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    outdir = pathlib.Path(args.out) / stamp
    outdir.mkdir(parents=True, exist_ok=True)
    for name, rs in rows.items():
        with open(outdir / f"{name}.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rs[0].keys()))
            w.writeheader()
            w.writerows(rs)
    meta = {"date": stamp, "host": platform.platform(), "python": platform.python_version(),
            "link": "USB CDC to MANGO X4-RP2350B (firmware/bus_bridge), UART1 1 Mbps half duplex",
            "port": args.port, "ids": ids, "n": N, "bridge": info, "sync_read_supported": sync_ok,
            "imu": "not connected, not included", "pose": args.pose, "stand_goals": calib,
            "before": before, "after": after, "summary": summary}
    (outdir / "summary.json").write_text(json.dumps(meta, indent=2))

    for name, s in summary.items():
        if not isinstance(s, dict):
            continue
        print(f"\n{name}")
        for k, v in s.items():
            print(f"  {k:15s} {fmt(v) if isinstance(v, dict) else v}")
    print(f"\nmax |position - goal| during reads: {moved} counts = {moved * DEG:.2f} deg")
    print(f"saved to {outdir}")


if __name__ == "__main__":
    main()
