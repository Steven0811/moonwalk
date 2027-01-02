"""v21: the gate of the 8 s package (README 15:25 / 15:30), new against delivered controller on the same robots.
    python3 tools/gate_8s.py runs/opt/d1_T8/hard/eval.npz runs/opt/c1_T8/hard_refit/eval.npz"""
import sys
import numpy as np
N = ["1 L down", "2 R up", "3 L slide", "1 R down", "2 L up", "3 R slide"]
def read(p):
    d = np.load(p); S = d["p2p"].shape[0]; R = d["p2p"].shape[2]; fell = d["fell_at"][0]
    ok = np.arange(S)[:, None] < np.floor(fell)[None]
    med = lambda x: [float(np.median(x[k::6][ok[k::6]])) for k in range(6)]
    lean = d["trace"][:, :R, 0]; n = len(lean) // S
    rate = np.stack([np.sqrt((np.gradient(lean[k * n:(k + 1) * n], 0.02, axis=0) ** 2).mean(0)) for k in range(S)])
    walked = fell >= S
    at = [N[int(x) % 6] for x in fell if x < S]
    return {"walked": int(walked.sum()), "pass": int((walked & (d["dev"][:, 0] < 3).all(0)).sum()), "R": R, "falls": {a: at.count(a) for a in set(at)},
            "roll": med(d["roll"][:, 0]), "acc": [1e3 * v for v in med(d["acc"][:, 0])], "rate": med(rate), "p2p": med(d["p2p"][:, 0]), "dist": float(np.median(d["dist"][0][walked])) / (S // 6)}
a, b = read(sys.argv[1]), read(sys.argv[2])
for n, r in (("new", a), ("delivered", b)):
    print(f"{n}: walked {r['walked']}/{r['R']}, sessions pass {r['pass']}/{r['R']}, falls {r['falls']}, {r['dist']:.0f} mm/cycle")
    for k in ("p2p", "roll", "rate", "acc"): print(f"   {k:5s}", dict(zip(N, np.round(r[k], 1).tolist())))
g = [("a", "delivered controller falls in 2 L up", b["falls"].get("2 L up", 0) >= 0.15 * b["R"]), ("b", ">= 90 % sessions pass", a["pass"] >= 0.9 * a["R"]),
     ("c", "roll change 2 R up <= 1.5 (delivered >= 1.5)", a["roll"][1] <= 1.5 <= b["roll"][1]),
     ("d", "3 L slide rate rms AND acc below delivered", a["rate"][2] < b["rate"][2] and a["acc"][2] < b["acc"][2])]
for k, t, v in g: print(f"({k}) {t}: {'PASS' if v else 'FAIL'}")
print("GATE", "PASS" if all(v for *_, v in g) else "FAIL")
