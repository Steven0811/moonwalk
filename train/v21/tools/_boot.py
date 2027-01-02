"""Common start-up for v1 tools: argument parsing with the Isaac Lab launcher, PhysX backend, v1 on sys.path."""
import argparse
import sys
from pathlib import Path

VDIR = Path(__file__).resolve().parents[1]
if str(VDIR) not in sys.path:
    sys.path.insert(0, str(VDIR))           # only this version's folder (version rule 3)

STRUCTURES = ("r1",)


def _structure_from_argv() -> str | None:
    """v8: --structure, else the structure recorded in the run config of --checkpoint / --resume."""
    import json
    import os
    av = sys.argv
    for i, x in enumerate(av[:-1]):
        if x == "--structure":
            return av[i + 1]
    for i, x in enumerate(av[:-1]):
        if x in ("--checkpoint", "--resume"):
            cfg = Path(av[i + 1]).parent / "config.json"
            if cfg.exists():
                return json.loads(cfg.read_text()).get("structure")
    return os.environ.get("MOONWALK_STRUCTURE")


def _set_structure():
    import os
    s = _structure_from_argv()
    if s is not None:
        os.environ["MOONWALK_STRUCTURE"] = s


_set_structure()                            # before any lib/ import (lib/snapshot.py reads it)


def _set_servo_model():
    """v18: --servo-model v17 selects the v17 servo model (lib/snapshot.py reads MOONWALK_SERVO_MODEL)."""
    import os
    av = sys.argv
    for i, x in enumerate(av[:-1]):
        if x == "--servo-model":
            os.environ["MOONWALK_SERVO_MODEL"] = av[i + 1]
    os.environ.setdefault("MOONWALK_STRUCTURE", "r1")      # v18 has one structure


_set_servo_model()


def parser(desc: str) -> argparse.ArgumentParser:
    from isaaclab.app import add_launcher_args
    p = argparse.ArgumentParser(description=desc)
    p.add_argument("--variant", default="wheel", choices=["wheel"])
    p.add_argument("--servo-model", default="v18", choices=["v18", "v17"],
                   help="v18: bench-fitted servo model (snapshot/servo_measured.yaml); v17: the v17 model")
    p.add_argument("--structure", default=None, choices=STRUCTURES,
                   help="v10: cad/v4 robot (default: the run config of --checkpoint / --resume)")
    add_launcher_args(p)
    return p


def finish_args(p):
    a = p.parse_args()
    a.physics = "isaacsim_physx"            # explicit backend (train/CLAUDE.md runtime rules)
    return a
