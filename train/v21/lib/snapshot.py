"""v18 reads only its own snapshot (train/CLAUDE.md version rule 4). Paths are relative to the version folder.

v18 holds the cad/v7 robot r1 only (flat whole-sole wheel feet), with the measured mass of the robot as built
(tools/make_snapshot.py mass override). The structure is chosen per process by
the environment variable MOONWALK_STRUCTURE, which tools/_boot.py sets from --structure (or from the run config of
--checkpoint / --resume) before anything in lib/ is imported. Each structure has its own robot_<s>.yaml / gait_<s>.yaml
(tools/make_snapshot.py: cad/v3 in the v1-v8 layout, foot variant named "wheel") and USD folder.
"""
from __future__ import annotations

import os
from pathlib import Path

import yaml

VDIR = Path(__file__).resolve().parents[1]
SNAP = VDIR / "snapshot"
RUNS = VDIR / "runs"
STRUCTURES = ("r1",)


def structure() -> str:
    s = os.environ.get("MOONWALK_STRUCTURE")
    if s not in STRUCTURES:
        raise RuntimeError(f"MOONWALK_STRUCTURE={s!r}: pass --structure {{{','.join(STRUCTURES)}}} to the tool")
    return s


def robot() -> dict:
    """robot_<s>.yaml; v18: plus `servo_measured` from snapshot/servo_measured.yaml (bench-fitted servo model,
    train-side) unless MOONWALK_SERVO_MODEL=v17 (the v17 servo model, for comparisons)."""
    r = yaml.safe_load((SNAP / f"robot_{structure()}.yaml").read_text())
    if os.environ.get("MOONWALK_SERVO_MODEL", "v18") != "v17" and (SNAP / "servo_measured.yaml").exists():
        r["servo_measured"] = yaml.safe_load((SNAP / "servo_measured.yaml").read_text())
    # v18 toe-gait search: ankle play / dead band overrides (e.g. an ankle preload spring that takes up the play)
    sm = r.get("servo_measured")
    if sm is not None and os.environ.get("MOONWALK_ANKLE_PLAY_DEG") is not None:
        sm["play_after_encoder_deg"] = {"ankle_pitch": float(os.environ["MOONWALK_ANKLE_PLAY_DEG"])}
    if sm is not None and os.environ.get("MOONWALK_ANKLE_BAND_HALF_DEG") is not None:
        v = float(os.environ["MOONWALK_ANKLE_BAND_HALF_DEG"])
        sm["stop_short_half_deg"] = {k: (v if k.endswith("ankle_pitch") else x) for k, x in sm["stop_short_half_deg"].items()}
    from .foot_variant import apply           # v18 foot sweep: MOONWALK_FOOT (unset = no change)
    return apply(r)


def gait() -> dict:
    return yaml.safe_load((SNAP / f"gait_{structure()}.yaml").read_text())


def usd_path(variant: str) -> str:
    if variant != "wheel":
        raise ValueError(f"v18 robots have wheel feet (variant 'wheel'), got {variant!r}")
    from .foot_variant import active, usd_path as foot_usd
    if active():
        return foot_usd(active())
    pad = os.environ.get("MOONWALK_PAD")       # v21: toe pads moved per foot (tools/make_pad_usd.py), name of the variant
    if pad:
        f = RUNS / "pad_usd" / pad / "moonwalk_mini_r1" / "moonwalk_mini_r1.usda"
        if not f.exists():
            raise FileNotFoundError(f"{f}: run tools/make_pad_usd.py first")
        return str(f)
    folders = sorted((SNAP / "usd").glob(f"*_{structure()}_*g"))
    if len(folders) != 1:
        raise FileNotFoundError(f"expected one {structure()} USD folder in {SNAP / 'usd'}, found {folders}")
    return str(next(folders[0].glob("*/*.usda")))
