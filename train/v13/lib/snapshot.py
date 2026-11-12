"""v13 reads only its own snapshot (train/CLAUDE.md version rule 4). Paths are relative to the version folder.

v13 holds the cad/v4 robot r1 only (snapshot of cad/v4 at 4d4247e = 0d615a5 + tempo replan) (flat whole-sole wheel feet). The structure is chosen per process by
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
    return yaml.safe_load((SNAP / f"robot_{structure()}.yaml").read_text())


def gait() -> dict:
    return yaml.safe_load((SNAP / f"gait_{structure()}.yaml").read_text())


def usd_path(variant: str) -> str:
    if variant != "wheel":
        raise ValueError(f"v13 robots have wheel feet (variant 'wheel'), got {variant!r}")
    folders = sorted((SNAP / "usd").glob(f"*_{structure()}_*g"))
    if len(folders) != 1:
        raise FileNotFoundError(f"expected one {structure()} USD folder in {SNAP / 'usd'}, found {folders}")
    return str(next(folders[0].glob("*/*.usda")))
