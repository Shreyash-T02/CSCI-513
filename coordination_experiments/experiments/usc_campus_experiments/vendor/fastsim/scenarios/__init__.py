"""Scenario files and their loader.

A scenario lists paths (polylines), regions (axis-aligned boxes; each becomes an
[s_enter, s_exit] interval on every path that crosses it) and cars (path, initial
arc length and speed, desired speed). The same files drive fastsim and Isaac.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path as FsPath

import yaml

from coord_core.lock.regions import Region
from fastsim.dynamics import Path

SCENARIO_DIR = FsPath(__file__).resolve().parent


@dataclass(frozen=True)
class CarSpec:
    id: int
    path: int
    s0: float
    v0: float
    v_des: float


@dataclass(frozen=True)
class Scenario:
    name: str
    duration: float
    paths: dict[int, Path]
    regions: list[Region]
    cars: list[CarSpec]
    boxes: dict[int, tuple[float, float, float, float]]


def load_scenario(name_or_path: str) -> Scenario:
    path = FsPath(name_or_path)
    if not path.suffix:
        path = SCENARIO_DIR / f"{name_or_path}.yaml"
    with open(path) as f:
        raw = yaml.safe_load(f)

    paths = {p["id"]: Path(p["id"], [tuple(xy) for xy in p["points"]]) for p in raw["paths"]}
    regions, boxes = [], {}
    for r in raw["regions"]:
        box = tuple(r["box"])
        intervals = {}
        for pid, p in paths.items():
            iv = p.interval_in_box(box)
            if iv is not None:
                intervals[pid] = iv
        regions.append(Region(r["id"], intervals, r.get("stop_offset", 0.3)))
        boxes[r["id"]] = box
    cars = [CarSpec(c["id"], c["path"], float(c["s0"]), float(c.get("v0", 0.0)),
                    float(c["v_des"])) for c in raw["cars"]]
    return Scenario(raw["name"], float(raw["duration"]), paths, regions, cars, boxes)
