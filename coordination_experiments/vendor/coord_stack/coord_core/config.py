"""Shared parameters, loaded from config/params.yaml.

`load_params(path, overrides)` returns a frozen `Params`. Overrides use dotted keys
(`{"network.tau_max": 0.3}`) or nested dicts (`{"network": {"tau_max": 0.3}}`).
Unknown keys raise `KeyError`, so a typo in a sweep grid cannot silently do nothing.
"""

from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

import yaml

DEFAULT_PATH = Path(__file__).resolve().parent.parent / "config" / "params.yaml"


@dataclass(frozen=True)
class Rates:
    control_rate_hz: float
    state_rate_hz: float
    odom_timeout_s: float = 0.3


DRIVES = ("mecanum", "ackermann")


@dataclass(frozen=True)
class Vehicle:
    drive: str            # one of DRIVES; picks the hardware adapter and the Stage 2 model
    wheelbase: float
    radius: float
    v_max: float
    a_max: float          # nominal acceleration limit this car commands
    a_brake: float        # braking deceleration this car can always count on
    a_bound: float        # largest |accel| the vehicle can physically produce (hard stops);
                          # advertised to peers for r(tau)
    t_act: float


@dataclass(frozen=True)
class Cbf:
    d_min: float
    alpha: float
    backend: str = "legacy"
    transfer_eps: float = 0.02


@dataclass(frozen=True)
class Network:
    tau_max: float
    clock_eps: float
    dead_reckon: bool


@dataclass(frozen=True)
class Lock:
    approach_horizon: float
    request_period: float
    lease_slack: float
    fail_safe_on_unknown: bool


@dataclass(frozen=True)
class Params:
    rates: Rates
    vehicle: Vehicle
    cbf: Cbf
    network: Network
    lock: Lock

    @property
    def dt(self) -> float:
        return 1.0 / self.rates.control_rate_hz

    @property
    def d_min(self) -> float:
        return self.cbf.d_min


SECTIONS = {"rates": Rates, "vehicle": Vehicle, "cbf": Cbf, "network": Network, "lock": Lock}


def _flatten(overrides: Mapping[str, Any]) -> dict[tuple[str, str], Any]:
    flat: dict[tuple[str, str], Any] = {}
    for key, value in overrides.items():
        if isinstance(value, Mapping):
            for sub, sub_value in value.items():
                flat[(key, sub)] = sub_value
        else:
            section, _, field = key.partition(".")
            if not field:
                raise KeyError(f"override key {key!r} must be 'section.field'")
            flat[(section, field)] = value
    return flat


def load_params(path: str | Path | None = None,
                overrides: Mapping[str, Any] | None = None) -> Params:
    with open(path or DEFAULT_PATH) as f:
        raw = yaml.safe_load(f)

    for (section, field), value in _flatten(overrides or {}).items():
        if section not in SECTIONS:
            raise KeyError(f"unknown parameter section {section!r}")
        if field not in {f.name for f in dataclasses.fields(SECTIONS[section])}:
            raise KeyError(f"unknown parameter {section}.{field}")
        raw[section][field] = value

    sections = {}
    for name, cls in SECTIONS.items():
        values = raw.get(name, {})
        known = {f.name for f in dataclasses.fields(cls)}
        extra = set(values) - known
        if extra:
            raise KeyError(f"unknown parameter(s) in {name}: {sorted(extra)}")
        sections[name] = cls(**values)
    if sections["vehicle"].drive not in DRIVES:
        raise ValueError(f"vehicle.drive must be one of {DRIVES}, "
                         f"got {sections['vehicle'].drive!r}")
    if sections["cbf"].backend not in ("legacy", "lane_qp"):
        raise ValueError("cbf.backend must be 'legacy' or 'lane_qp'")
    if not 0 <= sections["cbf"].transfer_eps < float("inf"):
        raise ValueError("cbf.transfer_eps must be finite and nonnegative")
    timeout = sections["rates"].odom_timeout_s
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("rates.odom_timeout_s must be finite and positive")
    return Params(**sections)
