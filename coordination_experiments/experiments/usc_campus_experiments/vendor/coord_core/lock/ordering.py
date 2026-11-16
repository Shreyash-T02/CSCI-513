"""The ordering rule every car computes locally (ARCHITECTURE.md §4.3)."""

from __future__ import annotations


def priority(eta_enter: float, car_id: int) -> tuple[float, int]:
    """Lower tuple goes first: FIFO by the ETA frozen at the epoch's first REQUEST."""
    return (eta_enter, car_id)
