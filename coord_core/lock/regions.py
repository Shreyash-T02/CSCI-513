"""Region geometry along each path (SCENARIO_SIM.md §A.3).

A region is an interval [s_enter, s_exit] on every path that crosses it. A car's
footprint is a circle of `radius` around its point at arc length s, so it occupies
[s - radius, s + radius].
"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass(frozen=True)
class Region:
    id: int
    intervals: dict[int, tuple[float, float]] = field(hash=False)
    stop_offset: float = 0.3

    def crosses(self, path_id: int) -> bool:
        return path_id in self.intervals

    def s_enter(self, path_id: int) -> float:
        return self.intervals[path_id][0]

    def s_exit(self, path_id: int) -> float:
        return self.intervals[path_id][1]

    def s_stop(self, path_id: int) -> float:
        """Where the car's point must stop so its front stays out of the region."""
        return self.s_enter(path_id) - self.stop_offset

    def in_approach(self, path_id: int, s: float, horizon: float) -> bool:
        """Within `horizon` of the stop line and not yet at the region."""
        if not self.crosses(path_id):
            return False
        return self.s_stop(path_id) - horizon <= s < self.s_enter(path_id)

    def inside(self, path_id: int, s: float, radius: float = 0.0) -> bool:
        """Any part of the footprint overlaps the region."""
        if not self.crosses(path_id):
            return False
        s_in, s_out = self.intervals[path_id]
        return s + radius > s_in and s - radius < s_out

    def passed(self, path_id: int, s: float, radius: float = 0.0) -> bool:
        """The whole footprint has left the region on the far side."""
        return self.crosses(path_id) and s - radius >= self.s_exit(path_id)
