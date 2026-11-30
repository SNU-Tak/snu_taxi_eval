"""Director rules that need no CARLA (SCRIPT_GUIDELINE section 6); unit-tested in tests/.

DwellClock: when the bus of O_power_B/C starts counting its dwell (user 2026-11-17).
The clock starts at whichever comes first:
  (a) the ego's front bumper passes the line `front_offset_m` (30 m) behind the bus rear;
  (b) after t0, with the front bumper within `stop_window_m` (80 m) behind the bus rear,
      the ego speed stays below `stop_speed_mps` (0.1 m/s) for `stop_for_s` (1.0 s) of sim time,
      once the ego has moved (reached `moved_mps`, 1 m/s). Fix 2026-11-30: at Bmat (start right
      before the J74 turn) the straight-line distance to the bus rear line is < 80 m at the
      start, and the standing start itself met (b) 1 s after t0.
Without (b) a stack that stops further back than 30 m would never start the clock, the bus
would stand for ever and the episode would end as TIMEOUT. The bus never reacts to the ego;
the clock only decides when its fixed dwell starts.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from judge_rules import HeldFor, Line

FRONT = "front_bumper_30m"
STOPPED = "stopped_1s"


@dataclass
class DwellClock:
    bus_rear: Line                 # perpendicular to the lane at the bus rear, travel direction
    dwell_s: float
    front_offset_m: float = 30.0
    stop_window_m: float = 80.0
    stop_speed_mps: float = 0.1
    stop_for_s: float = 1.0
    front_line: Optional[Line] = None  # (a) line from the YAML (on the lane); else rear - offset
    moved_mps: float = 1.0             # (b) only after the ego has once been this fast

    def __post_init__(self):
        self.started_at: Optional[float] = None
        self.started_by: Optional[str] = None
        self._stopped = HeldFor()
        self._moved = False

    def step(self, sim_t, delta_s, front_xy, speed_mps, after_t0, frame=None):
        """Feed one tick (ego front-bumper point, ego speed, whether t0 has passed).
        Returns the events.json entry on the tick the clock starts, else None."""
        if self.started_at is not None:
            return None
        if after_t0 and speed_mps >= self.moved_mps:
            self._moved = True
        behind = -self.bus_rear.signed_distance(*front_xy)    # > 0: front bumper behind the rear
        by = None
        passed_a = (self.front_line.signed_distance(*front_xy) >= 0.0 if self.front_line
                    else behind <= self.front_offset_m)
        if passed_a:
            by = FRONT
        stopped = (after_t0 and self._moved and 0.0 < behind <= self.stop_window_m
                   and speed_mps < self.stop_speed_mps)
        if self._stopped.reached(stopped, sim_t, delta_s, self.stop_for_s) and by is None:
            by = STOPPED
        if by is None:
            return None
        self.started_at, self.started_by = sim_t, by
        return {"event": "dwell_start", "by": by, "frame": frame, "sim_t": sim_t,
                "front_bumper_behind_bus_rear_m": round(behind, 3),
                "ego_speed_mps": round(speed_mps, 3), "dwell_s": self.dwell_s,
                "bus_release_sim_t": sim_t + self.dwell_s}

    def release_due(self, sim_t):
        """True from the tick the dwell is over (the director then releases the bus)."""
        return self.started_at is not None and sim_t >= self.started_at + self.dwell_s - 1e-6
