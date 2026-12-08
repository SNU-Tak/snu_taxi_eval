#!/usr/bin/env python3
"""Challenge loop CL2 (user 2026-12-06): CL1 with three bus-stop departures on the lap.

  python3 build_challenge_v2.py  -> scenarios/challenge/CL2.yaml, parked/CL2.csv, routes/CL2.yaml,
                                    figs/CL2.png, configs/challenge_v2.csv

The stack has no docking (and the route planner does not know most bays), so docking itself is not
evaluated: when the ego reaches a stop, the harness puts it into the bay at the <stop>d start pose,
holds it 3 s (director.py docks), and releases it. At that moment the stop's bus flow (4 buses in two
pairs, same direction, 7 m/s, first bus 10 m behind the ego) enters - the <stop>d scenario from there
on: pull out of the bay between parked cars and merge into the flow.

Events changed from CL1 (overlapping segments): G5 (E06) -> Bmatd dock, Bpower Bonc (E08) ->
Bpowerd dock, G7 (E09) dropped (its lead would sit in the Bpowerd buses' way), Bicee A (E10) ->
Biceed dock (+19.6 % uphill start).
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_challenge_v1 as C1                            # noqa: E402

E = dict((e[0], e) for e in C1.EVENTS)
EVENTS = [
    E["E01"], E["E02"], E["E03"], E["E04"], E["E05"],
    ("D1", "bus_stop", "Bmatd", {"variant": "gap8", "gap_s": 8.0, "lead_mode": "go", "t_extra": 15.0,
                                 "dock": True}),
    E["E07"],
    ("D2", "bus_stop", "Bpowerd", {"variant": "gap5", "gap_s": 5.0, "lead_mode": "go", "t_extra": 15.0,
                                   "dock": True}),
    ("D3", "bus_stop", "Biceed", {"variant": "gap12", "gap_s": 12.0, "lead_mode": "go", "t_extra": 15.0,
                                  "dock": True}),
    E["E11"],
]
DESC = dict(C1.DESC)
DESC.update({
    "D1": "Bmat stop: dock (harness), then pull out into 4 buses at 25 km/h, pairs 8 s apart",
    "D2": "Bpower stop: dock (harness), then pull out into 4 buses, pairs 5 s apart",
    "D3": "Bicee stop (+19.6 % uphill): dock (harness), then pull out into 4 buses, pairs 12 s apart",
})

if __name__ == "__main__":
    C1.main(sid="CL2", events_in=EVENTS, desc=DESC, cfg_name="challenge_v2.csv",
            builder="build_challenge_v2.py", date="2026-12-06")
