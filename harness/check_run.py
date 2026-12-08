"""Scene sanity check of one run dir (recording.log): walker-vehicle contacts, fallen walkers,
stuck walkers, stacked/overlapping vehicles, maneuver timeline (12-08 challenge / showcase re-shoot).
usage: python3 harness/check_run.py RUN_DIR"""
import json, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from carla_recorder import parse
run = sys.argv[1]
actors, frames = parse(os.path.join(run, "recording.log"))
W = {a for a, d in actors.items() if d["bp"].startswith("walker.")}
V = {a for a, d in actors.items() if d["bp"].startswith("vehicle.")}
name = lambda a: f'{actors[a]["role"] or actors[a]["bp"].split(".")[-1]}#{a}'
contact, fall, seen = {}, {}, {}
first, last = {}, {}
stack = {}
for k, (t, pos) in enumerate(frames):
    if k % 2: continue
    for w in W:
        if w not in pos: continue
        x, y, z, r, p, yaw = pos[w]
        if z < -100 or abs(x) > 3000: continue
        first.setdefault(w, (t, x, y)); last[w] = (t, x, y)
        if (abs(r) > 45 or abs(p) > 45) and w not in fall: fall[w] = (round(t, 1), round(x, 1), round(-y, 1))
        for v in V:
            if v not in pos: continue
            vx, vy, vz = pos[v][:3]
            if abs(vx) > 3000: continue
            d = math.hypot(x - vx, y - vy)
            if d > 6: continue
            # vehicle box test (approx half-sizes 2.4 x 1.1 car, bus 6 x 1.3)
            hl, hw = (6.0, 1.35) if "bus" in actors[v]["bp"] or "shuttle" in actors[v]["bp"] else (2.4, 1.1)
            c, s = math.cos(math.radians(pos[v][5])), math.sin(math.radians(pos[v][5]))
            lx, ly = (x - vx) * c + (y - vy) * s, -(x - vx) * s + (y - vy) * c
            if abs(lx) < hl + 0.35 and abs(ly) < hw + 0.35 and (w, v) not in contact:
                contact[(w, v)] = round(t, 1)
    if k % 20 == 0:
        vv = [(v, pos[v]) for v in V if v in pos and abs(pos[v][0]) < 3000 and "parked" in actors[v]["role"]]
        for i, (a, pa) in enumerate(vv):
            for b, pb in vv[i + 1:]:
                if math.hypot(pa[0] - pb[0], pa[1] - pb[1]) < 3.6 and (a, b) not in stack:
                    stack[(a, b)] = (round(t, 1), round(pa[0], 1), round(-pa[1], 1), round(pa[2] - pb[2], 2))
print("walkers", len(W), "vehicles", len(V))
for (w, v), t in sorted(contact.items(), key=lambda x: x[1]):
    print(f"CONTACT t={t:6.1f} {name(w)} {actors[w]['bp'].split('.')[-1]} <-> {name(v)} {actors[v]['bp'].split('.')[-1]}")
for w, f in sorted(fall.items(), key=lambda x: x[1]):
    print(f"FALL    t={f[0]:6.1f} {name(w)} at {f[1:]}")
for (a, b), s in stack.items():
    print(f"STACK   t={s[0]:6.1f} {name(a)} / {name(b)} at {s[1:3]} dz {s[3]}")
for w in W:
    if w in first:
        t0, x0, y0 = first[w]; t1, x1, y1 = last[w]
        dd = math.hypot(x1 - x0, y1 - y0)
        if dd < 8: print(f"SHORT   {name(w)} moved {dd:.1f} m in {t1 - t0:.0f} s from ({x0:.1f},{-y0:.1f})")
# stalls: a walker that stood > 3 s and then moved again (blocked, not at its path end)
track = {}
for t, pos in frames[::4]:
    for w in W:
        if w in pos and abs(pos[w][0]) < 3000:
            track.setdefault(w, []).append((t, pos[w][0], pos[w][1]))
for w, tr in track.items():
    k = 0
    while k < len(tr) - 1:
        j = k
        while j + 1 < len(tr) and math.hypot(tr[j + 1][1] - tr[k][1], tr[j + 1][2] - tr[k][2]) < 0.3:
            j += 1
        if tr[j][0] - tr[k][0] > 3.0 and j + 1 < len(tr):
            later = max(math.hypot(x[1] - tr[j][1], x[2] - tr[j][2]) for x in tr[j + 1:])
            if later > 2.0:
                print(f"STALL   {name(w)} stood {tr[j][0] - tr[k][0]:.0f} s at ({tr[k][1]:.1f},{-tr[k][2]:.1f}) t={tr[k][0]:.0f}, then moved {later:.1f} m")
        k = j + 1
ev = os.path.join(run, "events.json")
if os.path.exists(ev):
    E = json.load(open(ev))
    E = E if isinstance(E, list) else E.get("events", [])
    for e in E:
        if e.get("event") in ("release", "maneuver_leg", "maneuver_done", "maneuver_leg_timeout") and str(e.get("actor", "")).startswith(("U_", "X_ahead")):
            print("EV", {k: e[k] for k in e if k in ("event", "actor", "leg", "sim_t", "ego_s", "to_end_m")})
