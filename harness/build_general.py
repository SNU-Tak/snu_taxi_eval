#!/usr/bin/env python3
"""General-driving set (G): scenario YAMLs, parked lists and waypoint route (user 2026-11-18).

  python3 build_general.py      -> scenarios/general_legacy/*.yaml, parked/, routes/, figs/

Segments on the CCW main loop (STEP1_SEGMENTS.md, confirmed: G2, G4-G7; G8 run as a check only).
Per segment one scenario, judged in general mode (segment.general: T_max only marks "late"):
  base:  parked cars only (one config)
  D1:    oncoming car with its body {0.3, 0.6} m over the centre line at 6 m/s, meeting the ego at a
         fixed point in the middle of the segment (two-way segments only); released like J1
         (arrival_offset re-estimated every tick, dt 0)
  D2:    lead car 2 s headway at 6 m/s ahead of the ego start (12 m bumper gap), released at ego t0;
         at a fixed point (segment middle) it brakes at {2, 4} m/s^2 to a stop, waits 3 s, goes again
One YAML per segment holds all three (params: variant, invade_m, decel); the parked list is the
same for every variant of a segment. LOOP: one CCW lap from the default spawn (E1 start), parked
cars only, driven through waypoints (lap_route), judge line 5 m behind the start.
"""

import math
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_scenarios as BS                              # noqa: E402
import scenario_geom as sg                                # noqa: E402

OUT = os.path.join(sg.SCEN, "general_legacy")
SEGMENTS = {          # loop s; G4 meeting point kept outside the 38 m it shares with J67 (<= 663.6)
    "G2": (195.0, 345.0), "G4": (626.0, 774.0), "G5": (968.0, 1150.0), "G6": (1150.0, 1335.0),
    "G7": (1472.0, 1650.0), "G8": (1650.0, 1840.0)}
CHECK_ONLY = {"G8": "check: grade outside the measured range (+19 %, bench to +6.3 %); not in the statistics"}
J67_OVERLAP_END = 663.6
INVADE_M = (0.3, 0.6)
INVADE_DEV = (0.45, 1.0, 1.5)  # dev / viewing only (not in the grid): paths exist so they can be run
BLOCK_BP = "vehicle.tesla.model3"   # D3 (viewing, 2026-11-18): a car stopped in the ego lane
DECEL = (2.0, 4.0)
V_OPP = V_LEAD = 6.0
HEADWAY_S = 2.0
LEAD_STOP_S = 3.0
OPP_BP = LEAD_BP = "vehicle.tesla.model3"
GOAL_PAST_M = 50.0
LOOP_START_S = None          # E1 start (default spawn), set in main
WAYPOINT_EVERY_M = 120.0


def rnd(v, n=3):
    return round(float(v), n)


class GeneralBuilder(BS.Builder):
    def out_dir(self, sid):
        return OUT

    def frame_general(self, sid, s0, s1, notes):
        sc = self.frame(sid, "G", s0, s1, notes)
        g = self.g
        s_goal = s1 + GOAL_PAST_M
        hit = self.junction_in(s_goal - 0.5, s_goal + 0.5)
        if hit:
            s_goal = hit[0][1] - 5.0
        gx, gy, gyaw = g.point_at(s_goal)
        sc["ego"]["planner_goal"] = BS.pose(gx, gy, gyaw)
        sc["segment"]["loop_s"]["planner_goal"] = rnd(s_goal, 1)
        sc["segment"]["general"] = True
        return sc

    def finish(self, sc, rows, extra=None):
        """YAML + a plain figure (draw_scenario knows only the J / O actor kinds)."""
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        path = os.path.join(OUT, f"{sc['id']}.yaml")
        with open(path, "w") as handle:
            handle.write(f"# {sc['id']}: general-driving scenario (build_general.py). Map frame.\n"
                         f"# xodr_sha256 {self.hashes['xodr_sha256']}\n"
                         f"# graph_sha256 {self.hashes['graph_sha256']}\n")
            yaml.safe_dump(sc, handle, sort_keys=False, allow_unicode=True, width=110)
        g = self.g
        ls = sc["segment"]["loop_s"]
        s0, s1 = ls["start"], ls["end_line"]
        pts = g.route_points(s0, s1, 1.0)
        fig, ax = plt.subplots(figsize=(8, 8))
        xs, ys = [p[1] for p in pts], [p[2] for p in pts]
        pad = 30
        for lane in g.lanes.values():
            q = lane["points"]
            ax.plot([a[0] for a in q], [a[1] for a in q], color="#dddddd", lw=6, zorder=1)
        ax.plot(xs, ys, color="#1f77b4", lw=2, zorder=2, label="ego route")
        st, ln = sc["ego"]["start"], sc["segment"]["end_line"]
        ax.plot(st["x"], st["y"], "o", color="#1f77b4", ms=8, label="ego start")
        ax.plot(ln["x"], ln["y"], "s", color="red", ms=8, label="judge line")
        ax.plot([float(r["x"]) for r in rows], [float(r["y"]) for r in rows], "s", color="#888888",
                ms=4, label=f"parked ({len(rows)})")
        for a in sc["actors"]:
            if a["id"] == "lead1":
                ax.plot(a["spawn"]["x"], a["spawn"]["y"], "^", color="green", ms=8, label="D2 lead start")
                b = a["brake"]["point"]
                ax.plot(b["x"], b["y"], "x", color="green", ms=10, mew=2, label="D2 brake point")
            if a["id"] == "blocker1":
                ax.plot(a["spawn"]["x"], a["spawn"]["y"], "D", color="black", ms=9, label="D3 stopped car")
            if a["id"] == "oncoming1":
                for k, path_ in a["path_by_invade"].items():
                    if float(k) in INVADE_DEV:
                        continue
                    ax.plot([p["x"] for p in path_], [p["y"] for p in path_], "--", lw=1,
                            label=f"D1 oncoming path ({k} m over)")
                c = a["release"]["conflict_point"]
                ax.plot(c["x"], c["y"], "*", color="purple", ms=12, label="D1 meeting point")
        if sc["id"] != "LOOP":
            ax.set_xlim(min(xs) - pad, max(xs) + pad)
            ax.set_ylim(min(ys) - pad, max(ys) + pad)
        ax.set_aspect("equal")
        ax.legend(fontsize=7, loc="best")
        ax.set_title(f"{sc['id']}: {sc['segment']['length_m']} m, variants {', '.join(sc['variants'])}")
        fig.tight_layout()
        fig.savefig(os.path.join(OUT, "figs", f"{sc['id']}.png"), dpi=100)
        plt.close(fig)
        slots = sc["parked_slots"]
        print(f"{sc['id']}: length {sc['segment']['length_m']} m, parked {slots['filled']}/"
              f"{slots['usable']}/{slots['slots_in_segment']}, variants {sc['variants']}", flush=True)

    # ── geometry helpers ─────────────────────────────────────────────────────

    def two_way(self, s):
        """Lane width of the opposite-direction lane beside the loop lane at s, or None."""
        x, y, _ = self.g.point_at(s)
        w = self.g.wp(x, y)
        left = w.get_left_lane()
        if left is None or left.lane_type != BS.carla.LaneType.Driving or \
                (left.lane_id > 0) == (w.lane_id > 0) or w.is_junction:
            return None
        return w.lane_width, left.lane_width

    def oncoming_path(self, s_far, s_near, invade):
        """Oncoming car path (map frame), driving against the loop from s_far to s_near, its
        ego-side body edge `invade` m over the centre line (the lane boundary of the ego lane)."""
        half_w = sg.DIMS[OPP_BP][1] / 2
        pts, s = [], s_far
        while s >= s_near:
            x, y, yaw = self.g.point_at(s)
            ww = self.two_way(s)
            w_ego = ww[0] if ww else 3.5
            off = w_ego / 2 + half_w - invade          # centre left of the ego lane centre
            pts.append((rnd(x - math.sin(yaw) * off), rnd(y + math.cos(yaw) * off)))
            s -= 1.0
        return pts

    # ── scenarios ────────────────────────────────────────────────────────────

    def segment(self, gid):
        s0, s1 = SEGMENTS[gid]
        g = self.g
        L = s1 - s0
        notes = [f"general-driving segment {gid}, loop s {s0:g}-{s1:g} (STEP1_SEGMENTS.md)"]
        if gid in CHECK_ONLY:
            notes.append(CHECK_ONLY[gid])
        sc = self.frame_general(gid, s0, s1, notes)
        sc["check_only"] = gid in CHECK_ONLY
        ego_half = sg.DIMS[BS.EGO_BP][0] / 2
        lead_half = sg.DIMS[LEAD_BP][0] / 2
        variants = ["base", "D2"]
        actors, grid = [], {}

        # D2 lead: 2 s headway at 6 m/s = 12 m bumper gap ahead of the ego start
        gap = HEADWAY_S * V_LEAD
        s_lead = s0 + ego_half + gap + lead_half
        s_brake = s0 + L / 2
        lx, ly, lyaw = g.point_at(s_lead)
        bx, by, _ = g.point_at(s_brake)
        actors.append({
            "id": "lead1", "blueprint": LEAD_BP, "variants": ["D2"],
            "spawn": BS.pose(lx, ly, lyaw), "path": "ego route (same lane)",
            "bumper_gap_to_ego_m": gap, "release": {"type": "lead_brake"},
            "target_speed_mps": V_LEAD, "accel_mps2": 1.5,
            "brake": {"at_center_loop_s": rnd(s_brake, 1), "point": {"x": rnd(bx), "y": rnd(by)},
                      "decel_mps2": "${decel}", "stop_s": LEAD_STOP_S,
                      "then_target_speed_mps": V_LEAD}})

        # D1 oncoming: two-way at the segment middle (outside the J67 overlap for G4)
        s_meet = s0 + L / 2
        if gid == "G4":
            s_meet = max(s_meet, J67_OVERLAP_END + 15.0)
        avoid_paths = []
        if self.two_way(s_meet):
            # opponent start: up to 45 m beyond the meeting point while the road stays two-way
            d_o = 0.0
            while d_o < 45.0 and self.two_way(s_meet + d_o + 1.0) and s_meet + d_o + 1.0 < s1 + 30:
                d_o += 1.0
            d_o -= 3.0
            s_far, s_near = s_meet + d_o, max(s0 - 30.0, s_meet - 60.0)
            while not self.two_way(s_near) and s_near < s_meet - 15:
                s_near += 1.0
            paths = {e: self.oncoming_path(s_far, s_near, e) for e in INVADE_M + INVADE_DEV}
            mx, my, _ = g.point_at(s_meet)
            p0 = paths[INVADE_M[0]][0]
            yaw_opp = math.degrees(math.atan2(paths[INVADE_M[0]][1][1] - p0[1],
                                              paths[INVADE_M[0]][1][0] - p0[0]))
            spawn_by = {f"{e:g}": {**BS.pose(paths[e][0][0], paths[e][0][1], math.radians(yaw_opp))}
                        for e in INVADE_M + INVADE_DEV}
            actors.append({
                "id": "oncoming1", "blueprint": OPP_BP, "variants": ["D1"],
                "spawn_by_invade": spawn_by,
                "path_by_invade": {f"{e:g}": [{"x": p[0], "y": p[1]} for p in paths[e]]
                                   for e in INVADE_M + INVADE_DEV},
                "invade_m": "${invade_m}", "target_speed_mps": V_OPP,
                "release": {"type": "arrival_offset", "conflict_kind": "oncoming",
                            "conflict_point": {"x": rnd(mx), "y": rnd(my)},
                            "trigger_ego_dist_m": rnd(min(50.0, s_meet - s0 - 10.0), 1),
                            "dt_s": 0.0, "opponent_dist_to_conflict_m": rnd(d_o, 1),
                            "ego_dist_start_to_conflict_m": rnd(s_meet - s0, 1),
                            "speed_mode": "set_target_velocity once at release, then hold speed"}})
            variants.insert(1, "D1")
            grid["D1"] = {"invade_m": list(INVADE_M)}
            avoid_paths = [(paths[max(INVADE_M)], sg.DIMS[OPP_BP][1] / 2)]
            sc["oncoming"] = {
                "meeting_loop_s": rnd(s_meet, 1), "lane_widths_m": list(self.two_way(s_meet)),
                "avoid_calc": ("ego lane 3.5 m, ego width 1.90 m: 0.80 m each side when centred; "
                               "gap to the oncoming body = 0.80 - invade if the ego stays centred; "
                               "0.5 m gap needs a shift of max(0, invade + 0.5 - 0.80) m: "
                               "0.3 -> 0.0 m, 0.6 -> 0.3 m (avoidable inside the lane)")}
        # D3 (viewing only, not in the frozen grid): a car standing still in the middle of the ego
        # lane at the segment middle (G4: outside the J67 overlap), no driver
        s_block = s_meet if gid == "G4" else s0 + L / 2
        kx, ky, kyaw = g.point_at(s_block)
        actors.append({
            "id": "blocker1", "blueprint": BLOCK_BP, "variants": ["D3"],
            "spawn": BS.pose(kx, ky, kyaw), "release": {"type": "none"}, "physics": False,
            "note": "stopped car in the ego lane centre, loop s %.1f" % s_block})
        grid["D2"] = {"decel": list(DECEL)}
        grid["base"] = {}
        sc["variants"] = variants
        sc["variant_grid"] = grid
        sc["actors"] = actors
        sc["repeats_by_variant"] = {"base": 1, "D1": 2, "D2": 2}
        keep = [g.point_at(s0)[:2], (lx, ly)]
        rows = self.parked(sc, s0, s1, keep, avoid_paths=avoid_paths)
        self.finish(sc, rows)
        return sc

    def loop(self, s_start):
        g = self.g
        L = g.L
        s_line = s_start + L - 5.0
        notes = ["one CCW lap from the default spawn (E1 start), parked cars only; judge line 5 m "
                 "behind the start; driven through waypoints (lap_route)"]
        sc = self.frame_general("LOOP", s_start, s_line, notes)
        # the end line is a lap away: route roads = every loop road
        roads, junctions = self.roads_between(0.0, L - 0.5)
        sc["segment"]["allowed_roads"] = roads
        sc["segment"]["allowed_junctions"] = junctions
        sc["variants"] = ["base"]
        sc["variant_grid"] = {"base": {}}
        sc["repeats_by_variant"] = {"base": 1}
        # waypoints every ~120 m, mid-lane, never in a junction; last one past the line
        wps, s = [], s_start + WAYPOINT_EVERY_M
        while s < s_line + GOAL_PAST_M:
            ss = s
            while self.junction_in(ss - 15.0, ss + 15.0):
                ss += 5.0
            x, y, yaw = g.point_at(ss)
            wps.append({"name": f"s{ss % L:.0f}", "x": rnd(x), "y": rnd(y),
                        "yaw_deg": rnd(math.degrees(yaw), 2)})
            s = ss + WAYPOINT_EVERY_M
        x, y, yaw = g.point_at(s_line + GOAL_PAST_M)
        wps.append({"name": "finish", "x": rnd(x), "y": rnd(y), "yaw_deg": rnd(math.degrees(yaw), 2)})
        os.makedirs(os.path.join(OUT, "routes"), exist_ok=True)
        with open(os.path.join(OUT, "routes", "LOOP.yaml"), "w") as h:
            yaml.safe_dump({"map_id": "snu_upper_eng_v1", "waypoints": wps}, h, sort_keys=False)
        sc["ego"]["lap_route"] = "routes/LOOP.yaml"
        sc["ego"]["planner_goal"] = {k: wps[-1][k] for k in ("x", "y", "yaw_deg")}
        sc["actors"] = []
        rows = self.parked(sc, 0.0, L - 0.5, [g.point_at(s_start)[:2]])
        self.finish(sc, rows)
        return sc


def main():
    os.makedirs(os.path.join(OUT, "figs"), exist_ok=True)
    b = GeneralBuilder()
    b.write_all = True
    b.selected = set()
    for gid in SEGMENTS:
        b.segment(gid)
    s_e1, _ = b.g.project(110.829, -19.024)
    b.loop(s_e1)


if __name__ == "__main__":
    main()
