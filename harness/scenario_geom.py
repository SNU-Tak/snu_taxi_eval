"""Map geometry shared by build_scenarios.py and check_scenarios.py (no CARLA server).

Map frame everywhere (x east, y north): carla_x = x, carla_y = -y, carla_yaw = -yaw.
The counter-clockwise main loop is the lane-graph cycle that turns LEFT at junction 67
(road 71, onto the energy-building road 6) and LEFT again at junction 74 (road 81, onto
road 0): user definition 2026-11-17, 13 lanes, ~1936 m. It is NOT the largest-area
cycle of REPO_AUDIT Q3 (2247 m, straight on at J67 round the J36/J45 outer road).
Loop "s" is the distance along it, starting at road13_sec0_lane-1.
"""

from __future__ import annotations

import hashlib
import heapq
import math
import os

import carla
import networkx as nx
import yaml

REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))   # snu_taxi_eval
TERM = os.path.normpath(os.path.join(REPO, "..", ".."))   # workspace root (src/ holds the stack)
SCEN = os.path.join(REPO, "scenarios")
CONFIGS = os.path.join(REPO, "configs")
RESULTS = os.path.join(REPO, "results")                   # git-ignored
# The map's OpenDRIVE. The packaged server does not ship it as a file, so it is found in this order:
# $SNU_TAXI_XODR, the CARLA editor source tree, the repo cache (.cache/, git-ignored) - or fetched
# from a running server (fetch_xodr: world.get_map().to_opendrive() is byte-identical to the editor
# file, sha256 cac0dcc..., 2026-12-01) and kept in the cache.
XODR_EDITOR = os.path.expanduser(
    "~/carla/carla-source/Unreal/CarlaUE4/Content/snu_eng_upper/Maps/snu_eng_upper/"
    "OpenDrive/snu_eng_upper.xodr")
XODR_CACHE = os.path.join(REPO, ".cache", "snu_eng_upper.xodr")


def find_xodr():
    """The first OpenDRIVE file that exists ($SNU_TAXI_XODR, editor tree, cache), else None."""
    for path in (os.environ.get("SNU_TAXI_XODR", ""), XODR_EDITOR, XODR_CACHE):
        if path and os.path.isfile(path):
            return path
    return None


def fetch_xodr(client):
    """Save the OpenDRIVE of the map a CARLA server has loaded to the cache; return its path."""
    text = client.get_world().get_map().to_opendrive()
    os.makedirs(os.path.dirname(XODR_CACHE), exist_ok=True)
    tmp = XODR_CACHE + ".tmp"
    with open(tmp, "w") as handle:
        handle.write(text)
    os.replace(tmp, XODR_CACHE)
    return XODR_CACHE


XODR = find_xodr() or XODR_EDITOR     # module default; tools that need the file call find_xodr()
GRAPH = os.path.join(TERM, "src/snu_taxi_offline_route/snu_taxi_offline_map/assets/snu_upper_eng_v1/"
                     "lanes/graph.yaml")
SCENE_PARAMS = os.path.join(TERM, "src/carla_snu_taxi_project/src/snu_taxi_bringup/config/"
                            "carla_scene_params.yaml")
LOOP_START_LANE = "road13_sec0_lane-1"
LOOP_VIA_LANES = ("road71_sec0_lane-1",   # J67 left turn, road 4 -> road 6
                  "road81_sec0_lane-1")   # J74 left turn, road 7 -> road 0
LANE_CHANGE_PENALTY_M = 15.0      # route_planner routing.cpp kLaneChangePenaltyM

# vehicle.* bounding boxes read from the editor build (length, width) [m]
DIMS = {
    "vehicle.snu.zoox": (3.63, 1.90),
    "vehicle.tesla.model3": (4.792, 2.163),
    "vehicle.toyota.prius": (4.514, 2.007),
    "vehicle.nissan.patrol_2021": (5.566, 2.15),
    "vehicle.mercedes.coupe_2020": (4.674, 1.812),
    "vehicle.audi.a2": (3.705, 1.789),
    "vehicle.snu.bus_5511": (11.38, 3.21),
    "vehicle.snu.bus_5513": (11.38, 3.21),
    "vehicle.snu.bus_5516": (11.38, 3.21),
    "vehicle.snu.bus_gwanak02": (11.38, 3.21),
    "vehicle.snu.shuttle": (11.885, 3.21),
}
# Bus bodies (physics asset, what collision events see) where the bounding box above
# includes the mirrors: CityBus.blend measured 2026-11-17, body 11.09 x 2.51 m, mirrors
# out to 3.21 m only at z >= 1.8 m near the front (above car roofs; lidar sees them).
BODY = {bp: (11.09, 2.51) for bp in ("vehicle.snu.bus_5511", "vehicle.snu.bus_5513",
                                     "vehicle.snu.bus_5516", "vehicle.snu.bus_gwanak02")}


def body_dims(bp):
    return BODY.get(bp, DIMS[bp])
# *Stop_Sign* meshes in the editor level (map frame), read from PIE 2026-11-17
BUS_STOPS = {
    "302": (117.05, -1.94), "301": (136.65, 255.26), "genetics": (237.24, 558.80),
    "energy": (123.91, 547.27), "materials": (-55.16, 564.86), "power": (-103.28, 75.89),
}


def sha256(path):
    with open(path, "rb") as handle:
        return hashlib.sha256(handle.read()).hexdigest()


def wrap_pi(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def polyline_length(pts):
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


def box(x, y, yaw, length, width):
    c, s = math.cos(yaw), math.sin(yaw)
    hl, hw = length / 2, width / 2
    return [(x + c * dx - s * dy, y + s * dx + c * dy)
            for dx, dy in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]


def point_seg_gap(p, path):
    """Distance from point p to a polyline."""
    best = math.inf
    for a, b in zip(path, path[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        l2 = dx * dx + dy * dy
        t = 0.0 if l2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2))
        best = min(best, math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy))
    if len(path) == 1:
        best = math.dist(p, path[0])
    return best


def _inside(p, poly):
    sign = 0
    for a, b in zip(poly, poly[1:] + poly[:1]):
        cross = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if cross != 0.0:
            if sign and (cross > 0) != (sign > 0):
                return False
            sign = 1 if cross > 0 else -1
    return True


def box_gap(a, b):
    """Shortest distance between two convex boxes (corner lists); 0 if they overlap."""
    if any(_inside(p, b) for p in a) or any(_inside(p, a) for p in b):
        return 0.0
    gap = math.inf
    for poly, other in ((a, b), (b, a)):
        ring = other + other[:1]
        for p in poly:
            gap = min(gap, point_seg_gap(p, ring))
    return gap


def seg_intersection(p1, p2, q1, q2):
    """Intersection point of segments p1p2 and q1q2, or None."""
    d = (p2[0] - p1[0]) * (q2[1] - q1[1]) - (p2[1] - p1[1]) * (q2[0] - q1[0])
    if abs(d) < 1e-12:
        return None
    t = ((q1[0] - p1[0]) * (q2[1] - q1[1]) - (q1[1] - p1[1]) * (q2[0] - q1[0])) / d
    u = ((q1[0] - p1[0]) * (p2[1] - p1[1]) - (q1[1] - p1[1]) * (p2[0] - p1[0])) / d
    if 0.0 <= t <= 1.0 and 0.0 <= u <= 1.0:
        return (p1[0] + t * (p2[0] - p1[0]), p1[1] + t * (p2[1] - p1[1]))
    return None


class Geo:
    def __init__(self, xodr=None):
        xodr = xodr or find_xodr()
        if xodr is None:
            raise FileNotFoundError(
                "snu_eng_upper.xodr not found: set SNU_TAXI_XODR, or run run_batch.py once "
                f"(it fetches the map from the server into {XODR_CACHE})")
        with open(xodr) as handle:
            self.xodr_text = handle.read()
        self.map = carla.Map("snu_eng_upper", self.xodr_text)
        with open(GRAPH) as handle:
            self.lanes = {l["id"]: l for l in yaml.safe_load(handle)["lanes"]}
        self.lane_len = {k: polyline_length(v["points"]) for k, v in self.lanes.items()}
        self._build_loop()

    # ── lane graph ────────────────────────────────────────────────────────────

    def _build_loop(self):
        g = nx.DiGraph()
        for k, lane in self.lanes.items():
            for s in lane.get("successor_ids") or []:
                if s in self.lanes:
                    g.add_edge(k, s)
        best = None
        for cyc in nx.simple_cycles(g):
            if LOOP_START_LANE not in cyc or not all(k in cyc for k in LOOP_VIA_LANES):
                continue
            pts = [p for k in cyc for p in self.lanes[k]["points"]]
            area = 0.5 * sum(x1 * y2 - x2 * y1
                             for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]))
            if area > 0 and (best is None or area > best[0]):      # counter-clockwise
                best = (area, cyc)
        if best is None:
            raise RuntimeError(f"no CCW cycle through {LOOP_START_LANE} and {LOOP_VIA_LANES}")
        cyc = best[1]
        i = cyc.index(LOOP_START_LANE)
        self.loop_lanes = cyc[i:] + cyc[:i]
        self.loop_area = best[0]
        pts, lane_of, span = [], [], {}
        for k in self.loop_lanes:
            lp = self.lanes[k]["points"]
            first = len(pts)
            for p in lp:
                if pts and math.dist(pts[-1], p) < 0.05:
                    continue
                pts.append((float(p[0]), float(p[1])))
                lane_of.append(k)
            span[k] = (first, len(pts) - 1)
        self.pts = pts
        self.lane_of = lane_of
        self.s = [0.0]
        for a, b in zip(pts, pts[1:]):
            self.s.append(self.s[-1] + math.dist(a, b))
        self.L = self.s[-1] + math.dist(pts[-1], pts[0])
        self.lane_span = {k: (self.s[a], self.s[b]) for k, (a, b) in span.items()}

    def point_at(self, s):
        """(x, y, yaw) at loop distance s (wraps)."""
        s %= self.L
        n = len(self.pts)
        lo, hi = 0, n - 1
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if self.s[mid] <= s:
                lo = mid
            else:
                hi = mid - 1
        a = self.pts[lo]
        b = self.pts[(lo + 1) % n]
        seg = (self.s[lo + 1] if lo + 1 < n else self.L) - self.s[lo]
        t = 0.0 if seg <= 0 else (s - self.s[lo]) / seg
        return (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]),
                math.atan2(b[1] - a[1], b[0] - a[0]))

    def lane_at(self, s):
        s %= self.L
        for k, (a, b) in self.lane_span.items():
            if a <= s <= b:
                return k
        return self.loop_lanes[-1]

    def project(self, x, y):
        """Loop s of the closest point to (x, y), and the distance to it."""
        best = (math.inf, 0.0)
        n = len(self.pts)
        for i in range(n):
            a, b = self.pts[i], self.pts[(i + 1) % n]
            dx, dy = b[0] - a[0], b[1] - a[1]
            l2 = dx * dx + dy * dy
            t = 0.0 if l2 == 0 else max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / l2))
            px, py = a[0] + t * dx, a[1] + t * dy
            d = math.hypot(x - px, y - py)
            if d < best[0]:
                seg_len = (self.s[i + 1] if i + 1 < n else self.L) - self.s[i]
                best = (d, self.s[i] + t * seg_len)
        return best[1], best[0]

    def route_points(self, s0, s1, step=1.0):
        """[(s, x, y, yaw)] from s0 to s1 along the loop (s1 may pass L)."""
        out, s = [], s0
        while s < s1 - 1e-9:
            out.append((s,) + self.point_at(s))
            s += step
        out.append((s1,) + self.point_at(s1))
        return out

    def lane_dist_tangent(self, lane_id, x, y):
        pts = self.lanes[lane_id]["points"]
        best = (math.inf, 0.0)
        for a, b in zip(pts, pts[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            l2 = dx * dx + dy * dy
            t = 0.0 if l2 == 0 else max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / l2))
            d = math.hypot(x - a[0] - t * dx, y - a[1] - t * dy)
            if d < best[0]:
                best = (d, math.atan2(dy, dx))
        return best

    def nearest_lane_with_yaw(self, x, y, yaw):
        """route_planner nearest_lane_index_with_yaw: closest lane whose tangent agrees."""
        cands = []
        for k in self.lanes:
            d, tan = self.lane_dist_tangent(k, x, y)
            cands.append((d, math.cos(wrap_pi(tan - yaw)) > 0.0, k))
        aligned = [c for c in cands if c[1]]
        return min(aligned or cands)[2]

    def neighbors(self, k):
        out = []
        left = self.lanes[k].get("left_neighbor_id") or ""
        if left in self.lanes:
            out.append(left)
        out += [j for j, l in self.lanes.items() if (l.get("left_neighbor_id") or "") == k]
        return out

    def dijkstra(self, start, goal):
        """route_planner find_route: successor edges cost the successor length, lateral 15 m."""
        dist, prev, heap = {start: 0.0}, {}, [(0.0, start)]
        while heap:
            d, u = heapq.heappop(heap)
            if u == goal:
                break
            if d > dist.get(u, math.inf):
                continue
            edges = [(v, self.lane_len[v]) for v in (self.lanes[u].get("successor_ids") or [])
                     if v in self.lanes]
            edges += [(v, LANE_CHANGE_PENALTY_M) for v in self.neighbors(u)]
            for v, w in edges:
                if d + w < dist.get(v, math.inf):
                    dist[v], prev[v] = d + w, u
                    heapq.heappush(heap, (d + w, v))
        if goal not in dist:
            return None
        path = [goal]
        while path[-1] != start:
            path.append(prev[path[-1]])
        return path[::-1]

    # ── CARLA map ─────────────────────────────────────────────────────────────

    def wp(self, x, y, lane_type=None, project=True):
        lane_type = lane_type if lane_type is not None else carla.LaneType.Driving
        loc = carla.Location(x=float(x), y=-float(y), z=0.0)
        if project:
            return self.map.get_waypoint(loc, project_to_road=True, lane_type=lane_type)
        near = self.map.get_waypoint(loc, project_to_road=True, lane_type=carla.LaneType.Any)
        if near is not None:
            loc.z = near.transform.location.z
        return self.map.get_waypoint(loc, project_to_road=False, lane_type=lane_type)

    def on_driving(self, x, y):
        return self.wp(x, y, project=False) is not None

    def z_at(self, s):
        x, y, _ = self.point_at(s)
        w = self.wp(x, y)
        return w.transform.location.z

    def road_info(self, x, y):
        """(road_id, lane_id, is_junction, junction_id) of the Driving lane under (x, y)."""
        w = self.wp(x, y, project=False) or self.wp(x, y)
        return (w.road_id, w.lane_id, bool(w.is_junction),
                w.get_junction().id if w.is_junction else None)

    def junction_spans(self):
        """[(junction_id, s_in, s_out, lane)] for the loop's junction connector lanes."""
        out = []
        for k in self.loop_lanes:
            a, b = self.lane_span[k]
            hits = [self.road_info(*self.point_at(s)[:2]) for s in
                    (a + 0.3 * (b - a), a + 0.5 * (b - a), a + 0.7 * (b - a))]
            ids = [h[3] for h in hits if h[2]]
            if ids:
                out.append((max(set(ids), key=ids.count), a, b, k))
        return out

    def parking_lanes(self):
        """{(road_id, lane_id): road length} of the Parking lanes in the xodr."""
        import xml.etree.ElementTree as ET
        out = {}
        for road in ET.fromstring(self.xodr_text).findall("road"):
            for section in road.find("lanes").findall("laneSection"):
                for side in ("left", "right"):
                    el = section.find(side)
                    if el is None:
                        continue
                    for lane in el.findall("lane"):
                        if lane.get("type") == "parking":
                            out[(int(road.get("id")), int(lane.get("id")))] = \
                                float(road.get("length"))
        return out

    def lane_polyline(self, wp, length, step=0.5, forward=True):
        """Map-frame points following a Waypoint (next/previous) for `length` metres."""
        pts, cur, done = [], wp, 0.0
        while True:
            loc = cur.transform.location
            pts.append((loc.x, -loc.y))
            if done >= length:
                return pts
            nxt = cur.next(step) if forward else cur.previous(step)
            if not nxt:
                return pts
            cur = nxt[0]
            done += step


class RoadFrame:
    """Straightened frame of one road: (road s, t), t = lateral distance to the right of
    the outer (travel-left) edge of the first lane in `lanes` (offline carla.Map)."""

    def __init__(self, cmap, road, lanes, ref_lane, step=0.5):
        self.m, self.road, self.lanes = cmap, road, tuple(lanes)
        self.samples = []
        s = 0.0
        while True:
            w = cmap.get_waypoint_xodr(road, ref_lane, s)
            if w is None:
                break
            widths = {}
            for lid in self.lanes:
                wl = cmap.get_waypoint_xodr(road, lid, s)
                widths[lid] = wl.lane_width if wl is not None else 0.0
            self.samples.append((s, w, widths))
            s += step
        self.ref_lane = ref_lane

    def widths(self, s):
        return min(self.samples, key=lambda t: abs(t[0] - s))[2]

    def edge(self, s, lane, side):
        """t of a lane's travel-left ('left') or travel-right ('right') edge at road s."""
        w = self.widths(s)
        acc = 0.0
        for lid in self.lanes:
            if lid == lane:
                return acc if side == "left" else acc + w[lid]
            acc += w[lid]
        raise KeyError(lane)

    def st(self, x, y):
        """map-frame point -> (road s, t)."""
        p = carla.Location(float(x), -float(y), 0.0)
        s, w, widths = min(self.samples, key=lambda t: t[1].transform.location.distance_2d(p))
        loc = w.transform.location
        f, r = w.transform.get_forward_vector(), w.transform.get_right_vector()
        dx, dy = p.x - loc.x, p.y - loc.y
        ref_centre = self.edge(s, self.ref_lane, "left") + widths[self.ref_lane] / 2
        return s + dx * f.x + dy * f.y, ref_centre + dx * r.x + dy * r.y

    def extent(self, x, y, yaw, length, width):
        """(s0, s1, t0, t1) of a box aligned with the road (its corners' range)."""
        pts = [self.st(*c) for c in box(x, y, yaw, length, width)]
        ss, ts = [p[0] for p in pts], [p[1] for p in pts]
        return min(ss), max(ss), min(ts), max(ts)


def passage_width(frame, bus, others, margin_s=3.0):
    """Free lateral room on the travel-left of a bus (s0, s1, t0, t1): from the bus's left
    side to the nearest box on its left that overlaps it lengthwise (+-margin_s), or to
    the road's outer edge (t = 0). Returns (width, t of the left limit)."""
    s0, s1, t0, _ = bus
    limit = 0.0
    for o0, o1, _, ot1 in others:
        if o1 >= s0 - margin_s and o0 <= s1 + margin_s and ot1 <= t0:
            limit = max(limit, ot1)
    return t0 - limit, limit
