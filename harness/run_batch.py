#!/usr/bin/env python3
"""run_batch: one episode per (config, arm, repeat) (SCRIPT_GUIDELINE section 4).

  run_batch.py --configs ../configs/test_v2.csv --set test --phase test --out DIR
               --arms A2,A1,A0 --repeat-from 0 --deadline 2026-11-18T09:52

Per episode: cleanup -> scene (director) -> recorder -> stack launch (setsid) -> judge +
director on every tick -> stop the stack (SIGINT, 5 s, SIGTERM to its process group,
per-PID cleanup) -> actor count check -> one row in DIR/episodes.csv.

Resumable: (config_id, arm, repeat_idx) already in episodes.csv with a final label are
skipped. SIM_ERROR is re-run up to 2 times. An arm with >= 10 episodes and a SIM_ERROR
share above 10 % is set aside (retried at the end). A dead or silent CARLA server is
restarted (count in progress.json). Order: config by config, the arms in --arms order
inside each config; with --repeat-until-deadline the whole list is run again (repeat
1, 2, ...) while at least --repeat-margin-h hours remain before the deadline.

The harness never ticks; the only settings call is the recovery to asynchronous mode
when no bridge is running and the world was left synchronous by a killed stack.
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import glob
import hashlib
import json
import math
import os
import re
import signal
import socket
import statistics
import subprocess
import sys
import time
import traceback

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import carla                                      # noqa: E402

import judge_rules as R                           # noqa: E402
import scenario_geom as sg                        # noqa: E402
from director import ROLE_PREFIX, Director, resolve  # noqa: E402
from scenario_client import JudgeClient, wait_for_ego  # noqa: E402

TERM = sg.TERM
SCEN_DIR = sg.SCEN                       # pass --scenario-dir scenarios/<family>
EGO_ROLE = "ego_vehicle"
LABELS = ("SUCCESS", "COLLISION", "OFFROAD", "ROUTE", "TIMEOUT", "STALL", "TIMEOUT_CAP", "STACK_FAIL", "SIM_ERROR")
COLUMNS = (
    "run_id", "episode_id", "config_id", "scenario_id", "family", "arm", "checkpoint", "repeat_idx",
    "params_json", "label", "t0_sim", "t_end_sim", "duration_s", "T_max_s", "progress_m",
    "rerun_count", "frames_missing", "min_dist_actor", "min_ttc", "dt_actual_s",
    "time_over_limit_s", "max_speed_mps", "max_abs_a_long", "max_abs_a_lat", "max_jerk",
    "opposite_lane_time_s", "time_over_comfort_long_s", "time_over_comfort_brake_s",
    "time_over_comfort_lat_s", "time_over_comfort_jerk_s", "hard_brake_events",
    "hard_brake_with_projection", "pre_t0", "collision_other_type", "stack_version",
    "harness_version", "xodr_sha256", "graph_sha256", "wall_time_s", "late", "t_arrive_s", "reached_line", "offroad_s", "end_event", "notes")
STACK_NODES = ("rl_planner", "sampling_planner", "actuation",
               "lower_legacy", "lower_controller", "carla_control_adapter", "route_planner",
               "localization")
KST = dt.timezone(dt.timedelta(hours=9))
STOP = {"now": False}


def _on_signal(signum, frame):
    STOP["now"] = True


def now():
    return dt.datetime.now(KST)


def log(msg, path=None):
    line = f"[{now():%H:%M:%S}] {msg}"
    print(line, flush=True)
    if path:
        with open(path, "a") as handle:
            handle.write(line + "\n")


def sha256_file(path):
    with open(path, "rb") as handle:
        return hashlib.sha256(handle.read()).hexdigest()


def tree_hash(root, patterns):
    h = hashlib.sha256()
    for pat in patterns:
        for path in sorted(glob.glob(os.path.join(root, pat), recursive=True)):
            if "/build/" in path or "/install/" in path or "__pycache__" in path:
                continue
            if os.path.isfile(path):
                h.update(path.encode())
                h.update(sha256_file(path).encode())
    return h.hexdigest()[:16]


# ── CARLA server ──────────────────────────────────────────────────────────────

class Server:
    def __init__(self, args, logpath):
        self.args, self.logpath = args, logpath
        self.restarts = 0
        self.pid = args.server_pid

    def port_open(self):
        with socket.socket() as s:
            s.settimeout(2.0)
            return s.connect_ex(("127.0.0.1", self.args.port)) == 0

    def client(self, timeout=20.0):
        c = carla.Client("localhost", self.args.port)
        c.set_timeout(timeout)
        return c

    def healthy(self):
        try:
            c = self.client(15.0)
            w = c.get_world()
            if "snu_eng_upper" not in w.get_map().name:
                c.set_timeout(120.0)
                c.load_world("snu_eng_upper")
            return True
        except RuntimeError as exc:
            log(f"server check failed: {exc}", self.logpath)
            return False

    def restart(self):
        self.restarts += 1
        log(f"restarting CARLA server (restart {self.restarts})", self.logpath)
        if self.pid:
            try:
                pgid = os.getpgid(self.pid)
                os.killpg(pgid, signal.SIGTERM)
                time.sleep(5)
                os.killpg(pgid, signal.SIGKILL)
            except (ProcessLookupError, PermissionError):
                pass
        time.sleep(5)
        logf = os.path.join(self.args.out, f"carla_server_restart{self.restarts}.log")
        # the "no stream available" flood (millions of lines) is filtered out of the log
        render = "-RenderOffScreen "
        if self.args.server_windowed:
            w, rest = self.args.window_geometry.split("x", 1)
            h, x, y = rest.replace("+", " ").split()
            render = f"-windowed -ResX={w} -ResY={h} -WinX={x} -WinY={y} "
        env = dict(os.environ, DISPLAY=self.args.display) if self.args.server_windowed else None
        proc = subprocess.Popen(
            f"./CarlaUE4.sh {render}-nosound -quality-level=Low "
            f"-carla-rpc-port={self.args.port} 2>&1 | grep --line-buffered -v "
            f"'no stream available' > '{logf}'", shell=True, cwd=self.args.server_dir,
            start_new_session=True, env=env)
        time.sleep(30)
        self.pid = None
        for line in subprocess.run(["ps", "-eo", "pid,pgid,args"], capture_output=True,
                                   text=True).stdout.splitlines():
            if "CarlaUE4-Linux-Shipping" in line and f"-carla-rpc-port={self.args.port}" in line:
                self.pid = int(line.split()[0])
        log(f"server started (launcher pid {proc.pid}, server pid {self.pid})", self.logpath)
        for _ in range(30):
            if self.port_open() and self.healthy():
                return True
            time.sleep(5)
        return False

    def find_pid(self):
        """The CarlaUE4-Linux-Shipping process on our port (also one an earlier batch started)."""
        for line in subprocess.run(["ps", "-eo", "pid,args"], capture_output=True, text=True).stdout.splitlines():
            if "CarlaUE4-Linux-Shipping" in line and f"-carla-rpc-port={self.args.port}" in line:
                return int(line.split()[0])
        return None

    def rss_gb(self):
        pid = self.find_pid()
        if pid is None:
            return None
        try:
            with open(f"/proc/{pid}/status") as handle:
                for line in handle:
                    if line.startswith("VmRSS:"):
                        return int(line.split()[1]) / 1048576.0
        except OSError:
            return None
        return None

    def ensure(self):
        # 2026-12-01: the packaged server grew to 43 GB within 7 episodes of a full run (63 GB host)
        # and earlier died with UE's out-of-memory print every 8-10 episodes; not reproduced in short
        # runs. Restart it before an episode once it holds more than --server-rss-limit-gb.
        rss = self.rss_gb()
        if rss is not None and rss > self.args.server_rss_limit_gb:
            log(f"server RSS {rss:.1f} GB > {self.args.server_rss_limit_gb:g} GB: restarting", self.logpath)
            self.pid = self.pid or self.find_pid()
            return self.restart()
        if self.port_open() and self.healthy():
            return True
        return self.restart()


# ── stack launch ──────────────────────────────────────────────────────────────

def launch_args(common, arm, sc, spawn_z, scenario_dir=SCEN_DIR):
    st, goal = sc["ego"]["start"], sc["ego"]["planner_goal"]
    args = dict(common)
    args.update(arm.get("args", {}))
    # spawn_z: the launch keeps max(snapped road z, spawn_z), so a low road needs its own z
    args.update(spawn_x=st["x"], spawn_y=st["y"], spawn_yaw=round(math.radians(st["yaw_deg"]), 6),
                spawn_z=round(spawn_z, 3))
    # per-scenario launch arguments (12-02: departure from a bus bay needs snap_spawn_to_map:=false)
    args.update(sc["ego"].get("launch_args", {}))
    if sc["ego"].get("lap_route"):
        # a lap: drive_waypoints sends the goals one by one (no single startup goal)
        args["lap_route"] = os.path.join(scenario_dir, sc["ego"]["lap_route"])
    else:
        args.update(goal_x=goal["x"], goal_y=goal["y"], goal_yaw_deg=goal["yaw_deg"])
    return [f"{k}:={v}" for k, v in args.items()]


def start_stack(argv, logpath):
    env = dict(os.environ, ROS_LOCALHOST_ONLY="1")
    handle = open(logpath, "w")
    return subprocess.Popen(["ros2", "launch", "snu_taxi_bringup", "snu_taxi_ad_carla.launch.py"]
                            + argv, stdout=handle, stderr=subprocess.STDOUT, env=env,
                            start_new_session=True)


def stop_stack(proc, events):
    """SIGINT -> 5 s -> SIGTERM to the process group -> per-PID cleanup (SCRIPT_GUIDELINE 4.6)."""
    if proc is None:
        return
    sid = proc.pid
    steps = []
    try:
        os.killpg(sid, signal.SIGINT)
        steps.append("SIGINT")
    except ProcessLookupError:
        pass
    for _ in range(50):
        if proc.poll() is not None:
            break
        time.sleep(0.1)
    if proc.poll() is None:
        try:
            os.killpg(sid, signal.SIGTERM)
            steps.append("SIGTERM group")
        except ProcessLookupError:
            pass
        for _ in range(30):
            if proc.poll() is not None:
                break
            time.sleep(0.1)
    left = []
    for line in subprocess.run(["ps", "-eo", "pid,sid"], capture_output=True,
                               text=True).stdout.splitlines()[1:]:
        pid, s = (int(x) for x in line.split())
        if s == sid:
            left.append(pid)
    for pid in left:
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    if left:
        time.sleep(2)
        for pid in left:
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        steps.append(f"per-PID {len(left)}")
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        pass
    events.append({"event": "stack stopped", "steps": steps})


def died_nodes(logpath, offset):
    """New 'process has died' lines since offset -> (stack_failure, sim_failure, new offset)."""
    try:
        with open(logpath, errors="replace") as handle:
            handle.seek(offset)
            text = handle.read()
            offset = handle.tell()
    except FileNotFoundError:
        return None, None, offset
    stack = sim = None
    for line in text.splitlines():
        if "process has died" not in line:
            continue
        name = line.split("[", 3)[2].split("]")[0] if line.count("[") >= 2 else line
        if "bridge" in name or "carla_spawn" in name:
            sim = sim or f"{name} died"
        elif any(n in name for n in STACK_NODES):
            stack = stack or f"{name} died"
    return stack, sim, offset


# ── world helpers ─────────────────────────────────────────────────────────────

def count_actors(world):
    a = world.get_actors()
    return (len(a.filter("vehicle.*")), len(a.filter("sensor.*")), len(a.filter("walker.*")))


def cleanup_world(client, world, events, bridge_running=False):
    """Remove every vehicle / sensor / walker (none belong to the map) and leave the world
    asynchronous if no bridge runs. Returns the counts found before."""
    settings = world.get_settings()
    if settings.synchronous_mode and not bridge_running:
        settings.synchronous_mode = False
        settings.fixed_delta_seconds = None
        world.apply_settings(settings)
        events.append({"event": "recovered asynchronous mode (no bridge running)"})
    time.sleep(0.5)
    world.wait_for_tick(10.0)
    actors = world.get_actors()
    found = count_actors(world)
    ids = [a.id for a in actors if a.type_id.split(".")[0] in ("vehicle", "sensor", "walker")]
    sensors = [a for a in actors if a.type_id.startswith("sensor.")]
    for s in sensors:
        try:
            s.stop()
        except RuntimeError:
            pass
    if ids:
        client.apply_batch_sync([carla.command.DestroyActor(i) for i in ids], False)
    for _ in range(5):
        world.wait_for_tick(10.0)
    return found


# ── progress page ─────────────────────────────────────────────────────────────

def write_progress(args, state):
    if getattr(args, "steps_file", "") and os.path.exists(args.steps_file):
        try:
            steps = json.load(open(args.steps_file))
            state["steps"] = steps.get("steps", []) if isinstance(steps, dict) else steps
            if isinstance(steps, dict):
                state["stage"] = steps.get("stage", "")
        except (OSError, ValueError):
            pass
    path_json = os.path.join(args.progress_dir, "progress.json")
    with open(path_json, "w") as handle:
        json.dump(state, handle, indent=1, default=str)
    data = json.dumps(state, default=str)
    html = """<!doctype html><html><head><meta charset="utf-8"><meta http-equiv="refresh" content="7">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>Eval progress</title>
<style>body{font:14px system-ui,sans-serif;margin:16px;background:#fafafa;color:#222}
table{border-collapse:collapse;margin:8px 0}td,th{border:1px solid #ccc;padding:3px 8px;text-align:left}
.stale{background:#c00;color:#fff;font-size:28px;padding:12px;font-weight:bold}h1{font-size:20px}
.muted{color:#666}</style></head><body><div id="stale"></div><h1>Evaluation progress</h1>
<div id="main"></div><script>
const S = """ + data + """;
const upd = new Date(S.updated_iso), age = (Date.now() - upd.getTime()) / 60000;
if (age > 25) document.getElementById('stale').innerHTML =
  '<div class="stale">멈춤 — last update ' + age.toFixed(0) + ' min ago</div>';
let h = '';
if (S.stage) h += '<p style="font-size:18px">단계: <b>' + S.stage + '</b></p>';
h += '<p>Phase <b>' + S.phase + '</b> &middot; deadline ' + S.deadline + ' (' + S.remaining + ' left)'
  + ' &middot; expected end <b>' + S.expected_end + '</b> &middot; server restarts ' + S.server_restarts
  + ' &middot; last update ' + S.updated + '</p>';
if (S.total_all !== undefined) h += '<p style="font-size:18px">완료 <b>' + S.total_done + ' / ' + S.total_all + '</b> 에피소드</p>';
if (S.running) {
  const el = (Date.now() - new Date(S.running.start_iso).getTime()) / 1000;
  h += '<p style="font-size:18px;background:#eef;padding:6px">지금: <b>' + S.running.config + '</b> &middot; ' + S.running.arm
    + ' &middot; repeat ' + S.running.repeat + (S.running.try ? ' (try ' + S.running.try + ')' : '')
    + ' &middot; 시작 ' + S.running.start + ' &middot; 경과 <b>' + Math.floor(el / 60) + ' 분 ' + Math.floor(el % 60) + ' 초</b></p>';
}
if (S.success) { h += '<p>planner별 누적 성공: '; for (const [a, n] of Object.entries(S.success)) h += '<b>' + a + '</b> ' + n + ' &nbsp; '; h += '</p>'; }
if (S.last_error) h += '<p style="color:#a00">마지막 오류: ' + S.last_error + '</p>';
if (S.steps && S.steps.length) {
  h += '<h2 style="font-size:16px">Steps</h2><table><tr><th>step</th><th>status</th><th>detail</th></tr>';
  for (const st of S.steps) h += '<tr><td>' + st.step + '</td><td>' + st.status + '</td><td class="muted">' + st.detail + '</td></tr>';
  h += '</table>';
}
h += '<table><tr><th>Arm</th><th>done / total</th>';
for (const l of S.labels) h += '<th>' + l + '</th>';
h += '</tr>';
for (const [arm, a] of Object.entries(S.arms)) {
  h += '<tr><td>' + arm + (a.excluded ? ' (set aside)' : '') + '</td><td>' + a.done + ' / ' + a.total + '</td>';
  for (const l of S.labels) h += '<td>' + (a.labels[l] || 0) + '</td>';
  h += '</tr>';
}
h += '</table>';
if (S.phases && S.phases.length) {
  h += '<h2 style="font-size:16px">Phases (done / total per arm)</h2><table><tr><th>phase</th>';
  const armsList = Object.keys(S.phases[0].arms);
  for (const a of armsList) h += '<th>' + a + '</th>';
  h += '</tr>';
  for (const ph of S.phases) {
    h += '<tr><td>' + ph.name + (ph.name === S.phase ? ' &larr; now' : '') + '</td>';
    for (const a of armsList) { const x = ph.arms[a]; h += '<td>' + x.done + ' / ' + x.total + '</td>'; }
    h += '</tr>';
  }
  h += '</table>';
}
if (S.decisions && S.decisions.length) {
  h += '<h2 style="font-size:16px">Run decisions</h2><ul>';
  for (const d of S.decisions) h += '<li>' + d + '</li>';
  h += '</ul>';
}
h += '<h2 style="font-size:16px">Last 10 episodes</h2><table><tr><th>time</th><th>config</th><th>arm</th><th>rep</th><th>label</th><th>wall s</th><th>notes</th></tr>';
for (const e of S.recent) h += '<tr><td>' + e.time + '</td><td>' + e.config + '</td><td>' + e.arm
  + '</td><td>' + e.repeat + '</td><td>' + e.label + '</td><td>' + e.wall + '</td><td class="muted">' + e.notes + '</td></tr>';
h += '</table>';
document.getElementById('main').innerHTML = h;
</script></body></html>"""
    with open(os.path.join(args.progress_dir, "progress.html"), "w") as handle:
        handle.write(html)


# ── one episode ───────────────────────────────────────────────────────────────

def planner_alive(ep_dir):
    """Did the planner publish commands during the episode? (rl_planner / sampling_planner status
    lines in launch.log; "first control at" = the legacy C++ planner, removed 2026-11-22)"""
    try:
        text = open(os.path.join(ep_dir, "launch.log"), errors="replace").read()
    except FileNotFoundError:
        return False
    return ("a_policy=" in text) or ("first control at" in text) or ("sampling state=" in text)


def label_group(label):
    return "COLLISION" if label.startswith("COLLISION") else label


def run_episode(args, server, cfg, arm_name, arm, common, repeat, rerun, versions, geo, logpath):
    sc_path = os.path.join(args.scenario_dir, f"{cfg['scenario_id']}.yaml")
    sc = yaml.safe_load(open(sc_path))
    params = json.loads(cfg["params_json"])
    episode_id = f"{cfg['config_id']}__{arm_name}__r{repeat}" + (f"__x{rerun}" if rerun else "")
    while os.path.exists(os.path.join(args.out, episode_id)):    # never overwrite an episode
        episode_id += "_b"
    ep_dir = os.path.join(args.out, episode_id)
    os.makedirs(ep_dir, exist_ok=True)
    events, notes = [], []
    t_wall = time.time()
    row = {c: "" for c in COLUMNS}
    row.update(run_id=args.run_id, episode_id=episode_id, config_id=cfg["config_id"],
               scenario_id=cfg["scenario_id"], family=cfg["family"], arm=arm_name,
               checkpoint=arm.get("checkpoint") or arm.get("args", {}).get("rl_checkpoint", ""), repeat_idx=repeat, params_json=cfg["params_json"],
               rerun_count=rerun, stack_version=versions["stack"], harness_version=versions["harness"],
               xodr_sha256=versions["xodr"], graph_sha256=versions["graph"])
    meta = {"episode_id": episode_id, "start": now().isoformat(), "launch_args": None}
    proc = director = judge = None
    client = None
    video = None
    try:
        if not server.ensure():
            raise RuntimeError("CARLA server not available after restart")
        rss = server.rss_gb()
        meta["server_rss_gb_start"] = round(rss, 2) if rss is not None else None
        client = server.client(20.0)
        world = client.get_world()
        found = cleanup_world(client, world, events)
        if any(found):
            events.append({"event": "leftover actors removed before start", "counts": found})
        if any(count_actors(world)):
            return finish_sim_error(row, "actor count not zero after cleanup", events, ep_dir, meta,
                                    t_wall)
        director = Director(carla, world, sc, params, geo, args.scenario_dir, events)
        director.no_parked = args.no_parked
        err = director.spawn_scene()
        if err:
            return finish_sim_error(row, err, events, ep_dir, meta, t_wall)
        if director.parked_failed:
            notes.append(f"{director.parked_failed} parked cars failed to spawn")
        for _ in range(10):
            world.wait_for_tick(10.0)
        rec = os.path.join(ep_dir, "recording.log")
        client.start_recorder(rec, True)
        meta["recorder"] = rec
        st = sc["ego"]["start"]
        road = world.get_map().get_waypoint(carla.Location(x=float(st["x"]), y=-float(st["y"])))
        argv = launch_args(common, arm, sc, road.transform.location.z + 0.3, args.scenario_dir)
        if arm.get("args", {}).get("planner") == "rl" and args.rl_record:
            # every policy decision (a_policy before / a after the TTC projection) -> npy on shutdown
            argv.append(f"rl_record:={os.path.join(ep_dir, 'rl_decisions.npy')}")
        meta["launch_args"] = argv
        launch_log = os.path.join(ep_dir, "launch.log")
        proc = start_stack(argv, launch_log)
        ego = wait_for_ego(world, EGO_ROLE, 90.0)
        if ego is None:
            return finish_sim_error(row, "no ego within 90 s of the launch", events, ep_dir, meta,
                                    t_wall, proc, director, client)
        if args.record_video:
            from episode_video import EpisodeVideo
            w, h = (int(v) for v in args.video_size.lower().split("x"))
            video = []
            for view in [v for v in args.video_views.split(",") if v]:
                cam = EpisodeVideo(carla, world, ego, ep_dir, size=(w, h), back=args.video_back,
                                   up=args.video_up, pitch=args.video_pitch, view=view)
                cam.start()
                video.append(cam)
        sync_ok = False
        for _ in range(60):
            s = world.get_settings()
            if s.synchronous_mode and abs((s.fixed_delta_seconds or 0) - 0.05) < 1e-6:
                sync_ok = True
                break
            time.sleep(0.5)
        if not sync_ok:
            return finish_sim_error(row, "world not synchronous 0.05 s after the launch", events,
                                    ep_dir, meta, t_wall, proc, director, client)
        seg = resolve(sc["segment"], params)
        line = seg["end_line"]
        segment = R.Segment(seg["length_m"],
                            R.Line(line["x"], line["y"], line["yaw_deg"], line["half_width_m"]),
                            frozenset(seg["allowed_roads"]),
                            t_max_extra_s=float(seg.get("t_max_extra_s") or 0.0),
                            general=bool(seg.get("general")))
        judge = JudgeClient(carla, world, ego, segment,
                            (seg["expected_exit"]["road_id"], seg["expected_exit"]["lane_id"]),
                            ep_dir, extra_drivable_lanes=seg.get("extra_drivable_lanes") or [],
                            drivable_types=[t for t in args.drivable_types.split(",") if t])
        judge.events[:0] = events          # scene events first; the director writes here too
        director.events = judge.events
        events = []                        # teardown events (events_teardown.json)
        judge.start()
        wall_cap = 120.0 + 4.0 * judge.judge.t_max_s
        if segment.general:            # runs to STALL / TIMEOUT_CAP, not T_max
            wall_cap = 120.0 + 1.5 * judge.judge.cap_s
        offset = [0]
        sim_t = {"first": None, "last": None}
        wall0 = time.time()

        def external():
            stack, sim, offset[0] = died_nodes(launch_log, offset[0])
            if proc.poll() is not None:
                sim = sim or f"launch exited ({proc.returncode})"
            if time.time() - wall0 > wall_cap:
                sim = sim or f"wall-clock cap {wall_cap:.0f} s"
            if STOP["now"]:
                sim = sim or "stopped by the operator (signal)"
            return stack, sim

        def each_tick(snapshot):
            t = snapshot.timestamp.elapsed_seconds
            sim_t["first"] = t if sim_t["first"] is None else sim_t["first"]
            sim_t["last"] = t
            director.step(snapshot, ego, judge.judge.t0)

        verdict = judge.run(external, each_tick)
        wall_run = time.time() - wall0
        if video is not None:
            for cam in video:
                cam.stop_camera()
            meta["video"] = {cam.view: cam.stop() for cam in video}
            video = None
        try:
            client.stop_recorder()
        except RuntimeError:
            pass
        judge.finish()
        summary = judge.summary()
        row.update({k: summary.get(k, "") for k in COLUMNS if k in summary})
        row["label"] = verdict.label
        row["dt_actual_s"] = director.dt_actual
        if sim_t["first"] is not None and wall_run > 0:
            meta["rtf"] = round((sim_t["last"] - sim_t["first"]) / wall_run, 3)
        speeds = [float(r["v"]) for r in judge.rows if r["v"] != "" and float(r["v"]) > 1.0]
        meta["cruise_speed_mps"] = round(statistics.median(speeds), 2) if speeds else ""
        meta["verdict_reason"] = verdict.reason
        notes.append(verdict.reason)
        if judge.judge.contact is not None:          # flag only, checked in the video (user 12-01)
            at, other = judge.judge.contact
            meta["box_contact"] = {"at_s": at, "type": other, "held_s": round(judge.judge.contact_s, 2)}
            notes.append(f"CHECK VIDEO: box contact with {other} at {at:.1f} s "
                         f"({judge.judge.contact_s:.2f} s, no collision-sensor event)")
    except Exception as exc:                                  # noqa: BLE001
        notes.append(f"harness exception: {exc!r}")
        log(traceback.format_exc(), logpath)
        row["label"] = "SIM_ERROR"
        with open(os.path.join(ep_dir, "exception.txt"), "w") as handle:
            handle.write(traceback.format_exc())
    finally:
        if video is not None:
            try:
                for cam in video:
                    cam.stop_camera()
                meta["video"] = {cam.view: cam.stop() for cam in video}
            except Exception as exc:                          # noqa: BLE001
                meta["video"] = f"stop failed: {exc!r}"
        rss = server.rss_gb()
        meta["server_rss_gb_end"] = round(rss, 2) if rss is not None else None
        teardown(proc, director, client, events, meta, ep_dir, judge)
    row["notes"] = "; ".join(n for n in notes if n)[:400]
    row["wall_time_s"] = round(time.time() - t_wall, 1)
    with open(os.path.join(ep_dir, "meta.json"), "w") as handle:
        json.dump({**meta, "row": row}, handle, indent=1, default=str)
    return row, meta


def teardown(proc, director, client, events, meta, ep_dir, judge):
    stop_stack(proc, events)
    if director is not None and client is not None:
        try:
            director.destroy(client)
        except RuntimeError:
            pass
    leak = None
    if client is not None:
        try:
            world = client.get_world()
            time.sleep(1.0)
            world.wait_for_tick(10.0)
            leak = count_actors(world)
            cleanup_world(client, world, events)
        except RuntimeError as exc:
            leak = f"unknown ({exc})"
    meta["actors_after_stop"] = leak
    if judge is None:
        with open(os.path.join(ep_dir, "events.json"), "w") as handle:
            json.dump(events, handle, indent=1)
    else:
        with open(os.path.join(ep_dir, "events_teardown.json"), "w") as handle:
            json.dump(events, handle, indent=1)


def finish_sim_error(row, reason, events, ep_dir, meta, t_wall, proc=None, director=None,
                     client=None):
    row["label"] = "SIM_ERROR"
    row["pre_t0"] = True
    row["notes"] = reason
    events.append({"event": "verdict", "label": "SIM_ERROR", "reason": reason})
    teardown(proc, director, client, events, meta, ep_dir, None)
    row["wall_time_s"] = round(time.time() - t_wall, 1)
    with open(os.path.join(ep_dir, "meta.json"), "w") as handle:
        json.dump({**meta, "row": row}, handle, indent=1, default=str)
    return row, meta


# ── batch ─────────────────────────────────────────────────────────────────────

class Phase:
    """One config list in one results folder (episodes.csv), resumable."""

    def __init__(self, name, configs_path, set_name, out, hash_file=""):
        self.name, self.out, self.set = name, out, set_name
        if set_name in ("test", "test_ext", "general"):
            hfile = hash_file or configs_path + ".sha256"
            want = open(hfile).read().split()[0]
            if sha256_file(configs_path) != want:
                sys.exit(f"{configs_path} does not match {hfile}: refusing to run")
        with open(configs_path) as handle:
            self.configs = list(csv.DictReader(handle))
        if any(r["set"] != set_name for r in self.configs):
            sys.exit(f"{configs_path} holds rows outside set {set_name}: refusing to run")
        self.configs.sort(key=lambda r: int(r["order"]))
        os.makedirs(out, exist_ok=True)
        self.ep_csv = os.path.join(out, "episodes.csv")
        self.done = {}
        if os.path.exists(self.ep_csv):
            for r in csv.DictReader(open(self.ep_csv)):
                self.done.setdefault((r["config_id"], r["arm"], int(r["repeat_idx"])), []).append(r)

    def final(self, key):
        rows = self.done.get(key, [])
        return bool(rows) and (rows[-1]["label"] != "SIM_ERROR" or len(rows) >= 3
                               or "policy stall" in rows[-1].get("notes", ""))

    def last(self, key):
        rows = self.done.get(key, [])
        return rows[-1] if rows else None

    def append(self, row):
        new = not os.path.exists(self.ep_csv)
        with open(self.ep_csv, "a", newline="") as handle:
            w = csv.DictWriter(handle, fieldnames=COLUMNS)
            if new:
                w.writeheader()
            w.writerow(row)
        self.done.setdefault((row["config_id"], row["arm"], int(row["repeat_idx"])), []).append(row)


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--configs", required=True)
    p.add_argument("--set", required=True, help="test / dev / e1: rows of this set only")
    p.add_argument("--phase", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--arms", default="A2,A1,A0")
    p.add_argument("--repeat-from", type=int, default=0)
    p.add_argument("--repeat-count", type=int, default=1)
    p.add_argument("--repeat1-check", type=int, default=0,
                   help="after repeat 0: run repeat 1; after this many configs, if A1/A2 labels "
                        "and judge-line times (<= 0.05 s) are unchanged, only A0 for the rest")
    p.add_argument("--ext-configs", default="", help="then this list (repeat 0) until the deadline")
    p.add_argument("--ext-out", default="")
    p.add_argument("--deadline", required=True, help="no new episode after this (KST, ISO)")
    p.add_argument("--final-deadline", default="")
    p.add_argument("--port", type=int, default=3000)
    p.add_argument("--server-windowed", action="store_true",
                   help="a restarted CARLA server opens a window (no -RenderOffScreen) on --display, "
                        "so the user can watch")
    p.add_argument("--display", default=":1")
    p.add_argument("--window-geometry", default="1600x900+0+193", help="WxH+X+Y of the server window")
    p.add_argument("--redo-labels", default="", help="with --redo: only (config, arm) rows whose "
                   "last label is in this comma list are run again")
    p.add_argument("--redo-reason", default="after the shoulder spawn fix")
    p.add_argument("--drivable-types", default="Driving,Shoulder,Parking",
                   help="lane types the judge counts as drivable (OFFROAD = a corner on none of them; "
                        "Sidewalk is never in it). Overnight J / O / test_ext ran with Driving only")
    p.add_argument("--record-video", action="store_true",
                   help="videos per episode (--video-views): 20 fps sim-time cameras following the ego")
    p.add_argument("--video-views", default="chase,top,top_far",
                   help="comma list of camera views (episode_video.VIEWS: chase, top, top_far); "
                        "chase -> video.mp4, others -> video_<view>.mp4")
    p.add_argument("--video-size", default="1280x720")
    p.add_argument("--video-back", type=float, default=7.5, help="camera behind the ego [m]")
    p.add_argument("--video-up", type=float, default=5.0, help="camera above the ego [m]")
    p.add_argument("--video-pitch", type=float, default=6.0,
                   help="camera pitch [deg], added to the spring arm look at the ego (CARLA example: +8)")
    p.add_argument("--no-parked", action="store_true",
                   help="spawn no parked cars (the scenario's parked lists stay; events `scene` shows 0)")
    p.add_argument("--only", action="append", default=[],
                   help="regex on config_id (repeatable): run only the matching configs, e.g. "
                        "--only '^P06__' --only 'J74_J1__dt=0,'")
    p.add_argument("--skip", action="append", default=[],
                   help="SCENARIO:ARM,ARM - not run in this batch (e.g. G4:A1,A2)")
    p.add_argument("--defer-scenarios", default="",
                   help="comma list of scenario ids run after all other configs, in this order "
                        "(each with its repeats), e.g. LOOP,G8")
    p.add_argument("--set-arg", action="append", default=[],
                   help="launch argument override key=value for every arm (e.g. follow_spectator=true)")
    p.add_argument("--steps-file", default="",
                   help="JSON list [{step, status, detail}] shown at the top of the progress page")
    p.add_argument("--rl-record", action="store_true",
                   help="RL arms: save every decision to <episode>/rl_decisions.npy (rl_record:=)")
    p.add_argument("--scenario-dir", default=SCEN_DIR,
                   help="scenario YAMLs (eval/scenarios; the general set: scenarios/general_legacy)")
    p.add_argument("--server-dir", default=os.environ.get("SNU_TAXI_CARLA_DIR") or os.path.expanduser(
        "~/carla/carla-source/Dist/CARLA_Shipping_294096e-dirty_maps-snu_eng_upper_stock-none_fps-10_"
        "20261130-141519_v3.3/LinuxNoEditor"),
                   help="packaged CARLA v3.3 (folder with CarlaUE4.sh); default $SNU_TAXI_CARLA_DIR")
    p.add_argument("--server-pid", type=int, default=0)
    p.add_argument("--server-rss-limit-gb", type=float, default=16.0,
                   help="restart the CARLA server before an episode when it holds more memory than this")
    p.add_argument("--progress-dir", default=sg.RESULTS)
    p.add_argument("--hash-file", default="")
    p.add_argument("--redo", default="", help="comma list of config_ids whose repeat-0 rows are "
                   "run again (harness fix after freeze; the new row is appended and counts)")
    args = p.parse_args()
    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)
    os.makedirs(args.out, exist_ok=True)
    logpath = os.path.join(args.out, "run_batch.log")
    deadline = dt.datetime.fromisoformat(args.deadline).replace(tzinfo=KST)
    final = dt.datetime.fromisoformat(args.final_deadline).replace(tzinfo=KST) \
        if args.final_deadline else deadline

    main_phase = Phase(args.phase, args.configs, args.set, args.out, args.hash_file)
    redo = [c for c in args.redo.split(";") if c]
    for cid in redo:
        for a_ in args.arms.split(","):
            key = (cid, a_, 0)
            rows_ = main_phase.done.get(key, [])
            if args.redo_labels and (not rows_ or rows_[-1]["label"] not in args.redo_labels.split(",")):
                continue                           # only rows with these labels are run again
            if rows_ and not any("redo" in r.get("notes", "") for r in rows_):
                main_phase.done[key] = []          # in memory only: episodes.csv keeps every row
    ext_phase = Phase("test_ext", args.ext_configs, "test_ext", args.ext_out) \
        if args.ext_configs else None
    common = yaml.safe_load(open(os.path.join(HERE, "common_args.yaml")))["args"]
    common["carla_port"] = args.port       # the stack connects to the server this run uses
    for kv in args.set_arg:
        k, _, v = kv.partition("=")
        common[k] = v
    arms_all = yaml.safe_load(open(os.path.join(HERE, "arms.yaml")))["arms"]
    arm_names = [a for a in args.arms.split(",") if a]
    for a in list(arm_names):
        ck = arms_all[a].get("checkpoint_path")
        if ck and not os.path.isabs(ck):
            ck = os.path.join(TERM, ck)                 # relative to the workspace root
        if ck and not os.path.exists(ck):
            log(f"arm {a}: checkpoint {ck} missing - left out", logpath)
            arm_names.remove(a)
    if not arm_names:
        raise SystemExit(f"no arm left to run (--arms {args.arms}); see {logpath}")
    versions = {
        "stack": tree_hash(os.path.join(TERM, "src"), [
            "carla_snu_taxi_project/src/snu_taxi_bringup/**/*.py",
            "carla_snu_taxi_project/src/snu_taxi_bringup/config/*.yaml",
            "snu_taxi_actuation/**/*.py", "snu_taxi_rl_planner/**/*.py",
            "snu_taxi_sampling_planner/snu_taxi_sampling_planner/*.py",
            "carla_snu_taxi_project/src/snu_taxi_lower_controller/**/*.cpp",
            "carla_snu_taxi_project/src/snu_taxi_lower_controller/**/*.hpp",
            # GT object relay (/perception/objects) lives in the detection node
            "snu_taxi_perception/perception/detection/**/*.cpp",
            "snu_taxi_perception/perception/detection/**/*.hpp"]),
        "harness": tree_hash(HERE, ["*.py", "*.yaml"]),
    }
    server = Server(args, logpath)
    xodr = sg.find_xodr()
    if xodr is None:                  # no editor tree (e.g. a teammate's machine): ask the server
        if not os.path.isfile(os.path.join(args.server_dir, "CarlaUE4.sh")) and not server.port_open():
            raise SystemExit(f"no CARLA server on port {args.port} and no CarlaUE4.sh in {args.server_dir}"
                             " (set --server-dir or SNU_TAXI_CARLA_DIR)")
        if not server.ensure():
            raise SystemExit("CARLA server did not come up; cannot fetch the map OpenDRIVE")
        xodr = sg.fetch_xodr(server.client(60.0))
        log(f"map OpenDRIVE fetched from the server -> {xodr}", logpath)
    versions["xodr"], versions["graph"] = sg.sha256(xodr), sg.sha256(sg.GRAPH)
    geo = sg.Geo(xodr)
    recent, walls = [], []
    excluded = set()
    # plan: (label, phase, repeat, arms) in order
    plan = []
    plan_filter = {}                 # phase label -> scenario ids it runs (None = all)
    deferred = [x for x in args.defer_scenarios.split(",") if x]
    for r in range(args.repeat_from, args.repeat_from + args.repeat_count):
        lab = f"{args.phase} repeat {r}"
        plan.append((lab, main_phase, r, list(arm_names)))
        plan_filter[lab] = ("not", set(deferred)) if deferred else None
    for sid in deferred:             # user 2026-11-18: LOOP after every segment config, G8 last
        for r in range(args.repeat_from, args.repeat_from + args.repeat_count):
            lab = f"{args.phase} {sid} repeat {r}"
            plan.append((lab, main_phase, r, list(arm_names)))
            plan_filter[lab] = ("only", {sid})
    if args.repeat1_check:
        plan.append((f"{args.phase} repeat 1", main_phase, 1, list(arm_names)))
    if ext_phase:
        plan.append(("test_ext", ext_phase, 0, list(arm_names)))
    state = {"phase": plan[0][0], "labels": LABELS, "deadline": f"{final:%H:%M}", "arms": {},
             "recent": [], "phases": []}
    decisions = []
    success = {a: 0 for a in arm_names}
    for rows_ in main_phase.done.values():           # resume: count what is already final
        if rows_ and rows_[-1]["label"] == "SUCCESS":
            success[rows_[-1]["arm"]] = success.get(rows_[-1]["arm"], 0) + 1
    last_error = {"text": ""}

    only = [re.compile(x) for x in args.only]

    def runs(label, cfg, rep):
        if only and not any(o.search(cfg["config_id"]) for o in only):
            return False
        f = plan_filter.get(label)
        if f is not None and ((f[0] == "not" and cfg["scenario_id"] in f[1])
                              or (f[0] == "only" and cfg["scenario_id"] not in f[1])):
            return False
        return not (cfg.get("repeats") and rep >= int(cfg["repeats"]))

    def refresh(current, running=None):
        state["phase"] = current
        rows_pp = []
        left = 0
        for label, ph, rep, arms in plan:
            per = {}
            for a in arm_names:
                mine = [c for c in ph.configs if runs(label, c, rep)
                        and a not in skip.get(c["scenario_id"], ())]
                done_n = sum(1 for c in mine if ph.final((c["config_id"], a, rep)))
                total = len(mine) if a in arms else 0
                labels = {}
                for c in mine:
                    row = ph.last((c["config_id"], a, rep))
                    if row:
                        g = label_group(row["label"])
                        labels[g] = labels.get(g, 0) + 1
                per[a] = {"done": done_n, "total": total, "labels": labels,
                          "excluded": a in excluded and label == current}
                left += max(0, total - done_n)
            rows_pp.append({"name": label, "arms": per})
        state["phases"] = rows_pp
        cur = next((r for r in rows_pp if r["name"] == current), rows_pp[0])
        mean_wall = statistics.mean(walls[-20:]) if walls else 90.0
        state.update(arms=cur["arms"], recent=recent[-10:][::-1], server_restarts=server.restarts,
                     updated=f"{now():%H:%M:%S}", updated_iso=now().isoformat(),
                     remaining=str(final - now()).split(".")[0],
                     expected_end=f"{now() + dt.timedelta(seconds=left * mean_wall):%H:%M}",
                     decisions=decisions, running=running, success=success,
                     last_error=last_error["text"],
                     total_done=sum(r["arms"][a]["done"] for r in rows_pp for a in arm_names),
                     total_all=sum(r["arms"][a]["total"] for r in rows_pp for a in arm_names))
        write_progress(args, state)

    def sim_error_share(ph, arm, rep):
        rows = [ph.last((c["config_id"], arm, rep)) for c in ph.configs]
        rows = [r for r in rows if r]
        n = len(rows)
        bad = sum(r["label"] == "SIM_ERROR" and "policy stall" not in r.get("notes", "") for r in rows)
        return n, (bad / n if n else 0.0)

    skip = {}
    for item in args.skip:                    # "G4:A1,A2" -> skip these arms on that scenario
        sid, _, arms_ = item.partition(":")
        skip.setdefault(sid, set()).update(x for x in arms_.split(",") if x)

    def run_config(label, ph, cfg, rep, arms):
        for a in arms:
            if a in excluded or STOP["now"]:
                continue
            if a in skip.get(cfg["scenario_id"], ()):
                continue                      # user 2026-11-18 17:26: G4 A1/A2 skipped for now
            key = (cfg["config_id"], a, rep)
            if ph.final(key):
                continue
            if now() >= deadline:
                return False
            tries = len(ph.done.get(key, []))
            while True:
                args.out, args.run_id = ph.out, os.path.basename(os.path.normpath(ph.out))
                log(f"[{label}] {cfg['config_id']} {a} r{rep} try {tries}", logpath)
                refresh(label, {"config": cfg["config_id"], "arm": a, "repeat": rep, "try": tries,
                                "start_iso": now().isoformat(), "start": f"{now():%H:%M:%S}"})
                row, meta = run_episode(args, server, cfg, a, arms_all[a], common, rep, tries,
                                        {**versions}, geo, logpath)
                if cfg["config_id"] in redo and rep == 0:
                    row["notes"] = (f"redo ({args.redo_reason}); " + row["notes"])[:400]
                stall = (row["label"] == "SIM_ERROR" and "no throttle within" in row["notes"]
                         and planner_alive(os.path.join(ph.out, row["episode_id"])))
                if stall:
                    row["notes"] = ("no t0 with the planner running (policy stall); not re-run; "
                                    + row["notes"])[:400]
                ph.append(row)
                if row["label"] == "SUCCESS":
                    success[a] = success.get(a, 0) + 1
                if row["label"] in ("SIM_ERROR", "STACK_FAIL"):
                    last_error["text"] = f"{now():%H:%M} {cfg['config_id']} {a}: {row['notes'][:160]}"
                walls.append(float(row["wall_time_s"] or 0))
                recent.append({"time": f"{now():%H:%M}", "config": cfg["config_id"], "arm": a,
                               "repeat": rep, "label": row["label"], "wall": row["wall_time_s"],
                               "notes": row["notes"][:80]})
                log(f"  -> {row['label']} ({row['wall_time_s']} s) {row['notes'][:120]}", logpath)
                refresh(label)
                tries += 1
                if row["label"] != "SIM_ERROR" or stall or tries >= 3 or now() >= deadline \
                        or STOP["now"]:
                    break
            n, share = sim_error_share(ph, a, rep)
            if n >= 10 and share > 0.10 and a not in excluded:
                excluded.add(a)
                log(f"arm {a} set aside: SIM_ERROR {share:.0%} of {n}", logpath)
                decisions.append(f"{now():%H:%M} {label}: arm {a} set aside (SIM_ERROR {share:.0%} of {n})")
                refresh(label)
        return now() < deadline

    def same(ph, cid, arm):
        r0, r1 = ph.last((cid, arm, 0)), ph.last((cid, arm, 1))
        if not r0 or not r1 or r0["label"] != r1["label"]:
            return False
        try:
            return abs(float(r0["duration_s"]) - float(r1["duration_s"])) <= 0.05
        except ValueError:
            return r0["duration_s"] == r1["duration_s"]

    log(f"start: plan {[p_[0] for p_ in plan]}, arms {arm_names}", logpath)
    for label, ph, rep, arms in plan:
        if STOP["now"] or now() >= deadline:
            break
        log(f"phase {label}: {len(ph.configs)} configs", logpath)
        refresh(label)
        restricted = False
        for k, cfg in enumerate(ph.configs):
            if not runs(label, cfg, rep):
                continue                     # general set: repeats per config; deferred LOOP / G8
            run_arms = ["A0"] if restricted else arms
            if not run_config(label, ph, cfg, rep, run_arms) or STOP["now"]:
                break
            if args.repeat1_check and rep == 1 and ph is main_phase and k + 1 == args.repeat1_check:
                first = [c["config_id"] for c in ph.configs[:args.repeat1_check]]
                learned = [a for a in ("A1", "A2") if a in arm_names]
                stable = all(same(ph, c, a) for c in first for a in learned)
                msg = (f"{now():%H:%M} repeat 1: A1/A2 {'unchanged' if stable else 'CHANGED'} on the "
                       f"first {args.repeat1_check} configs -> "
                       f"{'only A0 for the rest of repeat 1' if stable else 'all arms continue'}")
                decisions.append(msg)
                log(msg, logpath)
                restricted = stable
                state["repeat1_restricted"] = stable
        if excluded and now() < deadline and not STOP["now"]:
            retry = sorted(excluded)
            excluded.clear()
            log(f"retrying set-aside arms {retry}", logpath)
            for cfg in ph.configs:
                if not runs(label, cfg, rep):
                    continue
                if not run_config(label, ph, cfg, rep, retry):
                    break
        if rep == 1 and ph is main_phase:
            changed = {}
            for a in arm_names:
                changed[a] = sum(1 for c in ph.configs
                                 if ph.last((c["config_id"], a, 0)) and ph.last((c["config_id"], a, 1))
                                 and ph.last((c["config_id"], a, 0))["label"]
                                 != ph.last((c["config_id"], a, 1))["label"])
            msg = f"{now():%H:%M} repeat 1 vs 0, configs with a changed label: {changed}"
            decisions.append(msg)
            log(msg, logpath)
    refresh(state["phase"] + " (finished)")
    log("batch finished", logpath)


if __name__ == "__main__":
    main()
