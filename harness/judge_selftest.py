#!/usr/bin/env python3
"""Step-2 check of the judge, without the driving stack (SCRIPT_GUIDELINE section 9).

This is the only file in the harness that moves an ego, and it only moves the
ego it spawned itself (role_name judge_selftest_ego). It puts that ego into
three situations and checks the label:

  collision  throttle into a parked car                         -> COLLISION_VEHICLE
  static     throttle into a street barrier on the lane         -> COLLISION_STATIC
  offroad    set_target_velocity, sideways off the driving lane -> OFFROAD
  success    set_target_velocity, across the judge line         -> SUCCESS

The collision case uses throttle, not set_target_velocity: a vehicle pushed
with set_target_velocity makes no collision events in CARLA at all.
"""

import argparse
import os
import sys
import time

import carla

import judge_rules as R
from scenario_client import JudgeClient, map_xy, map_yaw, wait_for_ego

ROLE = "judge_selftest_ego"
SITE = dict(road_id=9, lane_id=-1, s=20.0)   # flat, straight for 150 m (ground projection)
LINE_AHEAD_M = 40.0


def ground_z(world, location):
    hit = world.ground_projection(
        carla.Location(location.x, location.y, location.z + 60.0), 200.0)
    return hit.location.z if hit else location.z


def spawn(world, blueprint_id, waypoint, role):
    blueprint = world.get_blueprint_library().find(blueprint_id)
    if role is not None:
        blueprint.set_attribute("role_name", role)
    tf = carla.Transform(waypoint.transform.location, waypoint.transform.rotation)
    tf.location.z = ground_z(world, tf.location) + 0.4
    return world.spawn_actor(blueprint, tf)


def run_case(client, world, name, out_root):
    carla_map = world.get_map()
    start = carla_map.get_waypoint_xodr(SITE["road_id"], SITE["lane_id"], SITE["s"])
    line_wp = start.next(LINE_AHEAD_M)[0]
    lx, ly = map_xy(line_wp.transform.location)
    segment = R.Segment(
        length_m=LINE_AHEAD_M,
        end_line=R.Line(lx, ly, yaw_deg=__import__("math").degrees(
            map_yaw(line_wp.transform.rotation))),
        allowed_roads=frozenset({SITE["road_id"]}))

    actors = []
    try:
        ego = spawn(world, "vehicle.snu.zoox", start, ROLE)
        actors.append(ego)
        if name == "collision":
            parked = spawn(world, "vehicle.tesla.model3", start.next(25.0)[0], "judge_selftest_parked")
            parked.apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
            actors.append(parked)
        if name == "static":
            actors.append(spawn(world, "static.prop.streetbarrier", start.next(25.0)[0], None))
        assert wait_for_ego(world, ROLE, 10.0) is not None, "ego did not appear"
        for _ in range(40):          # let the car settle on its wheels
            world.wait_for_tick(5.0)

        forward = start.transform.get_forward_vector()
        right = start.transform.get_right_vector()
        along, across = {"collision": (0.0, 0.0), "static": (0.0, 0.0),
                         "offroad": (3.0, 1.5), "success": (8.0, 0.0)}[name]
        target = carla.Vector3D(forward.x * along + right.x * across,
                                forward.y * along + right.y * across, 0.0)
        state = {"ticks": 0}

        def push(_snapshot):
            # The first ticks only watch: the judge must see a resting ego with no t0.
            state["ticks"] += 1
            if state["ticks"] == 60:
                ego.apply_control(carla.VehicleControl(
                    throttle=0.5 if name in ("collision", "static") else 0.3))
            if state["ticks"] >= 60 and name not in ("collision", "static"):
                ego.set_target_velocity(target)

        judge = JudgeClient(carla, world, ego, segment, (SITE["road_id"], SITE["lane_id"]),
                            os.path.join(out_root, name))
        judge.start()
        try:
            verdict = judge.run(each_tick=push)
        finally:
            judge.finish()
        return verdict, judge.summary()
    finally:
        for actor in actors:
            try:
                actor.destroy()
            except RuntimeError:
                pass
        for _ in range(10):
            world.wait_for_tick(5.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--cases", nargs="+",
                        default=["collision", "static", "offroad", "success"])
    args = parser.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(20.0)
    world = client.get_world()
    out_root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results",
                            time.strftime("selftest_%Y%m%d_%H%M%S"))
    expected = {"collision": R.COLLISION_VEHICLE, "static": R.COLLISION_STATIC,
                "offroad": R.OFFROAD, "success": R.SUCCESS}
    failed = 0
    for name in args.cases:
        verdict, summary = run_case(client, world, name, out_root)
        ok = verdict.label == expected[name]
        failed += not ok
        print(f"[{'ok' if ok else 'FAIL'}] {name}: {verdict.label} (expected {expected[name]}) "
              f"- {verdict.reason}\n"
              f"      t0 {summary['t0_sim']}, end {summary['t_end_sim']:.2f}, "
              f"frames missing {summary['frames_missing']}, "
              f"progress {summary['progress_m']:.1f} m, max speed {summary['max_speed_mps']:.1f}, "
              f"min dist {summary['min_dist_actor']}, other {summary['collision_other_type']!r}",
              flush=True)
    print(f"results: {os.path.normpath(out_root)}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
