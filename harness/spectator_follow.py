#!/usr/bin/env python3
"""Keep the server window's spectator behind the ego (viewing aid, 2026-11-30).

Moves only the spectator: it never ticks, never changes settings and never touches an actor, so
it does not affect the scene or the judge. Survives episodes: when the ego is gone it waits for
the next one (role_name ego_vehicle).

  spectator_follow.py --port 3000 [--back 12 --up 7 --pitch -20]
"""

import argparse
import math
import time

import carla


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=3000)
    ap.add_argument("--back", type=float, default=12.0)
    ap.add_argument("--up", type=float, default=7.0)
    ap.add_argument("--pitch", type=float, default=-20.0)
    a = ap.parse_args()
    while True:
        try:
            client = carla.Client("localhost", a.port)
            client.set_timeout(10.0)
            world = client.get_world()
            spectator = world.get_spectator()
            ego = None
            while True:
                world.wait_for_tick(10.0)
                if ego is None or not ego.is_alive:
                    ego = next((v for v in world.get_actors().filter("vehicle.*")
                                if v.attributes.get("role_name") == "ego_vehicle"), None)
                    if ego is None:
                        continue
                tf = ego.get_transform()
                yaw = math.radians(tf.rotation.yaw)
                loc = carla.Location(tf.location.x - a.back * math.cos(yaw),
                                     tf.location.y - a.back * math.sin(yaw),
                                     tf.location.z + a.up)
                spectator.set_transform(carla.Transform(
                    loc, carla.Rotation(pitch=a.pitch, yaw=tf.rotation.yaw)))
        except RuntimeError:
            time.sleep(3.0)                  # server restarting or between worlds: reconnect


if __name__ == "__main__":
    main()
