"""Episode video in simulation time (run_batch --record-video, 2026-12-01).

An RGB camera on a CARLA spring arm (AttachmentType.SpringArmGhost: the engine lags it smoothly
behind the ego and never clips it into geometry) sends one image per synchronous tick (0.05 s).
A writer thread stores them as JPEG; at the end ffmpeg turns them into a 20 fps mp4, so the video
plays at real speed and stays smooth however slowly or unevenly the simulation ran in wall time.
The camera only observes: it never ticks and changes nothing in the scene.

Several views can record at once (--video-views, one camera each, video_<view>.mp4); VIEWS lists them.
The spring-arm view looks at the ego by itself (the given rotation is added); rigid ones keep the
given rotation in the ego frame. Low side views (cine, 12-01 views test) were dropped by the user.
"""

from __future__ import annotations

import glob
import os
import queue
import shutil
import subprocess
import threading

import numpy as np
from PIL import Image

FPS = 20                                    # one image per 0.05 s tick

# name: (x forward, y right (CARLA), z up [m], pitch, yaw [deg], attachment, fov). "chase" takes its
# offsets from --video-back / -up / -pitch.
VIEWS = {
    "chase": None,                                                 # behind and above (12-01 default)
    # straight down, the ego left of the centre driving to the right: the 16:9 frame runs along the
    # road instead of across it (heading up showed mostly roadside trees, views test 12-01)
    "top": (10.0, 0.0, 34.0, -90.0, -90.0, "rigid", 70.0),         # 34 m up, about 48 m of road
    "top_far": (18.0, 0.0, 60.0, -90.0, -90.0, "rigid", 70.0),     # 60 m up, about 84 m (85 m: ego too small)
}


class EpisodeVideo:
    def __init__(self, carla, world, ego, ep_dir, size=(1280, 720), fov=90.0, back=7.5, up=5.0,
                 pitch=6.0, quality=92, view="chase"):
        self.carla, self.world, self.ego = carla, world, ego
        self.view = view
        tag = "" if view == "chase" else f"_{view}"            # chase keeps the 12-01 name video.mp4
        self.frames_dir = os.path.join(ep_dir, f"video{tag}_frames")
        self.out = os.path.join(ep_dir, f"video{tag}.mp4")
        spec = VIEWS[view]
        if spec is None:
            spec = (-back, 0.0, up, pitch, 0.0, "spring", fov)
        self.spec = spec
        self.size, self.fov = size, spec[6]
        self.quality = quality
        self.sensor = None
        self.q = queue.Queue(maxsize=400)
        self.writer = None
        self.count = 0
        self.dropped = 0

    def start(self):
        carla = self.carla
        os.makedirs(self.frames_dir, exist_ok=True)
        bp = self.world.get_blueprint_library().find("sensor.camera.rgb")
        bp.set_attribute("image_size_x", str(self.size[0]))
        bp.set_attribute("image_size_y", str(self.size[1]))
        bp.set_attribute("fov", str(self.fov))
        bp.set_attribute("sensor_tick", "0.0")
        bp.set_attribute("role_name", "eval_video")
        x, y, z, pitch, yaw, att, _ = self.spec
        tf = carla.Transform(carla.Location(x=x, y=y, z=z), carla.Rotation(pitch=pitch, yaw=yaw))
        kind = carla.AttachmentType.SpringArmGhost if att == "spring" else carla.AttachmentType.Rigid
        self.sensor = self.world.spawn_actor(bp, tf, attach_to=self.ego, attachment_type=kind)
        self.writer = threading.Thread(target=self._write, daemon=True)
        self.writer.start()
        self.sensor.listen(self._on_image)

    def _on_image(self, image):
        try:
            self.q.put_nowait((image.frame, bytes(image.raw_data), image.width, image.height))
        except queue.Full:
            self.dropped += 1

    def _write(self):
        while True:
            item = self.q.get()
            if item is None:
                return
            frame, raw, w, h = item
            bgra = np.frombuffer(raw, dtype=np.uint8).reshape(h, w, 4)
            Image.fromarray(bgra[:, :, 2::-1]).save(
                os.path.join(self.frames_dir, f"{frame:08d}.jpg"), quality=self.quality)
            self.count += 1

    def stop_camera(self):
        """Stop and destroy the camera (call for every view before stop(), so all videos end together)."""
        if self.sensor is not None:
            try:
                self.sensor.stop()
                self.sensor.destroy()
            except RuntimeError:
                pass
            self.sensor = None

    def stop(self):
        """Stop the camera if still running, write the mp4; returns a summary dict."""
        self.stop_camera()
        if self.writer is not None:
            self.q.put(None)
            self.writer.join(timeout=120.0)
            self.writer = None
        files = sorted(glob.glob(os.path.join(self.frames_dir, "*.jpg")))
        info = {"frames": len(files), "dropped": self.dropped, "video": None}
        if files:
            cmd = ["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(FPS), "-pattern_type", "glob",
                   "-i", os.path.join(self.frames_dir, "*.jpg"), "-c:v", "libx264", "-pix_fmt", "yuv420p",
                   "-crf", "20", self.out]
            res = subprocess.run(cmd, capture_output=True, text=True)
            if res.returncode == 0 and os.path.exists(self.out):
                info["video"] = self.out
                shutil.rmtree(self.frames_dir, ignore_errors=True)
            else:
                info["ffmpeg_error"] = res.stderr[-400:]
        return info
