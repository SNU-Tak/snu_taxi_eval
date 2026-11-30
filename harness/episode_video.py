"""Episode video in simulation time (run_batch --record-video, 2026-12-01).

An RGB camera on a CARLA spring arm (AttachmentType.SpringArmGhost: the engine lags it smoothly
behind the ego and never clips it into geometry) sends one image per synchronous tick (0.05 s).
A writer thread stores them as JPEG; at the end ffmpeg turns them into a 20 fps mp4, so the video
plays at real speed and stays smooth however slowly or unevenly the simulation ran in wall time.
The camera only observes: it never ticks and changes nothing in the scene.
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


class EpisodeVideo:
    def __init__(self, carla, world, ego, ep_dir, size=(1280, 720), fov=90.0, back=7.5, up=5.0,
                 pitch=6.0, quality=92):
        self.carla, self.world, self.ego = carla, world, ego
        self.frames_dir = os.path.join(ep_dir, "video_frames")
        self.out = os.path.join(ep_dir, "video.mp4")
        self.size, self.fov, self.back, self.up, self.pitch = size, fov, back, up, pitch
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
        tf = carla.Transform(carla.Location(x=-self.back, z=self.up), carla.Rotation(pitch=self.pitch))
        self.sensor = self.world.spawn_actor(bp, tf, attach_to=self.ego,
                                             attachment_type=carla.AttachmentType.SpringArmGhost)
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

    def stop(self):
        """Stop and destroy the camera, write the mp4; returns a summary dict."""
        if self.sensor is not None:
            try:
                self.sensor.stop()
                self.sensor.destroy()
            except RuntimeError:
                pass
            self.sensor = None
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
