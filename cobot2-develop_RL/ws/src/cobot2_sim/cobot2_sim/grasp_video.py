"""다이제 파지 환경 영상 저장 (화면 없이 EGL + ffmpeg)."""

from __future__ import annotations

from contextlib import ExitStack
from pathlib import Path
import subprocess

import mujoco

from .digestive_grasp_env import DigestiveGraspEnv

VIDEO_SIZE = (480, 640)   # 높이, 너비


def look_at_item(camera, env: DigestiveGraspEnv) -> None:
    x, y = env.config.item_xy_m
    camera.lookat[:] = (x, y, 0.13)
    camera.distance, camera.azimuth, camera.elevation = 0.55, 120, -18


class VideoRecorder:
    """매 제어 주기(20 ms)마다 한 장씩 MP4 로 저장. env.observers 에 넣어 쓴다."""

    def __init__(self, env: DigestiveGraspEnv, path: Path, stack: ExitStack, look=None):
        """look(camera, env): 매 장 카메라를 맞추는 함수. 없으면 다이제 자리(look_at_item)."""
        self.env, self.look = env, look or look_at_item
        height, width = VIDEO_SIZE
        self.renderer = stack.enter_context(mujoco.Renderer(env.model, height=height, width=width))
        self.camera = mujoco.MjvCamera()
        fps = round(1 / env.config.control_dt)
        self.encoder = stack.enter_context(subprocess.Popen([
            "ffmpeg", "-nostdin", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
            "-s", f"{width}x{height}", "-r", str(fps), "-i", "pipe:0", "-c:v", "libx264",
            "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
            str(path)], stdin=subprocess.PIPE))

    def __call__(self, _dt: float) -> None:
        self.look(self.camera, self.env)
        self.renderer.update_scene(self.env.data, camera=self.camera)
        self.encoder.stdin.write(self.renderer.render().tobytes())

    def finish(self) -> None:
        self.encoder.stdin.close()
        if self.encoder.wait():
            raise RuntimeError("ffmpeg 영상 저장 실패")
