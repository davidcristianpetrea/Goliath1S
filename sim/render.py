"""Render a recorded run (qpos per tick) to GIF / contact-strip PNG."""
from __future__ import annotations

import math

import mujoco
import numpy as np
from PIL import Image


def record_qpos(tr):
    return tr.qpos_log


def render(hw, qpos_log, path_gif=None, path_strip=None, every=1, size=(320, 320),
           azimuth=135.0, elevation=-12.0, distance=0.75, strip_n=8, fps=20, label=None):
    m = hw.m
    d = mujoco.MjData(m)
    r = mujoco.Renderer(m, size[1], size[0])
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation, cam.distance = azimuth, elevation, distance
    frames = []
    for k in range(0, len(qpos_log), every):
        d.qpos[:] = qpos_log[k]
        mujoco.mj_forward(m, d)
        tb = m.body("body").id
        cam.lookat[:] = [d.xpos[tb][0], d.xpos[tb][1], 0.15]
        r.update_scene(d, cam)
        frames.append(Image.fromarray(r.render()))
    r.close()
    if path_gif and frames:
        frames[0].save(path_gif, save_all=True, append_images=frames[1:], loop=0,
                       duration=int(1000 * every / fps), optimize=True)
    if path_strip and frames:
        idx = np.linspace(0, len(frames) - 1, strip_n).astype(int)
        w, h = frames[0].size
        strip = Image.new("RGB", (w * len(idx), h), "white")
        for i, k in enumerate(idx):
            strip.paste(frames[k], (i * w, 0))
        strip.save(path_strip)
    return frames
