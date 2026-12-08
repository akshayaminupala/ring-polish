"""Collect the key figures into results/ and render results/polishing_run.gif.

Read-only for everything else: copies existing images from outputs/ (no re-analysis) and
re-simulates the final production run (deterministic, same code as production.py) only to
capture video frames. Nothing in outputs/ or the run logs is written.

  python make_results.py            -> images + GIF (~3 min)
  python make_results.py --no-gif   -> images only
"""
import os
import shutil
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from analyze import GROUP
from production import ProductionRun

OUT = "results"

# (source in outputs/, name in results/)
IMAGES = [
    ("outputs/production/force_plot.png", "production_force.png"),
    ("outputs/production/dose_map_views.png", "production_dose_map.png"),
    ("outputs/production/dose_profile.png", "production_dose_profile.png"),
    ("outputs/production/coverage_views.png", "production_coverage.png"),
    ("outputs/force_plot.png", "limit_finding_force.png"),
    ("outputs/dose_map_views.png", "limit_finding_dose_map.png"),
    ("outputs/head_limits/clearance.png", "head_clearance.png"),
    ("outputs/vibration/force_plot.png", "vibration_force.png"),
    ("outputs/shoulder_reach/reach_vs_wheel.png", "shoulder_reach_vs_wheel.png"),
    ("outputs/corner_pass_sim/force_plot.png", "corner_pass_force.png"),
    ("outputs/corner_pass_sim/coverage_views.png", "corner_pass_coverage.png"),
]

GIF_PASSES = ["outer", "side_pos", "side_neg"]
SPEED = 4.0            # x real time
FPS = 12
SIZE = (480, 360)
LABEL = {"outer": "outer face", "side_pos": "+Z side face", "side_neg": "-Z side face"}


def copy_images():
    for src, dst in IMAGES:
        shutil.copy2(src, os.path.join(OUT, dst))
        print(f"copied {src} -> {OUT}/{dst}")


def capture_pass(name, frames):
    run = ProductionRun(name)
    m, d = run.rig.model, run.rig.data
    m.vis.global_.offwidth, m.vis.global_.offheight = SIZE
    renderer = mujoco.Renderer(m, SIZE[1], SIZE[0])
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0, 0.004 if name == "outer" else 0.012, 0.255]
    cam.distance, cam.azimuth, cam.elevation = 0.11, 120, -18
    next_t = [0.0]
    log_step = run.rig.on_step                      # keep production logging behaviour

    def capture():
        log_step()
        if d.time + 1e-12 < next_t[0]:
            return
        next_t[0] += SPEED / FPS
        renderer.update_scene(d, camera=cam)
        im = Image.fromarray(renderer.render())
        s = run.rig.sensor
        draw = ImageDraw.Draw(im)
        phase = GROUP.get(run.phase, run.phase)
        draw.rectangle([0, 0, SIZE[0], 32], fill=(0, 0, 0))
        draw.text((4, 3), f"production run - {LABEL[name]}   ({SPEED:g}x speed)", fill=(255, 255, 255))
        draw.text((4, 17), f"t={d.time:5.2f}s  {phase:17s} roll={np.degrees(run.rig.get('roll')) % 360:5.1f}"
                  f"  band={s.filt['band_n']:4.1f} N  head={s.filt['head_n']:3.1f} N",
                  fill=(255, 255, 255))
        frames.append(im.convert("P", palette=Image.ADAPTIVE, colors=128))

    run.rig.on_step = capture
    run.run()
    renderer.close()


def make_gif(path):
    frames = []
    for name in GIF_PASSES:
        capture_pass(name, frames)
        print(f"{name}: {len(frames)} frames so far", flush=True)
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=int(1000 / FPS),
                   loop=0, optimize=True)
    mb = os.path.getsize(path) / 1e6
    print(f"wrote {path}: {len(frames)} frames, {len(frames) / FPS:.1f} s, {mb:.1f} MB")
    return mb


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    copy_images()
    if "--no-gif" not in sys.argv:
        with np.errstate(all="ignore"):
            make_gif(os.path.join(OUT, "polishing_run.gif"))
