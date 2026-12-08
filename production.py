"""Final production run: even polishing of the outer face and both side faces.

Rules
- No probing: safe roll arcs come from the head limits measured in the limit-finding runs
  (polish_log*.csv), shrunk by a 2 deg safety margin.
- Constant roll speed during sweeps; N_SWEEPS back-and-forth sweeps over each face's arc.
- Same 7.5 N PI force controller.
- Even dose: under Preston, the dose a spot receives is  F * v / (roll_speed * w)  per sweep,
  where w = face area per radian of roll (outer: 9.75 mm * 1.8 mm; side: annulus
  (9.75^2 - 8.25^2)/2). So each face is swept at a speed proportional to 1/w with the same
  number of sweeps -> the same dose per spot on every face.
- Flying engage / retract: the slide comes to just short of contact first, then the
  controller ramps the force in WHILE the ring is already rolling, and at the end the slide
  retracts while rolling back -> no stationary dwell stripes.

  python production.py [outer|side_pos|side_neg|all]
  .venv/bin/python .venv/bin/mjpython production.py side_pos --view
Writes production_outer.csv, production_side_pos.csv, production_side_neg.csv
"""
import dataclasses
import sys

import numpy as np

from polish_run import PolishRun, PASSES, TARGET

N_SWEEPS = 3                 # odd: each arc end gets exactly one engage or one retract
OUTER_SPEED = 30.0           # deg/s on the outer face (same as the earlier sweeps)
MARGIN = 2.0                 # deg kept away from the measured head limits
R_IN, R_OUT, HALF_W = 8.25, 9.75, 0.9
W_EFF = {"outer": R_OUT * 2 * HALF_W, "side": 0.5 * (R_OUT ** 2 - R_IN ** 2)}   # mm^2 per rad

# Head limits measured in the limit-finding runs (closest roll with no head contact, deg).
# The head zone runs from LIMIT_UP (reached rolling upward) through the stone to LIMIT_DOWN.
MEASURED = {"outer": (120.9, 238.9), "side_pos": (290.8, 69.2), "side_neg": (110.8, 248.5)}


def safe_arc(name):
    """Unwrapped (start, end) of the arc that avoids the head, margin applied."""
    up, down = MEASURED[name]
    start = down + MARGIN
    end = up - MARGIN
    while end <= start:
        end += 360.0
    return start, end


def sweep_speed(name):
    face = "outer" if name == "outer" else "side"
    return OUTER_SPEED * W_EFF["outer"] / W_EFF[face]


class ProductionRun(PolishRun):
    def __init__(self, name, viewer=None):
        cfg = dataclasses.replace(PASSES[name], csv=f"production_{name}.csv")
        super().__init__(cfg, viewer=viewer)
        self.arc = safe_arc(name)
        self.speed = sweep_speed(name)
        self.head_trips = 0

    def _watch(self):
        s = self.rig.sensor
        if self.phase == "engage":
            self._settled = self._settled + 1 if abs(s.filt["band_n"] - TARGET) < 1.0 else 0
            if self._settled * self.dt > 0.05:
                self.phase = "sweep"
        if s.filt["head_n"] > 0.1:          # safety only; should never happen
            self.head_trips += 1
            return True
        return False

    def run(self):
        start, end = self.arc
        self.rig.settle(0.05)
        self.setup_pose()                                     # retracted, tilt/traverse set
        self.roll_to(start, 90.0, "transit")
        self.move_slide(self.cfg.touch - 0.0005, speed=0.01)  # just short of contact
        self.phase = "approach"
        # flying engage: controller on and rolling at constant speed from the first step
        self.fc.reset(self.slide_cmd)
        self.ctrl_on = True
        self._settled = 0
        targets = [end if k % 2 == 0 else start for k in range(N_SWEEPS)]
        for k, tgt in enumerate(targets):
            phase = "engage" if k == 0 else "sweep"
            if self.roll_to(tgt, self.speed, phase, stop=self._watch):
                print("SAFETY: head force > 0.1 N, aborting pass")
                break
        # flying retract: slide out while rolling back into the arc
        self.phase = "retract"
        self.ctrl_on = False
        back = -1.0 if targets[-1] == end else 1.0
        rate = np.radians(self.speed) * self.dt
        while abs(self.slide_cmd - self.cfg.retract) > 1e-9:
            self.slide_cmd += np.clip(self.cfg.retract - self.slide_cmd, -0.02 * self.dt, 0.02 * self.dt)
            self.roll_cmd += back * rate
            self.step()
        self.rig.settle(0.05)
        self.phase = "done"

    def summary(self):
        super().summary()
        start, end = self.arc
        print(f"production: arc {start % 360:.1f} -> {end % 360:.1f} deg ({end - start:.1f} deg), "
              f"{N_SWEEPS} sweeps at {self.speed:.1f} deg/s = "
              f"{N_SWEEPS * (end - start) / self.speed:.1f} s of sweeping; head trips: {self.head_trips}")


def run(name, viewer=None):
    r = ProductionRun(name, viewer=viewer)
    r.run()
    print("wrote %s (%d rows)" % r.write_csv())
    r.summary()
    return r


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    names = ["outer", "side_pos", "side_neg"] if not args or args[0] == "all" else args
    if "--view" in sys.argv:
        import mujoco.viewer
        for name in names:
            r = ProductionRun(name)
            with mujoco.viewer.launch_passive(r.rig.model, r.rig.data) as v:
                v.cam.lookat[:] = [0, 0.008, 0.255]
                v.cam.distance, v.cam.azimuth, v.cam.elevation = 0.12, 120, -25
                r.rig.viewer = v
                r.run()
                print("wrote %s (%d rows)" % r.write_csv())
                r.summary()
                print("Pass done. Close the viewer window to continue / exit.")
                while v.is_running():
                    r.step()
    else:
        for name in names:
            run(name)
