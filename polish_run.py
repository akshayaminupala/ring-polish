"""Force-controlled polishing passes, avoiding the head (stone setting).

Passes:
  outer     tilt 0: the band's outer face against the rim (Step 3 plan)
  side_pos  tilt +90: the ring lies flat, its +Z side face on the rim
  side_neg  tilt -90: the ring lies flat, its -Z side face on the rim

  python polish_run.py [outer|side_pos|side_neg|all]        (default: all)
  python polish_run.py side_pos --view                      (needs mjpython; on this Mac:
       .venv/bin/python .venv/bin/mjpython polish_run.py side_pos --view)

Logs: polish_log.csv (outer), polish_log_side_pos.csv, polish_log_side_neg.csv
"""
import csv
import sys
from dataclasses import dataclass

import numpy as np
import mujoco
from arm_test import Rig

# ---------------- settings ----------------
TARGET = 7.5              # N, filtered band normal force we aim for
BAND_LO, BAND_HI = 5.0, 10.0
HEAD_TRIP = 0.1           # N, filtered head force that triggers a back-off
SWEEP_SPEED = 30.0        # deg/s while polishing
TRANSIT_SPEED = 90.0      # deg/s while retracted
LIMIT_MARGIN = 2.0        # deg kept away from the measured head limits during side sweeps
CONTACT_LOG_EVERY = 10    # log every individual band contact every N steps (= 1 ms)


@dataclass
class PassConfig:
    name: str
    csv: str
    tilt_deg: float
    traverse_mm: float
    touch_mm: float          # slide position where the band face just touches the felt
    retract_below_mm: float  # retract this far behind the touch point (must clear the head)
    away_roll_deg: float     # roll at which the stone is furthest from the wheel
    probe_speed: float       # deg/s while creeping toward the head

    @property
    def touch(self):
        return self.touch_mm / 1000

    @property
    def retract(self):
        return (self.touch_mm - self.retract_below_mm) / 1000


# Outer face: band touches at slide 2.0 mm (2 mm air gap at slide 0). The head sticks out
# 4.8 mm past the outer face, so retract 6.5 mm behind the touch point.
OUTER = PassConfig("outer", "polish_log.csv", 0.0, 0.0, 2.0, 6.5, 0.0, 5.0)
# Side faces: ring lying flat, hanging 17.25 mm past the wheel's centre plane so only one
# strip of the side face rests on the 20 mm-wide felt. At tilt +-90 the ring centre sits
# 10.85 mm higher above the rim than the outer face did (9.75 - 0.9 mm). The head sticks out
# 2.0 mm past each side face, so retracting 3.5 mm behind the touch point clears it.
# The stone points along +Y (off the wheel's edge) at roll 180 (tilt +90) / roll 0 (tilt -90).
SIDE_POS = PassConfig("side_pos", "polish_log_side_pos.csv", 90.0, 17.25, 10.85, 3.5, 180.0, 15.0)
SIDE_NEG = PassConfig("side_neg", "polish_log_side_neg.csv", -90.0, 17.25, 10.85, 3.5, 0.0, 15.0)
PASSES = {p.name: p for p in (OUTER, SIDE_POS, SIDE_NEG)}

HEADER = ["time_s", "pass", "phase", "force_ctrl_on", "roll_deg", "tilt_deg", "traverse_mm",
          "slide_mm", "slide_cmd_mm", "band_force_raw_N", "band_force_filt_N",
          "head_force_raw_N", "head_force_filt_N", "band_n_contacts",
          "band_p1_x_mm", "band_p1_y_mm", "band_p1_z_mm", "band_p1_angle_deg",
          "band_p2_x_mm", "band_p2_y_mm", "band_p2_z_mm", "band_p2_angle_deg",
          "band_contacts", "wheel_rpm"]


class ForceController:
    """PI force controller that outputs a slide position command.

    error = target - measured force
    command = (running sum of  KI * error * dt)  +  KP * error

    * Too little force (error > 0): the command creeps toward the wheel; the further off,
      the faster it creeps (the I part). The P part adds a small immediate nudge.
    * Too much force: it creeps back out.
    * The command may never change faster than MAX_RATE (gentle; also how it approaches
      the wheel from the air), and it stays within [lo, hi].

    Gains: near 7.5 N the felt + servo behave like a ~10 N/mm spring. KI = 3.5 mm/(N*s)
    gives a response time of about 1 / (10 * 3.5) = 30 ms, ten times slower than the 3 ms
    force filter, so the filter lag can't make it oscillate. KP = 0.02 mm/N is only ~0.2 of
    the loop gain: a small helper, not the main actor.
    """
    KP = 0.02e-3          # m per N
    KI = 3.5e-3           # m per (N*s)
    MAX_RATE = 0.003      # m/s

    def __init__(self, dt, lo, hi):
        self.dt, self.lo, self.hi = dt, lo, hi
        self.integ = 0.0
        self.u = 0.0

    def reset(self, u):
        self.integ = self.u = u

    def update(self, force):
        e = TARGET - force
        self.integ += self.KI * e * self.dt
        u = self.integ + self.KP * e
        step = self.MAX_RATE * self.dt
        u = float(np.clip(u, self.u - step, self.u + step))
        u = float(np.clip(u, self.lo, self.hi))
        self.integ = u - self.KP * e          # anti-windup: keep the sum consistent with u
        self.u = u
        return u


class PolishRun:
    def __init__(self, cfg: PassConfig, viewer=None):
        self.cfg = cfg
        self.rig = Rig(viewer=viewer)
        self.dt = self.rig.model.opt.timestep
        self.fc = ForceController(self.dt, lo=cfg.retract, hi=cfg.touch + 0.005)
        self.ctrl_on = False
        self.slide_cmd = 0.0
        self.roll_cmd = 0.0
        self.phase = "start"
        self.rows = []
        self.rig.on_step = self._log
        self.probe = {}
        self.limits = None
        self._n = 0

    # ---------- low level ----------
    def _log(self):
        r, d = self.rig, self.rig.data
        s = r.sensor
        R = d.xmat[r.ring].reshape(3, 3)
        o = d.xpos[r.ring]
        band = [(R.T @ (p - o) * 1000, f) for part, p, f in r.contacts if part == "band"]
        band.sort(key=lambda b: -b[1])                       # strongest first
        cells = []
        for k in range(2):
            if k < len(band):
                (x, y, z), _ = band[k]
                cells += [round(x, 4), round(y, 4), round(z, 4),
                          round(np.degrees(np.arctan2(x, -y)) % 360, 2)]
            else:
                cells += ["", "", "", ""]
        # Every contact (ring frame, mm, and its own normal force), every CONTACT_LOG_EVERY steps
        allc = ""
        if self._n % CONTACT_LOG_EVERY == 0 and band:
            allc = ";".join(f"{x:.2f}:{y:.2f}:{z:.2f}:{f:.3f}" for (x, y, z), f in band
                            if f > 0.001)
        self._n += 1
        self.rows.append([
            round(d.time, 5), self.cfg.name, self.phase, int(self.ctrl_on),
            round(np.degrees(r.get("roll")) % 360, 3), round(np.degrees(r.get("tilt")), 3),
            round(r.get("traverse") * 1000, 4),
            round(r.get("approach") * 1000, 5), round(self.slide_cmd * 1000, 5),
            round(s.raw["band_n"], 4), round(s.filt["band_n"], 4),
            round(s.raw["head_n"], 4), round(s.filt["head_n"], 4),
            len(band), *cells, allc, round(r.rpm, 1),
        ])

    def step(self):
        if self.ctrl_on:
            self.slide_cmd = self.fc.update(self.rig.sensor.filt["band_n"])
        self.rig.set("approach", self.slide_cmd)
        self.rig.set("roll", self.roll_cmd)
        self.rig.step()

    def roll_deg(self):
        return np.degrees(self.rig.get("roll"))

    # ---------- motions ----------
    def move_slide(self, target, speed=0.02):
        """Controller off: drive the slide to a position and wait until it's there."""
        self.ctrl_on = False
        while abs(self.slide_cmd - target) > 1e-9:
            self.slide_cmd += np.clip(target - self.slide_cmd, -speed * self.dt, speed * self.dt)
            self.step()
        while abs(self.rig.get("approach") - target) > 1e-4:
            self.step()

    def setup_pose(self):
        """Pull well back, then set traverse and tilt, then go to the stone-away roll."""
        self.phase = "setup"
        self.move_slide(min(self.cfg.retract, -0.005))
        self.rig.set("traverse", self.cfg.traverse_mm / 1000)
        self.rig.set("tilt", np.radians(self.cfg.tilt_deg))
        self.roll_to(self.cfg.away_roll_deg, TRANSIT_SPEED, "setup")
        self.rig.settle(0.4)
        self.move_slide(self.cfg.retract)

    def engage(self):
        """Fast approach to just before contact, then let the force controller take over."""
        self.phase = "engage"
        self.move_slide(self.cfg.touch - 0.0005, speed=0.01)
        self.fc.reset(self.slide_cmd)
        self.ctrl_on = True
        settled = 0
        for _ in range(int(2.0 / self.dt)):
            self.step()
            settled = settled + 1 if abs(self.rig.sensor.filt["band_n"] - TARGET) < 1.0 else 0
            if settled * self.dt > 0.05:
                return
        print("warning: controller did not settle within 2 s")

    def retract(self):
        self.phase = "retract"
        self.move_slide(self.cfg.retract)

    def roll_to(self, target_deg, speed_deg, phase, stop=None):
        """Ramp the roll command to target; optional stop() is checked every step."""
        self.phase = phase
        target = np.radians(target_deg)
        rate = np.radians(speed_deg) * self.dt
        while abs(self.roll_cmd - target) > 1e-9:
            self.roll_cmd += np.clip(target - self.roll_cmd, -rate, rate)
            self.step()
            if stop is not None and stop():
                return True
        return False

    def probe_toward_head(self, name, start, limit):
        """Creep from `start` toward the head until filtered head force > HEAD_TRIP."""
        self.retract()
        self.roll_to(start, TRANSIT_SPEED, "transit")
        self.engage()
        rec = {"last_clean": None, "first_head_touch": None, "trip": None,
               "band_at_last_clean": None}
        s = self.rig.sensor

        def watch():
            a = self.roll_deg()
            if s.head_touch and rec["first_head_touch"] is None:
                rec["first_head_touch"] = a
            if rec["first_head_touch"] is None and s.band_touch:
                rec["last_clean"] = a
                rec["band_at_last_clean"] = s.filt["band_n"]
            if s.filt["head_n"] > HEAD_TRIP:
                rec["trip"] = a
                return True
            return False

        tripped = self.roll_to(limit, self.cfg.probe_speed, f"probe_{name}", stop=watch)
        if tripped:
            # Back off: controller off, pull the slide out 1 mm and roll 3 deg away from the head.
            self.ctrl_on = False
            away = -3.0 if limit > start else 3.0
            self.slide_cmd -= 0.001
            self.roll_to(self.roll_deg() + away, self.cfg.probe_speed * 4, f"backoff_{name}")
        self.probe[name] = rec
        return rec

    # ---------- plans ----------
    def run(self):
        self.rig.settle(0.05)
        if self.cfg.name == "outer":
            self._run_outer()
        else:
            self._run_side()
        self.retract()
        self.phase = "done"

    def _run_outer(self):
        """Step 3 plan: clean zones 0-115 and 245-360, then probe toward the head."""
        self.engage()
        self.roll_to(115.0, SWEEP_SPEED, "clean_A")
        self.retract()
        self.roll_to(245.0, TRANSIT_SPEED, "transit")
        self.engage()
        self.roll_to(360.0, SWEEP_SPEED, "clean_B")
        a = self.probe_toward_head("A", 110.0, 140.0)
        b = self.probe_toward_head("B", 250.0, 216.0)
        self.limits = (a["last_clean"], b["last_clean"])

    def _run_side(self):
        """1) find the head limits on both sides; 2) sweep the whole clean arc."""
        c = self.cfg
        self.setup_pose()
        # 1) limits: creep from the stone-away roll toward the head, both ways
        up = self.probe_toward_head("A", c.away_roll_deg, c.away_roll_deg + 180)
        dn = self.probe_toward_head("B", c.away_roll_deg, c.away_roll_deg - 180)
        hi, lo = up["last_clean"], dn["last_clean"]          # unwrapped degrees
        self.limits = (hi % 360, lo % 360)
        # 2) sweep: away -> hi-margin, retract, skip the head zone, lo+360+margin -> away+360
        self.retract()
        self.roll_to(c.away_roll_deg, TRANSIT_SPEED, "transit")
        self.engage()
        self.roll_to(hi - LIMIT_MARGIN, SWEEP_SPEED, "clean_A")
        self.retract()
        self.roll_to(lo + 360 + LIMIT_MARGIN, TRANSIT_SPEED, "transit")   # over the head zone
        self.engage()
        self.roll_to(c.away_roll_deg + 360, SWEEP_SPEED, "clean_B")

    # ---------- output ----------
    def write_csv(self):
        with open(self.cfg.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(HEADER)
            w.writerows(self.rows)
        return self.cfg.csv, len(self.rows)

    def summary(self):
        col = {h: i for i, h in enumerate(HEADER)}
        a = np.array([[r[col["force_ctrl_on"]], r[col["band_force_raw_N"]],
                       r[col["band_force_filt_N"]], r[col["head_force_raw_N"]],
                       r[col["head_force_filt_N"]]] for r in self.rows], dtype=float)
        phases = np.array([r[col["phase"]] for r in self.rows])
        ctrl, band_raw, band_f, head_raw, head_f = a.T
        in_contact = (ctrl == 1) & (band_raw > 0)
        polishing = in_contact & np.isin(phases, ["clean_A", "clean_B", "probe_A", "probe_B", "sweep"])
        out = in_contact & ((band_f < BAND_LO) | (band_f > BAND_HI))
        out_pol = polishing & ((band_f < BAND_LO) | (band_f > BAND_HI))
        head = head_raw > 0
        c = self.cfg
        print("\n" + "=" * 72 + f"\nSUMMARY  pass '{c.name}'  (tilt {c.tilt_deg:+.0f} deg, "
              f"traverse {c.traverse_mm:.2f} mm)")
        print(f"simulated time: {self.rows[-1][0]:.2f} s, {len(self.rows)} steps")
        print(f"filtered band force outside {BAND_LO:.0f}-{BAND_HI:.0f} N:")
        print(f"  incl. ramp-in at each engage : {out.sum()/max(in_contact.sum(),1):6.2%}")
        print(f"  polishing/probing only       : {out_pol.sum()/max(polishing.sum(),1):6.2%}")
        bf = band_f[polishing]
        print(f"  filtered force while polishing: mean {bf.mean():.2f} N, "
              f"min {bf.min():.2f}, max {bf.max():.2f}, std {bf.std():.2f}")
        print(f"head contact: {head.sum()} steps = {head.sum()*self.dt*1000:.1f} ms, "
              f"peak {head_raw.max():.2f} N raw / {head_f.max():.2f} N filtered")
        for name, rec in self.probe.items():
            f = lambda v: "n/a" if v is None else f"{v % 360:.1f} deg"
            print(f"probe {name}: closest roll with NO head contact {f(rec['last_clean'])}; "
                  f"first head touch {f(rec['first_head_touch'])}; tripped at {f(rec['trip'])}")
        if c.name != "outer" and self.limits and None not in self.limits:
            hi, lo = self.limits
            zone = (lo - hi) % 360
            print(f"head zone: roll {hi:.1f} -> {lo:.1f} deg (going up through the stone) "
                  f"= {zone:.1f} deg wide; safe arc {360 - zone:.1f} deg")


def run_pass(name, viewer=None):
    run = PolishRun(PASSES[name], viewer=viewer)
    run.run()
    print("wrote %s (%d rows)" % run.write_csv())
    run.summary()
    return run


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    names = list(PASSES) if not args or args[0] == "all" else args
    if "--view" in sys.argv:
        import mujoco.viewer
        for name in names:
            run = PolishRun(PASSES[name])
            with mujoco.viewer.launch_passive(run.rig.model, run.rig.data) as v:
                v.cam.lookat[:] = [0, 0.008, 0.255]
                v.cam.distance = 0.12
                v.cam.azimuth = 120
                v.cam.elevation = -25
                run.rig.viewer = v
                run.run()
                print("wrote %s (%d rows)" % run.write_csv())
                run.summary()
                print("Pass done. Close the viewer window to continue / exit.")
                while v.is_running():
                    run.step()
    else:
        for name in names:
            run_pass(name)
