"""Step 2: simple arm (slide + tilt + roll) holding the ring against a 3000 rpm felt wheel.

  python arm_test.py            -> before/after bounce comparison + roll sweeps (text only)
  mjpython arm_test.py --view   -> same quick test (final setup) shown live in the viewer
"""
import sys
import time
import numpy as np
import mujoco

RPM = 3000.0
OMEGA = RPM * 2 * np.pi / 60.0
MU = 0.5                 # felt/compound on metal, sliding friction
TARGET_N = 7.5           # push-in target for the filtered band normal force
FILTER_TAU = 0.003       # force-sensor low-pass time constant [s] (~53 Hz cutoff)

# Damping values that are in scene_arm.xml (so the "before" variant can switch them off).
ARM_DAMPING = {"approach": 125.0, "tilt": 0.05, "roll": 0.032}
FELT = dict(solref=[0.02, 1.0], solimp=[0.3, 0.9, 0.003, 0.5, 2.0])
DEFAULT_CONTACT = dict(solref=[0.02, 1.0], solimp=[0.9, 0.95, 0.001, 0.5, 2.0])  # MuJoCo defaults


class ForceSensor:
    """Simulated force sensor: raw contact forces + a first-order low-pass filtered copy.

    Low-pass filter:  filt += alpha * (raw - filt),  alpha = dt / (tau + dt)
    Each step the filtered value moves a small fraction of the way toward the raw value,
    so spikes shorter than ~tau are smoothed out, like the electronics of a real sensor.
    """
    KEYS = ("band_n", "band_t", "head_n", "head_t")

    def __init__(self, dt, tau=FILTER_TAU):
        self.alpha = dt / (tau + dt)
        self.raw = dict.fromkeys(self.KEYS, 0.0)
        self.filt = dict.fromkeys(self.KEYS, 0.0)
        self.band_touch = self.head_touch = False

    def update(self, raw, band_touch, head_touch):
        self.raw = raw
        self.band_touch, self.head_touch = band_touch, head_touch
        for k in self.KEYS:
            self.filt[k] += self.alpha * (raw[k] - self.filt[k])


class Rig:
    def __init__(self, felt=True, damping=True, kinematic_friction=True, viewer=None):
        m = self.model = mujoco.MjModel.from_xml_path("scene_arm.xml")
        d = self.data = mujoco.MjData(m)
        self.viewer = viewer
        self.kinematic_friction = kinematic_friction

        self.surf = m.geom("wheel_geom").id                 # fixed felt contact surface
        self.spin = m.body("wheel").id
        self.spin_geom = m.body_geomadr[self.spin]          # the spinning cylinder
        # The band collides as 36 sector geoms named band_00..band_35.
        self.band_ids = {i for i in range(m.ngeom)
                         if m.geom(i).name.startswith("band_") and m.geom(i).name != "band_visual"}
        self.head = m.geom("head_geom").id
        self.ring = m.body("ring").id
        self.wheel_dof = m.joint("wheel_hinge").dofadr[0]
        self.axle = np.array([0.0, 0.0, 0.2])
        joints = ("approach", "traverse", "tilt", "roll")
        self.q = {n: m.joint(n).qposadr[0] for n in joints}
        self.act = {n: m.actuator(n + "_servo").id for n in joints}

        contact = FELT if felt else DEFAULT_CONTACT
        if kinematic_friction:
            wheel = self.surf
        else:
            # "Before" setup: the spinning cylinder itself collides, and MuJoCo's solver
            # handles friction. Switch the fixed surface off.
            wheel = self.spin_geom
            m.geom_contype[self.surf] = m.geom_conaffinity[self.surf] = 0
            m.geom_contype[wheel] = m.geom_conaffinity[wheel] = 1
            # MuJoCo also caches per-body collision masks for its broad phase.
            m.body_contype[self.spin] = m.body_conaffinity[self.spin] = 1
            m.geom_condim[wheel] = 3
            m.geom_priority[wheel] = 1
            m.geom_friction[wheel] = [MU, 0.005, 0.0001]
        self.wheel_geom = wheel
        m.geom_solref[wheel] = contact["solref"]
        m.geom_solimp[wheel] = contact["solimp"]
        if not damping:
            for n in ARM_DAMPING:
                m.dof_damping[m.joint(n).dofadr[0]] = 0.0

        d.ctrl[m.actuator("wheel_motor").id] = OMEGA
        d.qvel[self.wheel_dof] = OMEGA
        mujoco.mj_forward(m, d)
        self.sensor = ForceSensor(m.opt.timestep)
        self.points = {"band": [], "head": []}
        self.contacts = []    # (part, world position, normal force) of every ring-wheel contact
        self.on_step = None   # optional callback after every physics step (used for logging)
        self._f6 = np.zeros(6)
        self._last_sync = time.time()
        self._sim_at_sync = 0.0

    # ---------- helpers ----------
    def set(self, name, value):
        self.data.ctrl[self.act[name]] = value

    def get(self, name):
        return self.data.qpos[self.q[name]]

    def _read_contacts(self):
        """Normal + friction force on band and head from the wheel, and touch flags."""
        m, d = self.model, self.data
        raw = dict.fromkeys(ForceSensor.KEYS, 0.0)
        touch = {"band": False, "head": False}
        fric = []      # (point, normal force) for hand-made friction
        self.points = {"band": [], "head": []}   # world contact positions, for logging
        self.contacts = []
        for i in range(d.ncon):
            c = d.contact[i]
            pair = {c.geom1, c.geom2}
            if self.wheel_geom not in pair:
                continue
            part = "band" if pair & self.band_ids else "head" if self.head in pair else None
            if part is None:
                continue
            mujoco.mj_contactForce(m, d, i, self._f6)
            fn = self._f6[0]
            raw[part + "_n"] += fn
            raw[part + "_t"] += MU * fn if self.kinematic_friction else np.hypot(*self._f6[1:3])
            touch[part] = True
            fric.append((c.pos.copy(), fn))
            self.points[part].append(c.pos.copy())
            self.contacts.append((part, c.pos.copy(), fn))
        return raw, touch, fric

    def _apply_friction(self, fric):
        """Kinetic friction: mu * Fn on the ring along the rim's motion, opposite on the wheel."""
        d = self.data
        d.qfrc_applied[:] = 0.0
        if not self.kinematic_friction:
            return
        w = d.qvel[self.wheel_dof]
        for p, fn in fric:
            v_rim = np.cross([0.0, w, 0.0], p - self.axle)  # rim surface velocity at the point
            speed = np.linalg.norm(v_rim)
            if fn <= 0 or speed < 1e-6:
                continue
            f = MU * fn * v_rim / speed
            mujoco.mj_applyFT(self.model, d, f, np.zeros(3), p, self.ring, d.qfrc_applied)
            mujoco.mj_applyFT(self.model, d, -f, np.zeros(3), p, self.spin, d.qfrc_applied)

    def step(self, n=1):
        for _ in range(n):
            raw, touch, fric = self._read_contacts()
            self._apply_friction(fric)
            mujoco.mj_step(self.model, self.data)
            raw, touch, _ = self._read_contacts()
            self.sensor.update(raw, touch["band"], touch["head"])
            if self.on_step is not None:
                self.on_step()
            if self.viewer is not None and self.data.time - self._sim_at_sync >= 1 / 60:
                self._sync_viewer()
        if not np.all(np.isfinite(self.data.qpos)):
            raise RuntimeError("simulation blew up")

    def _sync_viewer(self):
        # Keep the viewer roughly in real time.
        sim_dt = self.data.time - self._sim_at_sync
        wait = sim_dt - (time.time() - self._last_sync)
        if wait > 0:
            time.sleep(wait)
        self.viewer.sync()
        self._last_sync, self._sim_at_sync = time.time(), self.data.time
        if not self.viewer.is_running():
            sys.exit(0)

    @property
    def rpm(self):
        return self.data.qvel[self.wheel_dof] * 60 / (2 * np.pi)

    # ---------- procedures ----------
    def settle(self, seconds):
        self.step(int(seconds / self.model.opt.timestep))

    def push_in(self, target=TARGET_N, speed=0.002, max_cmd=0.008):
        """Ramp the slide toward the wheel until the FILTERED band force reaches target."""
        dt = self.model.opt.timestep
        cmd = self.data.ctrl[self.act["approach"]]
        while self.sensor.filt["band_n"] < target:
            cmd += speed * dt
            if cmd > max_cmd:
                raise RuntimeError("never reached target force")
            self.set("approach", cmd)
            self.step()
        return cmd

    def measure_noise(self, seconds=0.1):
        """Hold still and measure touch %, raw mean/std and filtered std of band normal force."""
        n = int(seconds / self.model.opt.timestep)
        raw, filt, touch = np.zeros(n), np.zeros(n), 0
        for i in range(n):
            self.step()
            raw[i], filt[i] = self.sensor.raw["band_n"], self.sensor.filt["band_n"]
            touch += self.sensor.band_touch
        return touch / n, raw.mean(), raw.std(), filt.mean(), filt.std()


def comparison():
    print("=" * 96)
    print("BOUNCE COMPARISON  (roll 0, tilt 0; push until filtered band force >= 7.5 N, wait 50 ms,")
    print("                    then hold the slide still for 100 ms and measure)")
    print("=" * 96)
    print(f"{'setup':52s} {'touch':>6s} {'raw mean':>9s} {'raw std':>8s} {'filt std':>9s}")
    variants = [
        ("1. before: rigid default contact, no damping", False, False, False),
        ("2. + felt contact + joint damping", True, True, False),
        ("3. + fixed felt surface & hand-made friction", True, True, True),
        ("   (3 without felt & damping, for reference)", False, False, True),
    ]
    for label, felt, damp, kin in variants:
        rig = Rig(felt=felt, damping=damp, kinematic_friction=kin)
        rig.settle(0.05)
        try:
            rig.push_in()
        except RuntimeError as e:
            print(f"{label:52s} {e}")
            continue
        rig.settle(0.05)
        touch, rmean, rstd, fmean, fstd = rig.measure_noise()
        print(f"{label:52s} {touch:6.0%} {rmean:7.2f} N {rstd:6.2f} N {fstd:7.2f} N")
    print("touch = % of physics steps with band-wheel contact; std = force noise (standard deviation)")


def roll_sweep(rig, tilt_deg, verbose=True, roll_speed_deg=90.0):
    """Push to 7.5 N at the given tilt, freeze the slide, then roll one full turn."""
    rig.set("approach", 0.0)
    rig.set("roll", 0.0)
    rig.set("tilt", np.radians(tilt_deg))
    rig.settle(0.15)
    cmd = rig.push_in()
    rig.settle(0.05)
    comp = rig.sensor.filt["band_n"]
    print(f"\n--- tilt {tilt_deg:+.0f} deg: slide frozen at {cmd*1000:.2f} mm "
          f"(filtered band force {comp:.2f} N, rpm {rig.rpm:.0f}) ---")
    if verbose:
        print(" roll(deg) | band filt N | head filt N | head touched in last 10 deg")

    dt = rig.model.opt.timestep
    rate = np.radians(roll_speed_deg)
    head_angles, liftoff_angles = [], []
    next_print, head_in_bin, peak_head = 0.0, False, 0.0
    roll_cmd = 0.0
    while roll_cmd < 2 * np.pi + 1e-9:
        roll_cmd += rate * dt
        rig.set("roll", roll_cmd)
        rig.step()
        a = np.degrees(rig.get("roll")) % 360
        if rig.sensor.head_touch:
            head_angles.append(a)
            head_in_bin = True
        if not rig.sensor.band_touch:
            liftoff_angles.append(a)
        peak_head = max(peak_head, rig.sensor.filt["head_n"])
        if np.degrees(roll_cmd) >= next_print and verbose:
            print(f"   {a:6.1f}  | {rig.sensor.filt['band_n']:9.2f}   | "
                  f"{rig.sensor.filt['head_n']:9.2f}   | {'yes' if head_in_bin else ''}")
            head_in_bin = False
            next_print += 10.0

    def arc(angles):
        if not angles:
            return None
        a = np.sort(np.array(angles))
        # the arc may wrap through 0/360; measure it as a range around 180
        return a.min(), a.max()

    h = arc(head_angles)
    lo = arc(liftoff_angles)
    if h:
        print(f"HEAD touches the wheel for roll {h[0]:.0f} .. {h[1]:.0f} deg "
              f"({h[1]-h[0]:.0f} deg wide), peak filtered head force {peak_head:.1f} N")
    else:
        print("HEAD never touches the wheel")
    if lo:
        print(f"BAND loses contact for roll {lo[0]:.0f} .. {lo[1]:.0f} deg "
              f"({lo[1]-lo[0]:.0f} deg wide)  <- unreachable band arc at this tilt")
    return h, lo


def quick_test(viewer=None):
    rig = Rig(viewer=viewer)
    rig.settle(0.05)
    results = {}
    for tilt in (0, 20, -20):
        results[tilt] = roll_sweep(rig, tilt, verbose=True)
    print("\n" + "=" * 60 + "\nSUMMARY (final setup)")
    for tilt, (h, lo) in results.items():
        hs = f"{h[0]:.0f}..{h[1]:.0f} deg ({h[1]-h[0]:.0f} wide)" if h else "none"
        ls = f"{lo[0]:.0f}..{lo[1]:.0f} deg ({lo[1]-lo[0]:.0f} wide)" if lo else "none"
        print(f"tilt {tilt:+3d}: head contact {hs:28s} band lift-off {ls}")


if __name__ == "__main__":
    if "--view" in sys.argv:
        import mujoco.viewer
        rig = Rig()
        with mujoco.viewer.launch_passive(rig.model, rig.data) as v:
            v.cam.lookat[:] = [0, 0, 0.255]
            v.cam.distance = 0.12
            v.cam.azimuth = 120
            v.cam.elevation = -15
            rig.viewer = v
            rig.settle(0.05)
            for tilt in (0, 20, -20):
                roll_sweep(rig, tilt, verbose=False)
            print("Done. Close the viewer window to exit.")
            while v.is_running():
                rig.step(160)
    else:
        comparison()
        quick_test()
