"""Robustness test (separate experiment): outer-face production pass with wheel vibration.

Disturbances (nothing in the main scripts is changed; everything is applied from here):
- Run-out: the felt cylinder's centre moves on a small circle of radius e around the axle,
  locked to the wheel's actual rotation angle th:  centre = axle + e * (cos th, 0, sin th).
  The ring touches the top of the wheel, so it sees a radial (vertical) rim motion of
  +-e at the rotation frequency: 50 Hz at 3000 rpm.
- Felt stiffness noise: the felt is not uniform around the circumference. A fixed random
  profile n(th) (harmonics 1..30 per revolution, std 5 %) scales the contact stiffness
  k -> k * (1 + n), applied through MuJoCo's solref time constant (k ~ 1 / timeconst^2).
  It is read at the angle currently under the ring, so it also repeats every revolution.

  python experiments/vibration_test.py           -> all cases (parallel, ~2 min), outputs/vibration/
  python experiments/vibration_test.py plot      -> only redo the table/plot from saved CSVs
  python experiments/vibration_test.py <case>... -> rerun only those cases, then redo the table/plot
"""
import os
import sys

# Lives in experiments/ but imports the main-folder modules (analyze, polish_run, ...) and uses
# paths relative to the repo root (scene_arm.xml, *.stl, outputs/...): put the repo root on
# sys.path and work from it, so `python experiments/<name>.py` works from any directory.
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
os.chdir(ROOT)

import dataclasses
import json
from multiprocessing import Pool

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import polish_run
from production import ProductionRun

OUT = "outputs/vibration"
STIFF_STD = 0.05
N_HARM = 30
SEED = 1
LO, HI = 5.0, 10.0

# The simulated felt is a MuJoCo soft contact with a 20 ms time constant. Measured with the
# slide held still: run-out of 1-10 Hz gives 15 N/mm (felt in series with the slide servo),
# but at 50 Hz only ~3 N/mm in the polishing pass: the contact model low-passes fast rim motion.
# Real felt does not lose stiffness like that at 50 Hz, so a literal 0.1 mm run-out in the
# sim under-states the force ripple ~5x. The "eq" cases scale the simulated run-out by
# EQ_FACTOR so the 50 Hz force ripple equals 15 N/mm x the nominal run-out.
K_STATIC = 15.0          # N/mm, measured at 1-10 Hz
EQ_FACTOR = 5.1          # = K_STATIC / ~2.95 N/mm measured at 50 Hz in the literal cases

# name: (nominal run-out [mm], simulated run-out [mm], stiffness noise on?, controller)
CASES = {
    "baseline":        (0.0, 0.0, False, "pi"),
    "runout_0.05":     (0.05, 0.05, True, "pi"),
    "runout_0.10":     (0.10, 0.10, True, "pi"),
    "runout_0.05_eq":  (0.05, 0.05 * EQ_FACTOR, True, "pi"),
    "runout_0.10_eq":  (0.10, 0.10 * EQ_FACTOR, True, "pi"),
    "runout_0.05_eq_ff": (0.05, 0.05 * EQ_FACTOR, True, "pi+ff"),
    "runout_0.10_eq_ff": (0.10, 0.10 * EQ_FACTOR, True, "pi+ff"),
}

# Controller improvement "pi+ff": adaptive run-out cancellation (as in hard-disk drives).
# The run-out is locked to the wheel angle th (known from the wheel encoder), so a feedforward
#   ff(th) = Re{ c * exp(j th) }       (one sine per revolution, amplitude/phase in c)
# is added to the slide command, bypassing the PI's 3 mm/s rate limit. c is learned online:
#   c -= MU_FF * (F_raw - 7.5 N) * exp(-j th) / G
# i.e. demodulate the force error at the wheel frequency and divide by the measured
# slide-to-force response G at 50 Hz (20 N/mm, 5 deg lag; measured with the slide driven by a
# 0.01 mm sine at the 7.5 N pose). Learning time ~ 2 / MU_FF steps = 0.1 s. The PI loop is
# unchanged and still holds the mean force; ff is off whenever the force controller is off.
G_50HZ = 20.0e3 * np.exp(1j * np.radians(4.9))    # N per m of slide command
MU_FF = 0.002
FF_MAX = 0.2e-3                                    # m, clamp


def stiffness_profile(seed=SEED):
    """n(th): random smooth circumferential profile, std STIFF_STD, as (cos, sin) coefficients."""
    rng = np.random.default_rng(seed)
    k = np.arange(1, N_HARM + 1)
    amp = rng.normal(size=(2, N_HARM)) / k ** 0.5          # more weight on long waves
    th = np.linspace(0, 2 * np.pi, 3600, endpoint=False)
    with np.errstate(all="ignore"):
        n = amp[0] @ np.cos(np.outer(k, th)) + amp[1] @ np.sin(np.outer(k, th))
    return th, n * STIFF_STD / n.std()


class VibrationRun(ProductionRun):
    def __init__(self, case):
        super().__init__("outer")
        self.case = case
        _, self.runout_mm, noise, _ = CASES[case]
        self.cfg = dataclasses.replace(self.cfg, csv=os.path.join(OUT, f"{case}.csv"))
        m = self.rig.model
        self.surf = self.rig.surf
        self.pos0 = m.geom_pos[self.surf].copy()
        self.tc0 = m.geom_solref[self.surf][0]
        self.wheel_q = m.jnt_qposadr[m.joint("wheel_hinge").id]
        self.th_tab, self.n_tab = stiffness_profile() if noise else (None, None)
        self.use_ff = CASES[case][3] == "pi+ff"
        self.c_ff = 0j

    def step(self):
        m, d = self.rig.model, self.rig.data
        th = d.qpos[self.wheel_q]
        e = self.runout_mm / 1000
        m.geom_pos[self.surf] = self.pos0 + e * np.array([np.cos(th), 0.0, np.sin(th)])
        if self.n_tab is not None:
            i = int((th % (2 * np.pi)) / (2 * np.pi) * len(self.n_tab)) % len(self.n_tab)
            m.geom_solref[self.surf][0] = self.tc0 / np.sqrt(1 + self.n_tab[i])
        # same as PolishRun.step, plus the optional run-out feedforward
        if self.ctrl_on:
            self.slide_cmd = self.fc.update(self.rig.sensor.filt["band_n"])
        ff = 0.0
        if self.use_ff and self.ctrl_on:
            rot = np.exp(1j * th)
            self.c_ff -= MU_FF * (self.rig.sensor.raw["band_n"] - polish_run.TARGET) / rot / G_50HZ
            ff = float(np.clip((self.c_ff * rot).real, -FF_MAX, FF_MAX))
        self.rig.set("approach", self.slide_cmd + ff)
        self.rig.set("roll", self.roll_cmd)
        self.rig.step()


def run_case(case):
    r = VibrationRun(case)
    r.run()
    r.write_csv()
    print(f"{case}: done, head trips {r.head_trips}, learned ff amplitude "
          f"{abs(r.c_ff) * 1e3:.3f} mm", flush=True)
    return case


# ---------------- analysis ----------------
COLS = ["time_s", "phase", "force_ctrl_on", "band_force_raw_N", "band_force_filt_N",
        "head_force_raw_N", "slide_mm"]


def load(case):
    t = np.genfromtxt(os.path.join(OUT, f"{case}.csv"), delimiter=",", names=True,
                      usecols=COLS, dtype=None, encoding=None)
    return t


def metrics(t):
    contact = (t["force_ctrl_on"] == 1) & (t["band_force_raw_N"] > 0)
    sweep = contact & (t["phase"] == "sweep")
    res = {}
    for scope, mask in (("polishing", sweep), ("incl_ramp", contact)):
        for kind in ("filt", "raw"):
            f = t[f"band_force_{kind}_N"][mask]
            res[f"{scope}_{kind}"] = dict(
                out_pct=float(100 * np.mean((f < LO) | (f > HI))),
                std=float(f.std()), min=float(f.min()), max=float(f.max()),
                mean=float(f.mean()))
    res["head_steps"] = int((t["head_force_raw_N"] > 0).sum())
    # 50 Hz force amplitude over 2 s in the middle of the sweep
    s = np.flatnonzero(t["phase"] == "sweep")
    w = slice(s[len(s) // 2], s[len(s) // 2] + 20000)
    tt, f = t["time_s"][w], t["band_force_raw_N"][w] - t["band_force_raw_N"][w].mean()
    with np.errstate(all="ignore"):     # spurious Accelerate matmul warnings
        res["amp50_raw"] = float(2 * np.hypot(f @ np.sin(2 * np.pi * 50 * tt),
                                              f @ np.cos(2 * np.pi * 50 * tt)) / len(f))
    res["raw_out_steps"] = int((sweep & ((t["band_force_raw_N"] < LO) | (t["band_force_raw_N"] > HI))).sum())
    return res


NOTES = """Notes
- Literal vs force-equivalent ("eq") run-out: MuJoCo's soft felt contact (20 ms time
  constant) passes only ~3 N/mm of a 50 Hz rim motion, vs 15 N/mm for slow motion. Real felt
  does not soften like that, so the literal cases under-state the ripple ~5x. The eq cases
  scale the simulated run-out x5.1 so the 50 Hz force ripple matches 15 N/mm x nominal
  (0.73 / 1.41 N measured vs 0.75 / 1.5 N intended). Quote the eq rows as the realistic ones.
- PI alone: the filtered force never leaves 5-10 N, but at +-0.10 mm (eq) the raw force dips
  below 5 N in 50 Hz troughs when the slow mean sags (0.04 % of polishing time) and spikes to
  24 N for single 0.1 ms steps. 94 % of the raw force variance is at 50 Hz; the PI loop
  (~5 Hz bandwidth, 3 mm/s rate limit) cannot and should not chase that, so gain tuning does
  not help. The 3 ms sensor filter only takes ~27 % off a 50 Hz ripple.
- pi+ff: adaptive run-out cancellation removes the 50 Hz component (1.41 -> 0.02 N) and the
  raw out-of-range time (81 -> 2 steps, both 0.1 ms single-step spikes at sector seams).
  The learned slide motion is +-0.095 mm at 50 Hz: about the nominal run-out, as expected.
- Filtered std with ff (0.10 N) is LOWER than the no-vibration baseline (0.20 N). That gain
  is in the slow (<20 Hz) sector-seam ripple (0.18 -> 0.08 N), not something the feedforward
  targets: in the eq case the felt still moves ~0.4 mm relative to the ring at 50 Hz, which
  blurs the 36-sector contact switching. Treat it as a simulation side effect, not a benefit.
- Real-world caveat for ff: the slide has to move +-0.1 mm at 50 Hz (peak 31 mm/s, ~1 g).
  A ball-screw axis or a robot wrist usually cannot; an active compliant force flange or a
  voice-coil stage can. The cheaper real fix is to true/dress the wheel (smaller run-out);
  the PI loop alone already keeps the FILTERED force in range up to +-0.1 mm.
- Stiffness noise (5 % std, fixed circumferential pattern) is in every vibration case; on
  its own it is too small to see next to the run-out (its harmonics are also low-passed by
  the contact model, the same way as the run-out).
"""


def report(cases):
    data = {c: load(c) for c in cases}
    M = {c: metrics(t) for c, t in data.items()}
    json.dump(M, open(os.path.join(OUT, "metrics.json"), "w"), indent=1)

    L = ["# Force robustness with wheel run-out + felt stiffness noise (outer face)", "",
         f"Stiffness noise: std {STIFF_STD:.0%} around the circumference in every vibration case.",
         "Polishing = sweep phase with the band in contact; 'incl. ramp' adds the flying engage.", "",
         "| Case | Run-out nominal (simulated) | Ctrl | 50 Hz raw amp | Filt out 5-10 N (pol / incl. ramp) "
         "| Raw out 5-10 N (pol / incl. ramp) | Filt std | Raw std | Filt min-max | Raw min-max | Head contact |",
         "|---|---|---|---|---|---|---|---|---|---|---|"]
    for c, m in M.items():
        ro, sim, _, ctrl = CASES[c]
        pf, pr, rf, rr = m["polishing_filt"], m["polishing_raw"], m["incl_ramp_filt"], m["incl_ramp_raw"]
        L.append(f"| {c} | +-{ro:.2f} ({sim:.3f}) mm | {ctrl} | {m['amp50_raw']:.2f} N | "
                 f"{pf['out_pct']:.2f}% / {rf['out_pct']:.2f}% | "
                 f"{pr['out_pct']:.2f}% / {rr['out_pct']:.2f}% | {pf['std']:.3f} N | {pr['std']:.3f} N | "
                 f"{pf['min']:.2f}-{pf['max']:.2f} N | {pr['min']:.2f}-{pr['max']:.2f} N | "
                 f"{m['head_steps']} steps |")
    L += ["", NOTES]
    open(os.path.join(OUT, "vibration.md"), "w").write("\n".join(L) + "\n")
    print("\n".join(L))

    # ---- plot ----
    show = ["baseline", "runout_0.10", "runout_0.10_eq", "runout_0.10_eq_ff"]
    color = {"baseline": "0.3", "runout_0.10": "C0", "runout_0.10_eq": "C3",
             "runout_0.10_eq_ff": "C2", "runout_0.05": "C9", "runout_0.05_eq": "C1",
             "runout_0.05_eq_ff": "C8"}
    nice = lambda c: (f"{c} ({CASES[c][3]})")
    fig = plt.figure(figsize=(13, 11))
    gs = fig.add_gridspec(3, 2, height_ratios=[1, 1, 1.1])
    ax_full = fig.add_subplot(gs[0, :])
    ax_zoom = fig.add_subplot(gs[1, :])
    ax_hist = fig.add_subplot(gs[2, 0])
    ax_bar = fig.add_subplot(gs[2, 1])
    for c in show:
        t = data[c]
        zorder = {"runout_0.10_eq": 1, "runout_0.10": 2, "baseline": 3, "runout_0.10_eq_ff": 4}[c]
        ax_full.plot(t["time_s"], t["band_force_filt_N"], color=color[c], lw=0.5, label=nice(c),
                     zorder=zorder)
        sw = np.flatnonzero(t["phase"] == "sweep")
        t0 = t["time_s"][sw[0]] + 3.0
        z = (t["time_s"] >= t0) & (t["time_s"] < t0 + 0.1)
        ax_zoom.plot(t["time_s"][z] - t0, t["band_force_raw_N"][z], color=color[c], lw=0.6, alpha=0.45)
        ax_zoom.plot(t["time_s"][z] - t0, t["band_force_filt_N"][z], color=color[c], lw=1.8, label=nice(c))
        pol = (t["phase"] == "sweep") & (t["force_ctrl_on"] == 1) & (t["band_force_raw_N"] > 0)
        ax_hist.hist(t["band_force_raw_N"][pol], bins=np.arange(3, 12.01, 0.1), histtype="step",
                     color=color[c], lw=1.4, density=True, label=nice(c))
    for ax in (ax_full, ax_zoom):
        ax.axhspan(LO, HI, color="g", alpha=0.06)
        ax.axhline(LO, color="g", lw=0.8); ax.axhline(HI, color="g", lw=0.8)
        ax.axhline(7.5, color="k", lw=0.6, ls=":")
        ax.set_ylabel("band normal force [N]")
        ax.grid(alpha=0.3)
    ax_full.set_ylim(0, 11)
    ax_full.set_xlabel("time [s]")
    ax_full.set_title("Filtered force, whole outer-face pass (green band = 5-10 N)")
    for h in ax_full.legend(fontsize=8, ncol=4, loc="lower center").get_lines():
        h.set_linewidth(2.5)
    ax_zoom.set_ylim(4, 11)
    ax_zoom.set_xlabel("time from 3 s into the sweep [s]")
    ax_zoom.set_title("0.1 s zoom = 5 wheel revolutions (thin = raw, thick = filtered)")
    ax_zoom.legend(fontsize=8, ncol=4, loc="upper right")
    ax_hist.axvspan(3, LO, color="r", alpha=0.08); ax_hist.axvspan(HI, 12, color="r", alpha=0.08)
    ax_hist.set_xlim(3, 12)
    ax_hist.set_xlabel("raw band force while polishing [N]")
    ax_hist.set_ylabel("density")
    ax_hist.set_title("Raw force distribution (red = outside 5-10 N)")
    ax_hist.legend(fontsize=7)
    names = list(M)
    x = np.arange(len(names))
    ax_bar.bar(x - 0.2, [M[c]["polishing_filt"]["std"] for c in names], 0.4, label="filtered", color="C0")
    ax_bar.bar(x + 0.2, [M[c]["polishing_raw"]["std"] for c in names], 0.4, label="raw", color="C1")
    ax_bar.set_xticks(x, [c.replace("runout_", "") for c in names], rotation=30, ha="right", fontsize=8)
    ax_bar.set_ylabel("force std while polishing [N]")
    ax_bar.set_title("Force std per case (eq = force-equivalent run-out; ff = feedforward)")
    ax_bar.legend(fontsize=8)
    ax_bar.grid(alpha=0.3, axis="y")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "force_plot.png"), dpi=130)
    return M


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    args = [a for a in sys.argv[1:]]
    cases = list(CASES)
    if not args or args[0] != "plot":
        todo = args or cases
        with np.errstate(all="ignore"), Pool(len(todo)) as p:
            p.map(run_case, todo)
    report(cases)
