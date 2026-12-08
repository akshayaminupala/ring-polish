"""Separate experiment: the near-flat corner pass (from shoulder_reach.py) as a force-controlled
MuJoCo pass. Writes only outputs/corner_pass_sim/; no main script, model file or output changes.

Setup
- Felt: the same fixed felt surface as scene_arm.xml, but its sharp cylinder is replaced (in
  memory, via MjSpec) by a convex mesh of the same cylinder with its rim edges rounded to
  RF = 1 mm, matching the shoulder_reach.py case. Same solref/solimp/priority/condim.
- Poses (best for a 1 mm felt corner in outputs/shoulder_reach/reach.json):
    corner_pos: tilt +81 deg, traverse +6.5 mm  -> +Z side face, head hangs past the wheel side
    corner_neg: tilt -81 deg, traverse -6.5 mm  -> -Z side face (mirror image)
- Roll window: 127-233 deg is usable (head >= 0.56 mm from the felt at 1.64 mm indentation);
  the sweep uses 128-232 deg. It polishes the strip next to the head on BOTH sides of it
  (one end of the window each).
- Same as the production pass otherwise: 7.5 N PI controller, flying engage, 3 constant-speed
  sweeps, flying retract, safety stop if the head force > 0.1 N.
- The head-to-felt distance (mj_geomDistance, head hull vs rounded felt) is logged every
  HEAD_EVERY steps.

  python experiments/corner_pass_sim.py          -> both passes (parallel), analysis, plots
  python experiments/corner_pass_sim.py report   -> only redo the analysis from the saved CSVs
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
from matplotlib.patches import Patch
import mujoco
import numpy as np
import trimesh
from PIL import Image

import analyze
import arm_test
import polish_run
from production import ProductionRun
from production_report import PROD_LOGS
import shoulder_reach as SR

OUT = "outputs/corner_pass_sim"
RF = 1.0e-3                    # m, felt corner radius
N_AROUND = 720                 # felt mesh segments around the wheel
N_CORNER = 10                  # segments per rounded corner
ARC = (128.0, 232.0)           # deg, sweep window (usable 127-233, 1 deg kept back)
SPEED = 30.0                   # deg/s
DEPTH_GEOM = 12.70             # mm, slide for 1.64 mm indentation (shoulder_reach geometry)
HEAD_EVERY = 20                # steps between head-distance checks
POSES = {"corner_pos": dict(tilt=81.0, trav=6.5, base="side_pos"),
         "corner_neg": dict(tilt=-81.0, trav=-6.5, base="side_neg")}
FACE_OF = {"corner_pos": "side+Z", "corner_neg": "side-Z"}
LO, HI = 5.0, 10.0


# ---------------------------------------------------------------- model with rounded felt
def rounded_felt_vertices(R=0.05, half=0.01, rf=RF):
    """Vertices of a cylinder (axis = local z) with both rim edges rounded by rf."""
    th = np.linspace(0, 2 * np.pi, N_AROUND, endpoint=False)
    phi = np.linspace(0, np.pi / 2, N_CORNER + 1)
    prof = [(R - rf + rf * np.cos(p), half - rf + rf * np.sin(p)) for p in phi]
    prof += [(r, -z) for r, z in prof]
    v = [(r * np.cos(t), r * np.sin(t), z) for r, z in prof for t in th]
    v += [(0, 0, half), (0, 0, -half)]
    return np.array(v)


def build_model():
    spec = mujoco.MjSpec.from_file("scene_arm.xml")
    mesh = spec.add_mesh()
    mesh.name = "felt_rounded"
    mesh.uservert = rounded_felt_vertices().ravel().tolist()
    g = spec.geom("wheel_geom")
    g.type = mujoco.mjtGeom.mjGEOM_MESH
    g.meshname = "felt_rounded"
    return spec.compile()


class _MujocoProxy:
    """arm_test.Rig loads scene_arm.xml by path; hand it the rounded-felt model instead."""
    def __init__(self, model):
        self._model = model
        outer = self

        class _M:
            @staticmethod
            def from_xml_path(path):
                assert path == "scene_arm.xml"
                return outer._model
        self.MjModel = _M

    def __getattr__(self, name):
        return getattr(mujoco, name)


# ---------------------------------------------------------------- the pass
class CornerRun(ProductionRun):
    def __init__(self, name):
        p = POSES[name]
        arm_test.mujoco = _MujocoProxy(build_model())
        super().__init__(p["base"])
        touch = DEPTH_GEOM - 1.64                       # slide where the band first touches
        self.cfg = dataclasses.replace(self.cfg, name=name, csv=os.path.join(OUT, f"{name}.csv"),
                                       tilt_deg=p["tilt"], traverse_mm=p["trav"],
                                       touch_mm=touch, retract_below_mm=6.0, away_roll_deg=180.0)
        self.fc = polish_run.ForceController(self.dt, lo=self.cfg.retract, hi=self.cfg.touch + 0.005)
        self.arc = ARC
        self.speed = SPEED
        m = self.rig.model
        self.head_id, self.felt_id = m.geom("head_geom").id, m.geom("wheel_geom").id
        self.head_dist = []                              # (time, phase, distance m)
        self._k = 0
        self._ft = np.zeros(6)

    def step(self):
        super().step()
        self._k += 1
        if self._k % HEAD_EVERY == 0:
            dist = mujoco.mj_geomDistance(self.rig.model, self.rig.data, self.head_id,
                                          self.felt_id, 0.02, self._ft)
            self.head_dist.append((self.rig.data.time, self.phase, dist))


def run_pass(name):
    with np.errstate(all="ignore"):
        r = CornerRun(name)
        r.run()
        r.write_csv()
        hd = np.array([(t, d) for t, _, d in r.head_dist])
        ph = np.array([p for _, p, _ in r.head_dist])
        np.savez(os.path.join(OUT, f"{name}_head_dist.npz"), t=hd[:, 0], d=hd[:, 1], phase=ph)
        print(f"{name}: done, head trips {r.head_trips}, min head distance "
              f"{hd[:, 1].min() * 1e3:.3f} mm", flush=True)
    return name


# ---------------------------------------------------------------- analysis
def force_stats(log):
    contact = (log["force_ctrl_on"] == 1) & (log["band_force_raw_N"] > 0)
    sweep = contact & (log["phase"] == "sweep")
    out = {}
    for scope, m in (("polishing", sweep), ("incl_ramp", contact)):
        for kind in ("filt", "raw"):
            f = log[f"band_force_{kind}_N"][m]
            out[f"{scope}_{kind}"] = dict(out_pct=float(100 * np.mean((f < LO) | (f > HI))),
                                          mean=float(f.mean()), std=float(f.std()),
                                          min=float(f.min()), max=float(f.max()))
    out["head_contact_steps"] = int((log["head_force_raw_N"] > 0).sum())
    out["head_force_max_N"] = float(np.nanmax(log["head_force_raw_N"]))
    out["slide_sweep_mm"] = [float(np.nanmin(log["slide_mm"][sweep])),
                             float(np.nanmax(log["slide_mm"][sweep]))]
    return out


def concat(a, b):
    return {k: np.concatenate([a[k], b[k]]) for k in a}


def region_stats(face, gap, area, covered):
    res = {}
    for rname, rm in (("shoulders_60", (gap > 0) & (gap <= 60)), ("strip_10", (gap > 0) & (gap <= 10))):
        for fname, fm in (("all", np.isin(face, ["outer", "side+Z", "side-Z"])),
                          ("outer", face == "outer"), ("side+Z", face == "side+Z"),
                          ("side-Z", face == "side-Z")):
            m = rm & fm
            res[f"{rname}_{fname}"] = float(100 * area[m & covered].sum() / area[m].sum())
    return res


def geometric_cover(logs, fine_c, every=50, thr=0.05e-3):
    """Footprint coverage from the simulated poses: a triangle is polished if it is >= thr
    inside the rounded felt at a logged pose with > 1 N band force."""
    g = SR._geo()
    R, zc = 0.05, SR.WHEEL_TOP - 0.05
    pts = fine_c * 1e-3
    cov = np.zeros(len(pts), bool)
    for log in logs.values():
        idx = np.flatnonzero(log["band_force_filt_N"] > analyze.COVER_FORCE)[::every]
        for i in idx:
            pos, Rm = g.pose(log["tilt_deg"][i], log["traverse_mm"][i] * 1e-3,
                             log["roll_deg"][i], log["slide_mm"][i] * 1e-3)
            cov |= -SR.wheel_sd(g.world(pts, pos, Rm), R, zc, RF) >= thr
    return cov


def render(band, face_vis, masks, path):
    """Band coloured by: production only / added by the corner pass / both / not reached."""
    vis, _, _, _ = analyze.band_regions(band, 0.3)
    files = {}
    colors = {"prod": "0.18 0.72 0.30 1", "corner": "0.15 0.45 0.95 1", "both": "0.05 0.75 0.80 1",
              "none": "0.86 0.18 0.18 1", "inner": "0.78 0.82 0.90 1"}
    for name, m in masks.items():
        if m.any():
            files[name] = os.path.abspath(os.path.join(OUT, f"_vis_{name}.stl"))
            vis.submesh([np.where(m)[0]], append=True).export(files[name])
    assets = "".join(f'<mesh name="{n}" file="{f}" scale=".001 .001 .001" inertia="shell"/>'
                     for n, f in files.items())
    geoms = "".join(f'<geom type="mesh" mesh="{n}" rgba="{colors[n]}" contype="0" conaffinity="0"/>'
                    for n in files)
    xml = f"""<mujoco><compiler inertiafromgeom="false"/>
  <visual><global offwidth="1600" offheight="1200"/><quality shadowsize="4096"/>
          <headlight ambient="0.35 0.35 0.35" diffuse="0.5 0.5 0.5"/></visual>
  <asset>{assets}<mesh name="head" file="{os.path.abspath('head.stl')}" scale=".001 .001 .001"/></asset>
  <worldbody><light pos="0.05 -0.08 0.1" dir="-0.4 0.6 -1"/>
    <light pos="-0.06 0.06 -0.05" dir="0.5 -0.5 0.5" diffuse="0.3 0.3 0.3"/>
    <body quat="0.7071068 0.7071068 0 0"><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
      {geoms}<geom type="mesh" mesh="head" rgba="0.62 0.62 0.64 1" contype="0" conaffinity="0"/>
    </body></worldbody></mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    views = {"Front: +Z side face, near the head": dict(azimuth=90, elevation=0, lookat=[0, 0, 0.008], dist=0.026),
             "Back: -Z side face, near the head": dict(azimuth=-90, elevation=0, lookat=[0, 0, 0.008], dist=0.026),
             "Outer face beside the head, +Z side up": dict(azimuth=0, elevation=-20, lookat=[0.006, 0, 0.007], dist=0.024),
             "Whole ring, 3/4 view": dict(azimuth=130, elevation=-28, lookat=[0, 0, 0.0025], dist=0.036)}
    imgs = []
    with mujoco.Renderer(m, 900, 1200) as r:
        for title, v in views.items():
            cam = mujoco.MjvCamera()
            cam.lookat[:] = v["lookat"]
            cam.distance, cam.azimuth, cam.elevation = v["dist"], v["azimuth"], v["elevation"]
            r.update_scene(d, camera=cam)
            imgs.append((title, r.render()))
    fig, axes = plt.subplots(2, 2, figsize=(11, 14))
    for ax, (title, img) in zip(axes.ravel(), imgs):
        ax.imshow(img)
        ax.set_title(title)
        ax.axis("off")
    fig.legend(handles=[Patch(color=(0.18, 0.72, 0.30), label="production run only"),
                        Patch(color=(0.15, 0.45, 0.95), label="added by the corner pass"),
                        Patch(color=(0.05, 0.75, 0.80), label="both"),
                        Patch(color=(0.86, 0.18, 0.18), label="not reached"),
                        Patch(color=(0.78, 0.82, 0.90), label="inner face (not a target)"),
                        Patch(color=(0.62, 0.62, 0.64), label="head / prongs")],
               loc="lower center", ncol=3)
    fig.suptitle("Coverage: production run + near-flat corner pass (contact-line rule, as analyze.py)")
    fig.tight_layout(rect=(0, 0.05, 1, 0.97), h_pad=2.5)
    fig.savefig(path, dpi=110)
    plt.close(fig)
    for f in files.values():
        os.remove(f)


def force_plot(logs, heads, path):
    fig, axes = plt.subplots(3, 2, figsize=(15, 9), sharex="col",
                             gridspec_kw={"height_ratios": [3, 1.4, 1.2]})
    for j, (name, log) in enumerate(logs.items()):
        t = log["time_s"]
        ax, axh, axr = axes[0, j], axes[1, j], axes[2, j]
        sw = log["phase"] == "sweep"
        if sw.any():
            for a in (ax, axh, axr):
                a.axvspan(t[sw][0], t[sw][-1], color="#cfe8cf", alpha=0.5, lw=0)
        ax.plot(t, log["band_force_raw_N"], color="0.6", lw=0.4, label="raw")
        ax.plot(t, log["band_force_filt_N"], color="C0", lw=1.0, label="filtered")
        ax.plot(t, log["head_force_raw_N"], color="C3", lw=1.0, label="head force (raw)")
        ax.axhspan(LO, HI, color="g", alpha=0.06)
        ax.axhline(LO, color="g", lw=0.8); ax.axhline(HI, color="g", lw=0.8)
        ax.axhline(7.5, color="k", lw=0.6, ls=":")
        ax.set_ylim(-0.5, 12)
        ax.set_ylabel("force [N]")
        ax.set_title(f"{name}: tilt {POSES[name]['tilt']:+.0f} deg, traverse {POSES[name]['trav']:+.1f} mm "
                     "(green = sweeping)")
        ax.legend(fontsize=8, loc="upper left")
        h = heads[name]
        axh.plot(h["t"], h["d"] * 1e3, color="C3", lw=1)
        axh.axhline(0.5, color="k", ls=":", lw=0.8, label="0.5 mm margin")
        axh.axhline(0.0, color="C3", ls="--", lw=0.8)
        axh.set_ylim(-0.2, 8)
        axh.set_ylabel("head-felt\ndistance [mm]")
        axh.legend(fontsize=8, loc="upper right")
        axr.plot(t, log["roll_deg"], color="C1", lw=1)
        axr.axhspan(*ARC, color="C1", alpha=0.08)
        axr.set_ylabel("roll [deg]")
        axr.set_xlabel("time [s]")
        for a in (ax, axh, axr):
            a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def report():
    logs = {n: analyze.load_log(os.path.join(OUT, f"{n}.csv")) for n in POSES}
    heads = {n: dict(np.load(os.path.join(OUT, f"{n}_head_dist.npz"))) for n in POSES}
    F = {n: force_stats(l) for n, l in logs.items()}
    for n in POSES:
        h = heads[n]
        sw = h["phase"] == "sweep"
        F[n]["head_dist_min_mm"] = float(h["d"].min() * 1e3)
        F[n]["head_dist_min_sweep_mm"] = float(h["d"][sw].min() * 1e3) if sw.any() else None
        i = int(np.argmin(h["d"]))
        F[n]["head_dist_min_at"] = dict(time=float(h["t"][i]), phase=str(h["phase"][i]))

    # ---- coverage
    band = trimesh.load("band.stl")
    fine, face, ang, area = analyze.band_regions(band, 0.1)
    head_lo, head_hi = SR._geo().head_lo, SR._geo().head_hi
    gap = np.maximum(head_lo - ang, ang - head_hi)
    prod = {p: analyze.load_log(f) for p, f in PROD_LOGS.items()}
    corner_as_pass = {POSES[n]["base"]: l for n, l in logs.items()}     # contact lines on its side face
    c_prod = analyze.covered_mask(face, fine.triangles_center, prod)
    c_corner = analyze.covered_mask(face, fine.triangles_center, corner_as_pass)
    both = dict(prod)
    for p, l in corner_as_pass.items():
        both[p] = concat(prod[p], l)
    c_union = analyze.covered_mask(face, fine.triangles_center, both)
    c_geo = geometric_cover(logs, fine.triangles_center)
    C = {"production": region_stats(face, gap, area, c_prod),
         "corner_pass_alone": region_stats(face, gap, area, c_corner),
         "production_plus_corner": region_stats(face, gap, area, c_union),
         "corner_geometric_footprint": region_stats(face, gap, area, c_geo),
         "production_plus_corner_geometric": region_stats(face, gap, area, c_prod | c_geo)}
    # closest polished point to the head per face
    reach = {}
    for k, cm in (("production", c_prod), ("corner (contact lines)", c_corner),
                  ("corner (geometric footprint)", c_geo)):
        reach[k] = {}
        for f in ("outer", "side+Z", "side-Z"):
            m = (face == f) & cm & (gap > 0)
            reach[k][f] = float(gap[m].min()) if m.any() else None

    json.dump(dict(force=F, coverage=C, reach_deg=reach), open(os.path.join(OUT, "metrics.json"), "w"),
              indent=1)

    # ---- text
    L = ["# Near-flat corner pass in MuJoCo (force-controlled, rounded 1 mm felt corner)", "",
         f"Poses: corner_pos tilt +81 deg / traverse +6.5 mm (+Z side face); corner_neg tilt -81 / "
         f"-6.5 mm (-Z side face). Roll swept {ARC[0]:.0f}->{ARC[1]:.0f} deg, 3 sweeps at {SPEED:.0f} deg/s, "
         "7.5 N PI controller, flying engage/retract.", "",
         "## Force and head", "",
         "| Pass | Filt out 5-10 N (polishing / incl. ramp) | Raw out 5-10 N (polishing / incl. ramp) "
         "| Filt mean / std / min-max (polishing) | Head contact | Closest head-felt distance (sweep / whole pass) "
         "| Slide during sweep |", "|---|---|---|---|---|---|---|"]
    for n, f in F.items():
        pf, rf_, pr, rr = f["polishing_filt"], f["incl_ramp_filt"], f["polishing_raw"], f["incl_ramp_raw"]
        L.append(f"| {n} | {pf['out_pct']:.2f}% / {rf_['out_pct']:.2f}% | {pr['out_pct']:.2f}% / "
                 f"{rr['out_pct']:.2f}% | {pf['mean']:.2f} / {pf['std']:.2f} / {pf['min']:.2f}-{pf['max']:.2f} N | "
                 f"{f['head_contact_steps']} steps (max {f['head_force_max_N']:.2f} N) | "
                 f"{f['head_dist_min_sweep_mm']:.2f} / {f['head_dist_min_mm']:.2f} mm "
                 f"({f['head_dist_min_at']['phase']}) | {f['slide_sweep_mm'][0]:.2f}-{f['slide_sweep_mm'][1]:.2f} mm |")
    L += ["", "## Coverage (shoulders_60 = within 60 deg of the head edge; strip_10 = within 10 deg)", "",
          "Contact-line rule = analyze.py's rule (each contact marks a line across the face it is on, "
          "0.5 mm, > 1 N). Geometric footprint = band surface >= 0.05 mm inside the rounded felt at the "
          "simulated poses (> 1 N).", "",
          "| Coverage | Shoulders_60 all | outer / +Z / -Z | Strip_10 all | outer / +Z / -Z |",
          "|---|---|---|---|---|"]
    for k, c in C.items():
        L.append(f"| {k} | {c['shoulders_60_all']:.1f}% | {c['shoulders_60_outer']:.1f} / "
                 f"{c['shoulders_60_side+Z']:.1f} / {c['shoulders_60_side-Z']:.1f}% | {c['strip_10_all']:.1f}% | "
                 f"{c['strip_10_outer']:.1f} / {c['strip_10_side+Z']:.1f} / {c['strip_10_side-Z']:.1f}% |")
    L += ["", "Closest polished point to the head edge (deg of band angle; outer / +Z / -Z):"]
    for k, r in reach.items():
        L.append(f"- {k}: " + " / ".join("none" if v is None else f"{v:.1f}" for v in r.values()))
    text = "\n".join(L) + "\n"
    open(os.path.join(OUT, "corner_pass.md"), "w").write(text)
    print(text)

    force_plot(logs, heads, os.path.join(OUT, "force_plot.png"))
    vis, vface, vang, _ = analyze.band_regions(band, 0.3)
    vp = analyze.covered_mask(vface, vis.triangles_center, prod)
    vc = analyze.covered_mask(vface, vis.triangles_center, corner_as_pass)
    inner = vface == "inner"
    masks = {"prod": vp & ~vc & ~inner, "corner": vc & ~vp & ~inner, "both": vp & vc & ~inner,
             "none": ~vp & ~vc & ~inner, "inner": inner}
    render(band, vface, masks, os.path.join(OUT, "coverage_views.png"))


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    if "report" not in sys.argv:
        with Pool(len(POSES)) as p:
            p.map(run_pass, list(POSES))
    with np.errstate(all="ignore"):
        report()
