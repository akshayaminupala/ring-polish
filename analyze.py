"""Measurements and visuals from all polishing logs -> outputs/

Logs: polish_log.csv (outer face, tilt 0), polish_log_side_pos.csv (+Z side face, tilt +90),
      polish_log_side_neg.csv (-Z side face, tilt -90)

  python analyze.py            (everything, incl. re-simulating the outer pass for the GIF)
  python analyze.py --no-video (skip the GIF)
"""
import csv
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from matplotlib.lines import Line2D
import mujoco
import numpy as np
import trimesh
from PIL import Image, ImageDraw
from scipy.spatial import cKDTree

OUT = "outputs"
os.makedirs(OUT, exist_ok=True)

DT = 1e-4
BAND_LO, BAND_HI = 5.0, 10.0
COVER_FORCE = 1.0          # N, filtered total band force needed for a step to count
CONTACT_MIN = 0.1          # N, a single contact must carry at least this much to count
COVER_DIST = 0.5           # mm, triangle within this distance of a contact line = covered
R_IN, R_OUT, HALF_W = 8.25, 9.75, 0.9
SHOULDER = (135.0, 225.0)  # "shoulders" = band within +-45 deg of the stone (incl. the bridge)

LOGS = {"outer": "polish_log.csv", "side_pos": "polish_log_side_pos.csv",
        "side_neg": "polish_log_side_neg.csv"}
PASS_LABEL = {"outer": "outer face (tilt 0)", "side_pos": "+Z side face (tilt +90)",
              "side_neg": "-Z side face (tilt -90)"}
FACE_OF_PASS = {"outer": "outer", "side_pos": "side+Z", "side_neg": "side-Z"}

POLISH = {"clean_A", "clean_B", "probe_A", "probe_B", "sweep"}   # "sweep" = production run
GROUP = {"sweep": "polishing", "clean_A": "polishing", "clean_B": "polishing", "probe_A": "probe", "probe_B": "probe",
         "engage": "engage", "retract": "retract / transit", "transit": "retract / transit",
         "backoff_A": "retract / transit", "backoff_B": "retract / transit",
         "setup": "retract / transit", "start": "start", "done": "retract / transit"}
GROUP_COLOR = {"polishing": "#cfe8cf", "probe": "#fde2b8", "engage": "#cfe0f5",
               "retract / transit": "#e6e6e6", "start": "#ffffff"}


# ---------------------------------------------------------------- load logs
def load_log(path):
    with open(path) as f:
        rd = csv.reader(f)
        header = next(rd)
        rows = list(rd)
    col = {h: i for i, h in enumerate(header)}
    text = {"phase", "pass", "band_contacts"}

    def num(name):
        return np.array([float(r[col[name]]) if r[col[name]] != "" else np.nan for r in rows])

    log = {h: num(h) for h in header if h not in text}
    for h in text:
        log[h] = np.array([r[col[h]] for r in rows], dtype=object)
    return log


def head_limits(log):
    """Closest roll angles with no head contact, from the 'last_clean' logic of the probes."""
    out = {}
    for name in ("probe_A", "probe_B"):
        m = log["phase"] == name
        idx = np.where(m)[0]
        head = log["head_force_raw_N"][idx] > 0
        first = idx[np.argmax(head)] if head.any() else idx[-1]
        out[name] = float(log["roll_deg"][first - 1])
    return out


# ---------------------------------------------------------------- numbers
def force_stats(log):
    ctrl = log["force_ctrl_on"] == 1
    touch = log["band_force_raw_N"] > 0
    polishing = ctrl & touch & np.isin(log["phase"], list(POLISH))
    with_ramp = ctrl & touch
    s = {}
    for label, sel in (("polishing", polishing), ("incl_ramp_in", with_ramp)):
        for kind, key in (("filtered", "band_force_filt_N"), ("raw", "band_force_raw_N")):
            f = log[key][sel]
            s[f"{label}_{kind}_pct_outside"] = 100.0 * np.mean((f < BAND_LO) | (f > BAND_HI))
        s[f"{label}_steps"] = int(sel.sum())
    f, r = log["band_force_filt_N"][polishing], log["band_force_raw_N"][polishing]
    s.update(polish_filt_mean=f.mean(), polish_filt_std=f.std(), polish_filt_min=f.min(),
             polish_filt_max=f.max(), polish_raw_std=r.std(), polish_raw_min=r.min(),
             polish_raw_max=r.max(), polish_time_s=polishing.sum() * DT)
    return s


def prong_stats(log):
    head = log["head_force_raw_N"] > 0
    phases = sorted(set(log["phase"][head]))
    return dict(steps=int(head.sum()), time_ms=head.sum() * DT * 1000,
                peak_raw_N=float(log["head_force_raw_N"].max()),
                peak_filt_N=float(log["head_force_filt_N"].max()),
                phases=phases, only_in_probes=all(p.startswith(("probe", "backoff")) for p in phases))


def combine(stats_list, keys_weight):
    """Step-weighted combination of per-pass percentages."""
    out = {}
    for key, wkey in keys_weight.items():
        w = np.array([s[wkey] for s in stats_list], dtype=float)
        v = np.array([s[key] for s in stats_list], dtype=float)
        out[key] = float((v * w).sum() / w.sum())
    return out


# ---------------------------------------------------------------- coverage
def band_regions(mesh, max_edge):
    """Subdivide the band and label every small triangle by face and angle."""
    v, f = trimesh.remesh.subdivide_to_size(mesh.vertices, mesh.faces, max_edge=max_edge)
    fine = trimesh.Trimesh(v, f, process=False)
    c, n, area = fine.triangles_center, fine.face_normals, fine.area_faces
    r = np.hypot(c[:, 0], c[:, 1])
    nr = (n[:, 0] * c[:, 0] + n[:, 1] * c[:, 1]) / r
    face = np.where(n[:, 2] > 0.9, "side+Z",
           np.where(n[:, 2] < -0.9, "side-Z",
           np.where(nr > 0.7, "outer", np.where(nr < -0.7, "inner", "bridge"))))
    ang = np.degrees(np.arctan2(c[:, 0], -c[:, 1])) % 360   # 0 = opposite the stone, 180 = stone
    return fine, face, ang, area


def contact_angles(log, min_force=CONTACT_MIN):
    """Angles (around the band) of every logged contact that carried real force."""
    ok = (log["band_force_filt_N"] > COVER_FORCE) & (log["band_contacts"] != "")
    angs = []
    for s in log["band_contacts"][ok]:
        for c in s.split(";"):
            x, y, z, f = map(float, c.split(":"))
            if f >= min_force:
                angs.append(np.degrees(np.arctan2(x, -y)) % 360)
    return np.unique(np.round(np.array(angs), 2))


def line_points(face, angs):
    """Each contact -> a line across the full face it pressed on.

    outer face: line along the finger axis, z = -0.9..+0.9 mm, at r = 9.75 mm
    side face : radial line, r = 8.25..9.75 mm, on the face plane z = +-0.9 mm
    (MuJoCo puts the contact point halfway into the felt/band overlap; we only use its
    angle and put the line on the real surface.)"""
    phi = np.radians(angs)[:, None]
    if face == "outer":
        z = np.linspace(-HALF_W, HALF_W, 37)[None, :]
        x, y, zz = R_OUT * np.sin(phi) + 0 * z, -R_OUT * np.cos(phi) + 0 * z, z + 0 * phi
    else:
        r = np.linspace(R_IN, R_OUT, 31)[None, :]
        x, y = r * np.sin(phi), -r * np.cos(phi)
        zz = np.full_like(x, HALF_W if face == "side+Z" else -HALF_W)
    return np.stack([x.ravel(), y.ravel(), zz.ravel()], axis=1)


def covered_mask(face, centers, logs, min_force=CONTACT_MIN):
    """A triangle is covered only by contacts from the pass that pressed on ITS face."""
    covered = np.zeros(len(centers), bool)
    for p, log in logs.items():
        f = FACE_OF_PASS[p]
        m = face == f
        angs = contact_angles(log, min_force)
        if not m.any() or len(angs) == 0:
            continue
        d, _ = cKDTree(line_points(f, angs)).query(centers[m],
                                                    distance_upper_bound=COVER_DIST + 1e-9)
        covered[np.where(m)[0][d <= COVER_DIST]] = True
    return covered


def coverage(logs, band_mesh, min_force=CONTACT_MIN):
    fine, face, ang, area = band_regions(band_mesh, 0.1)
    covered = covered_mask(face, fine.triangles_center, logs, min_force)
    exterior = face != "inner"
    shoulder = (ang >= SHOULDER[0]) & (ang <= SHOULDER[1]) & exterior
    groups = {
        "outer face": face == "outer",
        "+Z side face": face == "side+Z",
        "-Z side face": face == "side-Z",
        "shoulders (+-45 deg of stone, incl. bridge)": shoulder,
        "inner face (finger side)": face == "inner",
        "all exterior band surface": exterior,
    }
    res = {}
    for name, m in groups.items():
        res[name] = dict(area_mm2=float(area[m].sum()), covered_mm2=float(area[m & covered].sum()),
                         pct=float(100 * area[m & covered].sum() / area[m].sum()))
    # angular gaps (band angle) per face: where nothing was reached
    for f in ("outer", "side+Z", "side-Z"):
        m = (face == f) & covered
        a = ang[m]
        near = a[(a > 60) & (a < 300)]
        res[f"_reach_{f}"] = [float(near[near < 180].max()), float(near[near > 180].min())] \
            if len(near) else None
    return fine, face, covered, res


# ---------------------------------------------------------------- plots
def force_plot(logs, limits, path):
    order = ["outer", "side_pos", "side_neg"]
    fig, axes = plt.subplots(2, 3, figsize=(17, 6.5), sharey="row",
                             gridspec_kw={"height_ratios": [3, 1.3], "wspace": 0.04})
    step = 10
    for j, p in enumerate(order):
        log, ax, ax2 = logs[p], axes[0, j], axes[1, j]
        t = log["time_s"]
        grp = np.array([GROUP.get(ph, "retract / transit") for ph in log["phase"]])
        start = 0
        for i in range(1, len(t) + 1):
            if i == len(t) or grp[i] != grp[start]:
                for a in (ax, ax2):
                    a.axvspan(t[start], t[i - 1], color=GROUP_COLOR[grp[start]], lw=0, zorder=0)
                start = i
        ax.axhspan(BAND_LO, BAND_HI, color="#2e7d32", alpha=0.12, zorder=1)
        ax.axhline(7.5, color="#2e7d32", lw=0.8, ls="--", zorder=1)
        ax.plot(t[::step], log["band_force_filt_N"][::step], color="#1f3b73", lw=0.9, zorder=3)
        head = log["head_force_raw_N"] > 0
        if head.any():
            th = t[head]
            ev = th[np.r_[True, np.diff(th) > 0.01]]
            for x in ev:
                ax.axvline(x, color="#c62828", lw=1.2, zorder=4)
            ax.scatter(ev, [11.2] * len(ev), marker="v", color="#c62828", s=55, zorder=5)
        ax.set_title(PASS_LABEL[p])
        ax.set_ylim(0, 12)
        ax.set_xlim(t[0], t[-1])
        ax.tick_params(labelbottom=False)
        ax2.plot(t[::step], log["roll_deg"][::step], ".", ms=0.8, color="#444")
        lo, hi = limits[p]                         # head zone goes from lo up through the stone to hi
        if lo < hi:
            ax2.axhspan(lo, hi, color="#c62828", alpha=0.12)
        else:
            ax2.axhspan(lo, 360, color="#c62828", alpha=0.12)
            ax2.axhspan(0, hi, color="#c62828", alpha=0.12)
        ax2.set_ylim(0, 360)
        ax2.set_yticks([0, 90, 180, 270, 360])
        ax2.set_xlim(t[0], t[-1])
        ax2.set_xlabel("time in pass [s]")
    axes[0, 0].set_ylabel("filtered band force [N]")
    axes[1, 0].set_ylabel("roll [deg]")
    legend = [Patch(color=GROUP_COLOR[g], label=g) for g in
              ("polishing", "probe", "engage", "retract / transit")]
    legend += [Patch(color="#2e7d32", alpha=0.25, label="5-10 N target band"),
               Line2D([], [], color="#c62828", marker="v", label="head (prong) contact"),
               Patch(color="#c62828", alpha=0.2, label="head zone (roll)")]
    fig.legend(handles=legend, loc="upper center", ncol=7, fontsize=9, frameon=False,
               bbox_to_anchor=(0.5, 0.965))
    fig.suptitle("Band contact force: outer-face pass and both side-face passes", y=0.995)
    fig.subplots_adjust(left=0.05, right=0.99, top=0.86, bottom=0.08, hspace=0.06)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def render_coverage(band_mesh, logs, out_prefix):
    """Render green/red band + gray head with MuJoCo's offscreen renderer."""
    vis, face, _, _ = band_regions(band_mesh, 0.3)   # coarser copy: MuJoCo STL limit 200k faces
    covered = covered_mask(face, vis.triangles_center, logs)
    files = {}
    for name, mask in (("covered", covered), ("uncovered", ~covered)):
        files[name] = os.path.abspath(os.path.join(OUT, f"band_{name}.stl"))
        vis.submesh([np.where(mask)[0]], append=True).export(files[name])
    xml = f"""
<mujoco>
  <compiler inertiafromgeom="false"/>
  <visual><global offwidth="1600" offheight="1200"/><quality shadowsize="4096"/>
          <headlight ambient="0.35 0.35 0.35" diffuse="0.5 0.5 0.5"/></visual>
  <asset>
    <mesh name="cov" file="{files['covered']}" scale=".001 .001 .001" inertia="shell"/>
    <mesh name="unc" file="{files['uncovered']}" scale=".001 .001 .001" inertia="shell"/>
    <mesh name="head" file="{os.path.abspath('head.stl')}" scale=".001 .001 .001"/>
  </asset>
  <worldbody>
    <light pos="0.05 -0.08 0.1" dir="-0.4 0.6 -1"/>
    <light pos="-0.06 0.06 -0.05" dir="0.5 -0.5 0.5" diffuse="0.3 0.3 0.3"/>
    <body quat="0.7071068 0.7071068 0 0">
      <inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
      <geom type="mesh" mesh="cov" rgba="0.18 0.72 0.30 1" contype="0" conaffinity="0"/>
      <geom type="mesh" mesh="unc" rgba="0.86 0.18 0.18 1" contype="0" conaffinity="0"/>
      <geom type="mesh" mesh="head" rgba="0.62 0.62 0.64 1" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    # The ring's +Z axis points along world -Y here (finger hole along Y, stone up).
    views = {
        "front": ("Front: +Z side face", dict(azimuth=90, elevation=0)),
        "back": ("Back: -Z side face", dict(azimuth=-90, elevation=0)),
        "three_quarter": ("3/4 view from above (stone side)", dict(azimuth=130, elevation=-28)),
        "three_quarter_below": ("3/4 view from below", dict(azimuth=50, elevation=30)),
    }
    imgs = {}
    with mujoco.Renderer(m, 900, 1200) as r:
        for name, (_, v) in views.items():
            cam = mujoco.MjvCamera()
            cam.lookat[:] = [0, 0, 0.0025]
            cam.distance = 0.036
            cam.azimuth, cam.elevation = v["azimuth"], v["elevation"]
            r.update_scene(d, camera=cam)
            imgs[name] = r.render()
            Image.fromarray(imgs[name]).save(f"{out_prefix}_{name}.png")
    fig, axes = plt.subplots(2, 2, figsize=(12, 9.6))
    for ax, (name, img) in zip(axes.ravel(), imgs.items()):
        ax.imshow(img)
        ax.set_title(views[name][0])
        ax.axis("off")
    fig.legend(handles=[Patch(color=(0.18, 0.72, 0.30), label="band polished"),
                        Patch(color=(0.86, 0.18, 0.18), label="band not reached"),
                        Patch(color=(0.62, 0.62, 0.64), label="head / prongs (not a target)")],
               loc="lower center", ncol=3)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(f"{out_prefix}_views.png", dpi=110)
    plt.close(fig)


# ---------------------------------------------------------------- video
def make_gif(path, pass_name="outer", fps=15, speed=1.5, size=(480, 360)):
    """Re-simulate a (deterministic) pass and capture offscreen frames."""
    from polish_run import PolishRun, PASSES
    run = PolishRun(PASSES[pass_name])
    m, d = run.rig.model, run.rig.data
    m.vis.global_.offwidth, m.vis.global_.offheight = size
    renderer = mujoco.Renderer(m, size[1], size[0])
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0, 0, 0.255]
    cam.distance, cam.azimuth, cam.elevation = 0.10, 120, -15
    frames, next_t = [], [0.0]

    def capture():
        if d.time + 1e-12 < next_t[0]:
            return
        next_t[0] += speed / fps
        renderer.update_scene(d, camera=cam)
        im = Image.fromarray(renderer.render())
        s = run.rig.sensor
        draw = ImageDraw.Draw(im)
        txt = (f"t={d.time:5.2f}s  {GROUP.get(run.phase, run.phase):17s}"
               f" roll={np.degrees(run.rig.get('roll')) % 360:5.1f}  "
               f"band={s.filt['band_n']:4.1f}N  head={s.filt['head_n']:4.1f}N")
        draw.rectangle([0, 0, size[0], 18], fill=(0, 0, 0))
        draw.text((4, 3), txt, fill=(255, 255, 255))
        draw.text((4, size[1] - 14), f"{speed:g}x speed", fill=(255, 255, 255))
        frames.append(im.convert("P", palette=Image.ADAPTIVE, colors=128))

    run.rig.on_step = capture
    run.run()
    renderer.close()
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=int(1000 / fps),
                   loop=0, optimize=True)
    return len(frames), len(frames) / fps


# ---------------------------------------------------------------- main
def main():
    logs = {p: load_log(f) for p, f in LOGS.items()}
    fstats = {p: force_stats(l) for p, l in logs.items()}
    pstats = {p: prong_stats(l) for p, l in logs.items()}
    lim = {p: head_limits(l) for p, l in logs.items()}
    # head zone runs from the 'up' probe limit (A) through the stone to the 'down' limit (B)
    zones = {p: (lim[p]["probe_A"], lim[p]["probe_B"]) for p in logs}
    zone_w = {p: (b - a) % 360 for p, (a, b) in zones.items()}

    band = trimesh.load("band.stl")
    fine, face, covered, cov = coverage(logs, band)
    sens = {f: coverage(logs, band, f)[3] for f in (0.05, 0.3)}

    force_plot(logs, zones, os.path.join(OUT, "force_plot.png"))
    render_coverage(band, logs, os.path.join(OUT, "coverage"))
    gif_info = None
    if "--no-video" not in sys.argv:
        gif_info = make_gif(os.path.join(OUT, "polishing_run.gif"))

    allf = combine(list(fstats.values()),
                   {"polishing_filtered_pct_outside": "polishing_steps",
                    "polishing_raw_pct_outside": "polishing_steps",
                    "incl_ramp_in_filtered_pct_outside": "incl_ramp_in_steps",
                    "incl_ramp_in_raw_pct_outside": "incl_ramp_in_steps"})

    # outer face share inside the outer pass's head zone
    a, b = zones["outer"]
    ang_o = np.degrees(np.arctan2(fine.triangles_center[:, 0], -fine.triangles_center[:, 1])) % 360
    outer = face == "outer"
    skipped_outer = 100 * fine.area_faces[outer & (ang_o > a) & (ang_o < b)].sum() / \
        fine.area_faces[outer].sum()

    # ---- summary table ----
    L = ["| Metric | Value |", "|---|---|"]
    L.append(f"| Passes | outer face (tilt 0), +Z side face (tilt +90), -Z side face (tilt -90); "
             f"3000 rpm, 7.5 N target; {sum(l['time_s'][-1] for l in logs.values()):.1f} s simulated |")
    for name in ("outer face", "+Z side face", "-Z side face",
                 "shoulders (+-45 deg of stone, incl. bridge)", "inner face (finger side)",
                 "all exterior band surface"):
        c = cov[name]
        L.append(f"| Coverage - {name} | **{c['pct']:.1f}%** "
                 f"({c['covered_mm2']:.1f} of {c['area_mm2']:.1f} mm2) |")
    for p in logs:
        s = fstats[p]
        L.append(f"| Force, {PASS_LABEL[p]} | filtered outside 5-10 N: "
                 f"**{s['polishing_filtered_pct_outside']:.2f}%** polishing only / "
                 f"{s['incl_ramp_in_filtered_pct_outside']:.2f}% incl. ramp-in; raw: "
                 f"{s['polishing_raw_pct_outside']:.2f}% / {s['incl_ramp_in_raw_pct_outside']:.2f}%; "
                 f"filtered mean {s['polish_filt_mean']:.2f} N, std {s['polish_filt_std']:.2f} N |")
    L.append(f"| Force, all passes | filtered outside 5-10 N: "
             f"**{allf['polishing_filtered_pct_outside']:.2f}%** polishing only / "
             f"{allf['incl_ramp_in_filtered_pct_outside']:.2f}% incl. ramp-in; raw: "
             f"{allf['polishing_raw_pct_outside']:.2f}% / {allf['incl_ramp_in_raw_pct_outside']:.2f}% |")
    for p in logs:
        ps = pstats[p]
        L.append(f"| Prong contact, {PASS_LABEL[p]} | {ps['steps']} steps = {ps['time_ms']:.1f} ms; "
                 f"peak {ps['peak_raw_N']:.2f} N raw / {ps['peak_filt_N']:.2f} N filtered; "
                 f"only during probes: {'yes' if ps['only_in_probes'] else 'NO'} |")
    for p in logs:
        a_, b_ = zones[p]
        L.append(f"| Head zone (roll skipped), {PASS_LABEL[p]} | {a_:.1f} -> {b_:.1f} deg through "
                 f"the stone = **{zone_w[p]:.1f} deg** |")
    L.append(f"| Outer face inside the outer pass's head zone | **{skipped_outer:.1f}%** of outer face |")
    table = "\n".join(L)

    reach = {f: ("none" if cov[f"_reach_{f}"] is None else
                 "%.1f / %.1f deg" % tuple(cov[f"_reach_{f}"])) for f in ("outer", "side+Z", "side-Z")}
    sens_lines = "\n".join(
        f"    contact >= {thr:<4} N: outer {r['outer face']['pct']:.1f}%, +Z side "
        f"{r['+Z side face']['pct']:.1f}%, -Z side {r['-Z side face']['pct']:.1f}%, shoulders "
        f"{r['shoulders (+-45 deg of stone, incl. bridge)']['pct']:.1f}%"
        for thr, r in ((0.05, sens[0.05]), (CONTACT_MIN, cov), (0.3, sens[0.3])))

    notes = f"""
Method notes
- Collision model: the band collides as 36 convex 10-degree sectors (not one convex hull,
  which would fill in the finger hole). Pressed into the soft felt, a face touches as a
  PATCH of several contacts; each contact is logged with its own normal force.
- Coverage counts a contact only if (a) the filtered total band force was > {COVER_FORCE} N and
  (b) that contact itself carried >= {CONTACT_MIN} N (patch edges carry ~0.01 N).
  Each counted contact stands for a LINE across the face it pressed on:
    outer face: across the full {2*HALF_W:.1f} mm width (flat face, parallel to the rim)
    side face : radially across the full {R_OUT-R_IN:.1f} mm width (the rim's top line runs
                radially across the flat face)
  A triangle (mesh subdivided to <= 0.1 mm edges) is covered if such a line passed within
  {COVER_DIST} mm of it. Lines only credit triangles of the SAME face: outer-face contacts
  never count for the side faces (no edge tolerance carried over), and vice versa.
- Sensitivity to the per-contact force threshold:
{sens_lines}
- Shoulders = all exterior band surface (outer, both sides, bridge) within
  {SHOULDER[0]:.0f}-{SHOULDER[1]:.0f} deg around the band (stone at 180 deg); overlaps the per-face rows.
- Furthest band angles reached either side of the stone (0 = opposite the stone, 180 = under it):
    outer face {reach['outer']}, +Z side {reach['side+Z']}, -Z side {reach['side-Z']}
  Coverage reaches further toward the stone than the roll limits suggest because a whole
  felt patch (~+-30 deg on the outer face, ~+-40 deg on a side face) is in contact.
  Past the outer-face roll limits (about 122-153 and 207-235 deg) only the STATIONARY edge of
  that patch touches, lightly (< 0.3 N per contact), and MuJoCo reports one point per 10-deg
  sector there, so that arc shows thin uncovered stripes in the picture. Treat it as lightly
  touched; the 0.3 N row above is the conservative coverage figure.
- The side-face force dips briefly every ~10 deg of roll (still inside 5-10 N): that is a
  sector seam passing the wheel edge, an artefact of the 36-sector collision model.
- Side passes: tilt +-90 deg lays the ring flat; a traverse slide hangs it 17.25 mm past the
  wheel's centre plane so only one strip of the side face rests on the 20 mm-wide felt. The
  head sticks out 2.0 mm past each side face, so it hits whenever it is over the felt; the
  measured head zone is ~{np.mean([zone_w['side_pos'], zone_w['side_neg']]):.0f} deg of roll on each side (vs {zone_w['outer']:.0f} deg for the outer face).
- Raw force = per-step sum of mj_contactForce normals over the band; filtered = that signal
  through a first-order low-pass (tau = 3 ms), like a real force sensor. "Polishing only" =
  force-controlled sweeps and probes; "incl. ramp-in" adds the engage phases.
- Head contact is longer on the side passes (~0.23 s each) because there the head first
  touches the felt very lightly (<0.1 N) and the creep (15 deg/s) continues until the
  FILTERED head force passes the 0.1 N trip; peak head force stayed <= 0.34 N.
- Honesty note: the force trace is unusually smooth. The felt contact surface is a FIXED
  cylinder and the wheel's friction is applied by hand (mu * normal force along the rim
  motion), because MuJoCo's solver throws the ring off a surface sliding at 15.7 m/s.
  No wheel run-out, imbalance, vibration, felt wear or compound is modelled, so real
  force noise would be noticeably higher.
"""
    with open(os.path.join(OUT, "summary.md"), "w") as f:
        f.write("# Ring polishing - results (outer face + both side faces)\n\n" + table + "\n" + notes)
    with open(os.path.join(OUT, "metrics.json"), "w") as f:
        json.dump({"force": fstats, "force_all": allf, "prong": pstats, "head_zone_deg": zones,
                   "head_zone_width_deg": zone_w, "coverage": cov,
                   "coverage_sensitivity": sens}, f, indent=2, default=float)
    print(table)
    print(notes)
    if gif_info:
        print(f"GIF: {gif_info[0]} frames, {gif_info[1]:.1f} s")
    print("Files in outputs/:")
    for fn in sorted(os.listdir(OUT)):
        print(f"  {fn:34s} {os.path.getsize(os.path.join(OUT, fn))/1024:9.0f} KB")


if __name__ == "__main__":
    main()
