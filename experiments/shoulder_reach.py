"""Separate experiment: how close to the head can a wheel polish? (geometry only, no contact)

Writes only outputs/shoulder_reach/. Same idea as head_limits.py: the ring is placed at its
polishing pose, the real head mesh is checked against the UNDEFORMED felt, and a pose is
safe if head clearance > MARGIN (0.5 mm).

Felt = a 20 mm wide cylinder (axis along world Y) whose top stays at the current height, so
the measured slide positions give the same band indentation for every diameter (1.64 mm
outer, 1.34 mm sides). Optional corner radius rf rounds the felt's edges (real felt wheels
are not sharp; the MuJoCo felt is). "Depth" = distance inside the felt (from its nearest
surface), so a point at a corner only counts as deep as it really is.

(1) Wheel size sweep: diameters 100/50/25/15 mm, current three passes (outer, +Z, -Z),
    sharp felt (as in the sim). Safe arc = roll angles reached from the stone-away angle
    without passing a pose with head clearance <= MARGIN.
(2) Corner pass, 100 mm wheel: search tilt (about X) and traverse (along the wheel axis) so
    the wheel's corner presses on the band near the head while the head hangs past the
    wheel's side. For every (tilt, traverse, roll) the ring comes down from above until some
    band point is DEPTH (1.64 mm) radially into the felt (it can't end up beside the rim). A roll is usable if the head
    clears by MARGIN at that pose. Repeated for felt corner radius 0, 1, 2 mm.

"Polished": a band triangle >= POLISH_DEPTH inside the felt at a usable pose (for the three
standard passes: only on the face that pass targets, as in analyze.py). POLISH_DEPTH is
calibrated so the 100 mm wheel reproduces the MuJoCo production run's shoulder coverage.

  python experiments/shoulder_reach.py            -> everything (~20 min)
  python experiments/shoulder_reach.py upright    -> only the upright corner pass table (~5 min)
"""
import os
import sys

# Lives in experiments/ but imports the main-folder modules (analyze, polish_run, ...) and uses
# paths relative to the repo root (scene_arm.xml, *.stl, outputs/...): put the repo root on
# sys.path and work from it, so `python experiments/<name>.py` works from any directory.
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
os.chdir(ROOT)

import json
from multiprocessing import Pool

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
import trimesh

import analyze
from head_limits import limits
from polish_run import PASSES

OUT = "outputs/shoulder_reach"
MARGIN = 0.5e-3                    # m, head clearance to the undeformed felt
STEP = 0.5                         # deg roll step, standard passes
WHEEL_TOP = 0.25                   # m, top of the felt (= current 100 mm wheel)
HALF_W = 0.01                      # m, half wheel width (20 mm wheel)
DIAMETERS = [100, 50, 25, 15]      # mm
CORNER_RF = [0.0, 1.0, 2.0]        # mm, felt corner radius for the corner pass
SLIDE = {"outer": 3.64e-3, "side_pos": 12.19e-3, "side_neg": 12.20e-3}   # measured at 7.5 N
FACE_OF_PASS = {"outer": "outer", "side_pos": "side+Z", "side_neg": "side-Z"}
R_OUT_MM = 9.75
SIM_SHOULDER_PROD = 68.7           # % shoulders_60 in the MuJoCo production run
DEPTH = 1.64e-3                    # m, corner-pass indentation (same as the outer pass)
FACES = ("outer", "side+Z", "side-Z")


# ---------------------------------------------------------------- geometry
class Geo:
    def __init__(self):
        self.m = mujoco.MjModel.from_xml_path("scene_arm.xml")
        self.d = mujoco.MjData(self.m)
        self.q = {n: self.m.joint(n).qposadr[0] for n in ("approach", "traverse", "tilt", "roll")}
        self.ring = self.m.body("ring").id
        hm = trimesh.load("head.stl")
        a = np.degrees(np.arctan2(hm.vertices[:, 0], -hm.vertices[:, 1])) % 360
        self.head_lo, self.head_hi = float(a.min()), float(a.max())     # 164.9 / 195.1
        v, _ = trimesh.remesh.subdivide_to_size(hm.vertices, hm.faces, max_edge=0.15)
        self.head = np.unique(v, axis=0) * 1e-3
        v, _ = trimesh.remesh.subdivide_to_size(hm.vertices, hm.faces, max_edge=0.3)
        self.head_coarse = np.unique(v, axis=0) * 1e-3
        b = trimesh.load("band.stl")
        v, _ = trimesh.remesh.subdivide_to_size(b.vertices, b.faces, max_edge=0.5)
        self.band_coarse = np.unique(v, axis=0) * 1e-3          # whole band, to set the slide
        fine, face, ang, area = analyze.band_regions(b, 0.1)
        gap = np.maximum(self.head_lo - ang, ang - self.head_hi)  # deg from the head edge
        keep = (gap > 0) & (gap <= 60) & np.isin(face, FACES)     # shoulders_60
        self.tri = fine.triangles_center[keep] * 1e-3
        self.face, self.area, self.gap = face[keep], area[keep], gap[keep]
        self.side = np.where(ang[keep] < 180, "low", "high")

    def pose(self, tilt_deg, trav, roll_deg, slide=0.0):
        d = self.d
        d.qpos[:] = 0
        d.qpos[self.q["approach"]] = slide
        d.qpos[self.q["traverse"]] = trav
        d.qpos[self.q["tilt"]] = np.radians(tilt_deg)
        d.qpos[self.q["roll"]] = np.radians(roll_deg)
        mujoco.mj_kinematics(self.m, d)
        return d.xpos[self.ring].copy(), d.xmat[self.ring].reshape(3, 3).copy()

    @staticmethod
    def world(pts, pos, R):
        return pos + pts @ R.T


def wheel_sd(p, R, zc, rf=0.0):
    """Signed distance to the felt: cylinder (axis world Y, centre (0, *, zc), radius R,
    half width HALF_W) with its two rim edges rounded by radius rf. Negative inside."""
    dr = np.hypot(p[:, 0], p[:, 2] - zc) - (R - rf)
    dz = np.abs(p[:, 1]) - (HALF_W - rf)
    return np.hypot(np.maximum(dr, 0), np.maximum(dz, 0)) + np.minimum(np.maximum(dr, dz), 0) - rf


def summarize(g, covered):
    """Shoulders_60 coverage and the closest covered point to the head, per face and side."""
    res = {"shoulder_pct": float(100 * g.area[covered].sum() / g.area.sum())}
    st = g.gap <= 10
    res["strip10_pct"] = float(100 * g.area[st & covered].sum() / g.area[st].sum())
    for f in FACES:
        m = g.face == f
        res[f"{f}_pct"] = float(100 * g.area[m & covered].sum() / g.area[m].sum())
        res[f"{f}_strip10_pct"] = float(100 * g.area[m & st & covered].sum() / g.area[m & st].sum())
        for s in ("low", "high"):
            c = m & covered & (g.side == s)
            res[f"{f}_{s}_gap_deg"] = float(g.gap[c].min()) if c.any() else None
    return res


def face_gap(r, faces):
    v = [r[f"{f}_{s}_gap_deg"] for f in faces for s in ("low", "high")]
    v = [x for x in v if x is not None]
    return min(v) if v else np.inf


def mm_along(deg):
    return None if deg is None else deg * np.pi / 180 * R_OUT_MM


# ---------------------------------------------------------------- (1) standard passes
_G = None


def _geo():
    global _G
    if _G is None:
        _G = Geo()
    return _G


def wheel_pass(D_mm, name, rf=0.0):
    """Safe arc of one standard pass; per-triangle max depth over that arc (own face only)."""
    g = _geo()
    cfg = PASSES[name]
    R = D_mm / 2000
    zc = WHEEL_TOP - R
    angles = np.arange(0, 360, STEP)
    clear = np.zeros(len(angles))
    depth = np.full((len(angles), len(g.tri)), -1.0)
    fm = g.face == FACE_OF_PASS[name]
    for k, a in enumerate(angles):
        pos, Rm = g.pose(cfg.tilt_deg, cfg.traverse_mm / 1000, a, SLIDE[name])
        clear[k] = wheel_sd(g.world(g.head, pos, Rm), R, zc, rf).min()
        depth[k, fm] = -wheel_sd(g.world(g.tri[fm], pos, Rm), R, zc, rf)
    up, dn = limits(angles, clear, cfg.away_roll_deg, MARGIN)
    n = len(angles)
    i_up, i_dn = int(round(up / STEP)) % n, int(round(dn / STEP)) % n
    safe = np.zeros(n, bool)
    k = i_dn
    while True:
        safe[k % n] = True
        if k % n == i_up:
            break
        k += 1
    return dict(limits=(float(up), float(dn)), maxdepth=depth[safe].max(axis=0))


def standard_passes(args):
    D, rf = args
    with np.errstate(all="ignore"):
        return {p: wheel_pass(D, p, rf) for p in PASSES}


def covered_standard(raw, thr):
    return np.max([raw[p]["maxdepth"] for p in PASSES], axis=0) >= thr


def calibrate(g, raw100):
    thrs = np.arange(0, 1.01e-3, 0.05e-3)
    covs = [summarize(g, covered_standard(raw100, t))["shoulder_pct"] for t in thrs]
    i = int(np.argmin(np.abs(np.array(covs) - SIM_SHOULDER_PROD)))
    return float(thrs[i]), list(zip((thrs * 1e3).round(2).tolist(), np.round(covs, 1).tolist()))


# ---------------------------------------------------------------- (2) corner pass
def rim_radius(y, R, rf):
    """Felt surface radius at axial position y (rounded corner of radius rf); nan off the wheel."""
    ay = np.abs(y)
    flat = HALF_W - rf
    out = np.full(len(y), R)
    c = ay > flat
    out[c] = R - rf + np.sqrt(np.clip(rf ** 2 - (ay[c] - flat) ** 2, 0, None))
    out[ay > HALF_W] = np.nan
    return out


def slide_for_depth(pb, R, zc, rf):
    """Downward slide s at which the band FIRST reaches DEPTH of radial indentation, i.e. the
    ring comes down from above and stops there (it can never end up beside/below the rim).
    For each band point over the wheel: sqrt(x^2 + (z - s - zc)^2) = rim_radius(y) - DEPTH."""
    rs = rim_radius(pb[:, 1], R, rf) - DEPTH
    ok = np.isfinite(rs) & (np.abs(pb[:, 0]) < rs) & (pb[:, 2] > zc)
    if not ok.any():
        return None
    return float((pb[ok, 2] - zc - np.sqrt(rs[ok] ** 2 - pb[ok, 0] ** 2)).min())


def corner_eval(tilt, trav, rf_mm, thr, roll_step):
    """Union of polished shoulder triangles over all usable rolls of one (tilt, traverse)."""
    g = _geo()
    R, rf = 0.05, rf_mm * 1e-3
    zc = WHEEL_TOP - R
    cov = np.zeros(len(g.tri), bool)
    shift = np.array([0.0, 0.0, 1.0])
    for a in np.arange(0, 360, roll_step):
        pos, Rm = g.pose(tilt, trav, a)
        s = slide_for_depth(g.world(g.band_coarse, pos, Rm), R, zc, rf)
        if s is None:
            continue
        if wheel_sd(g.world(g.head_coarse, pos, Rm) - s * shift, R, zc, rf).min() <= MARGIN:
            continue
        cov |= -wheel_sd(g.world(g.tri, pos, Rm) - s * shift, R, zc, rf) >= thr
    return cov


def corner_search(args):
    rf_mm, thr = args
    g = _geo()
    with np.errstate(all="ignore"):
        rows = []
        for tilt in np.arange(-90, 91, 15):
            for trav in np.arange(-18, 18.01, 1.5):
                cov = corner_eval(tilt, trav * 1e-3, rf_mm, thr, 2.0)
                if cov.any():
                    r = summarize(g, cov)
                    r.update(tilt=float(tilt), traverse_mm=float(trav))
                    rows.append(r)
        best = {}
        for key, faces in (("outer", ["outer"]), ("side+Z", ["side+Z"]), ("side-Z", ["side-Z"])):
            cand = sorted(rows, key=lambda r: (face_gap(r, faces), -r["shoulder_pct"]))
            if not cand or not np.isfinite(face_gap(cand[0], faces)):
                best[key] = None
                continue
            b = cand[0]
            fine = []
            for tilt in np.arange(b["tilt"] - 6, b["tilt"] + 6.01, 3):
                if abs(tilt) > 95:
                    continue
                for trav in np.arange(b["traverse_mm"] - 1.0, b["traverse_mm"] + 1.01, 0.5):
                    cov = corner_eval(tilt, trav * 1e-3, rf_mm, thr, 1.0)
                    if cov.any():
                        r = summarize(g, cov)
                        r.update(tilt=float(tilt), traverse_mm=float(trav))
                        fine.append((face_gap(r, faces), -r["shoulder_pct"], r, cov))
            fine.sort(key=lambda x: (x[0], x[1]))
            best[key] = dict(result=fine[0][2], cov=fine[0][3])
        # reference: the current three passes with the same felt corner radius
        base_raw = {p: wheel_pass(100, p, rf_mm * 1e-3) for p in PASSES}
        base_cov = covered_standard(base_raw, thr)
        out = dict(rf_mm=rf_mm, base=summarize(g, base_cov),
                   base_limits={p: base_raw[p]["limits"] for p in PASSES})
        allcov = base_cov.copy()
        for k in best:
            if best[k] is not None:
                out[f"best_{k}"] = best[k]["result"]
                out[f"with_{k}"] = summarize(g, base_cov | best[k]["cov"])
                allcov |= best[k]["cov"]
            else:
                out[f"best_{k}"] = None
        out["with_all"] = summarize(g, allcov)
        out["coarse_top"] = sorted(rows, key=lambda r: face_gap(r, FACES))[:8]
        return out


# ---------------------------------------------------------------- report
def gap_cell(r, f):
    fmt = lambda v: "none" if v is None else f"{v:.1f} deg ({mm_along(v):.1f} mm)"
    return f"{fmt(r[f'{f}_low_gap_deg'])} / {fmt(r[f'{f}_high_gap_deg'])}"


def best_gap(r, f):
    v = [x for x in (r[f"{f}_low_gap_deg"], r[f"{f}_high_gap_deg"]) if x is not None]
    return min(v) if v else None


def report(g, sweep, corner, thr, table):
    L = ["# Shoulder reach: wheel size and corner pass (geometry only)", "",
         f"Head edges at band angle {g.head_lo:.1f} / {g.head_hi:.1f} deg (stone at 180). "
         "Gap = closest polished band point to the head edge, in deg of band angle and mm along "
         f"the band's outer edge (r = {R_OUT_MM} mm). Head clearance margin {MARGIN * 1e3:.1f} mm "
         "to the undeformed felt. Shoulders_60 = exterior band within 60 deg of the head edge.",
         f"Polished = >= {thr * 1e3:.2f} mm inside the felt at a usable pose. Threshold calibrated "
         f"so the 100 mm wheel gives the sim's {SIM_SHOULDER_PROD}% (threshold mm -> %: " +
         ", ".join(f"{a}->{b}" for a, b in table) + "); the result is not sensitive to it.", "",
         "## (1) Wheel diameter sweep (current three passes, sharp felt, width 20 mm)", "",
         "| Wheel | Gap outer face (low / high side) | Gap +Z side | Gap -Z side | Shoulders_60 "
         "covered | outer / +Z / -Z | 10 deg strip covered | Safe roll limits outer; +Z; -Z (deg) |",
         "|---|---|---|---|---|---|---|---|"]
    for D, r in sweep.items():
        lim = "; ".join(f"{u:.1f}/{d:.1f}" for u, d in r["limits"].values())
        L.append(f"| {D} mm | {gap_cell(r, 'outer')} | {gap_cell(r, 'side+Z')} | "
                 f"{gap_cell(r, 'side-Z')} | **{r['shoulder_pct']:.1f}%** | "
                 f"{r['outer_pct']:.1f} / {r['side+Z_pct']:.1f} / {r['side-Z_pct']:.1f}% | "
                 f"{r['strip10_pct']:.1f}% | {lim} |")
    L += ["", "## (2) Corner pass, 100 mm wheel", "",
          "Search: tilt -90..90 deg (15 deg steps, then 3 deg), traverse -18..18 mm (1.5 mm, then "
          "0.5 mm), roll 2 deg (then 1 deg). The ring comes down from above until the band is "
          f"{DEPTH * 1e3:.2f} mm radially into the felt. Best pose per face.", "",
          "| Felt corner radius | Face | Current passes: gap | Best corner pose (tilt, traverse) "
          "| Corner pass: gap | This face's 10 deg strip polished: current -> + corner "
          "| Shoulders_60: current -> + this corner pose |",
          "|---|---|---|---|---|---|---|"]
    for c in corner:
        for f in FACES:
            b = c[f"best_{f}"]
            cur = best_gap(c["base"], f)
            curs = "none" if cur is None else f"{cur:.1f} deg ({mm_along(cur):.1f} mm)"
            if b is None:
                L.append(f"| {c['rf_mm']:.0f} mm | {f} | {curs} | no usable pose | - | - | - |")
                continue
            bg = best_gap(b, f)
            L.append(f"| {c['rf_mm']:.0f} mm | {f} | {curs} | {b['tilt']:.0f} deg, "
                     f"{b['traverse_mm']:.1f} mm | **{bg:.1f} deg ({mm_along(bg):.1f} mm)** | "
                     f"{c['base'][f'{f}_strip10_pct']:.1f}% -> {c[f'with_{f}'][f'{f}_strip10_pct']:.1f}% | "
                     f"{c['base']['shoulder_pct']:.1f}% -> {c[f'with_{f}']['shoulder_pct']:.1f}% |")
        L.append(f"| {c['rf_mm']:.0f} mm | all three corner poses added | | | | "
                 f"all faces {c['base']['strip10_pct']:.1f}% -> {c['with_all']['strip10_pct']:.1f}% | "
                 f"{c['base']['shoulder_pct']:.1f}% -> **{c['with_all']['shoulder_pct']:.1f}%** |")
    text = "\n".join(L) + "\n"
    open(os.path.join(OUT, "reach.md"), "w").write(text)
    print(text)


def plot(sweep, corner):
    D = np.array(DIAMETERS)
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(14, 5.5))
    for f, col, lab in (("outer", "C0", "outer face"), ("side+Z", "C1", "+Z side face"),
                        ("side-Z", "C2", "-Z side face")):
        gm = []
        for d in DIAMETERS:
            v = [sweep[d][f"{f}_{s}_gap_deg"] for s in ("low", "high")]
            gm.append(np.nan if None in v else max(v))
        a1.plot(D, gm, "o-", color=col, lw=2, label=f"{lab}, current pass (worse side)")
    mk = {0.0: "*", 1.0: "D", 2.0: "s"}
    for c in corner:
        for f, col in (("outer", "C0"), ("side+Z", "C1")):
            b = c[f"best_{f}"]
            if b is not None:
                a1.scatter([100], [best_gap(b, f)], marker=mk[c["rf_mm"]], s=90, color=col,
                           edgecolor="k", zorder=5,
                           label=f"corner pass, {f}, felt corner r={c['rf_mm']:.0f} mm")
    a1.set_xscale("log")
    a1.set_xticks(D, [str(d) for d in D])
    a1.set_xlim(130, 12)
    a1.set_xlabel("wheel diameter [mm]")
    a1.set_ylabel("closest polished point to the head edge [deg of band]")
    sec = a1.secondary_yaxis("right", functions=(lambda x: x * np.pi / 180 * R_OUT_MM,
                                                 lambda y: y / (np.pi / 180 * R_OUT_MM)))
    sec.set_ylabel("mm along the band (outer edge)")
    a1.set_ylim(-0.5, 20)
    a1.grid(alpha=0.3)
    a1.legend(fontsize=7, loc="upper right")
    a1.set_title("Reach toward the head (0.5 mm head margin)")
    a2.plot(D, [sweep[d]["shoulder_pct"] for d in DIAMETERS], "o-", color="k", lw=2,
            label="current three passes")
    for f, col in (("outer", "C0"), ("side+Z", "C1"), ("side-Z", "C2")):
        a2.plot(D, [sweep[d][f"{f}_pct"] for d in DIAMETERS], ".--", color=col, label=f"{f} part")
    for c in corner:
        a2.scatter([100], [c["with_all"]["shoulder_pct"]], marker=mk[c["rf_mm"]], s=90,
                   color="m", edgecolor="k", zorder=5,
                   label=f"100 mm + corner poses, felt corner r={c['rf_mm']:.0f} mm")
    a2.set_xscale("log")
    a2.set_xticks(D, [str(d) for d in D])
    a2.set_xlim(130, 12)
    a2.set_ylim(50, 100)
    a2.set_xlabel("wheel diameter [mm]")
    a2.set_ylabel("shoulders (60 deg either side of head) polished [%]")
    a2.grid(alpha=0.3)
    a2.legend(fontsize=7, loc="lower right")
    a2.set_title("Shoulder coverage vs wheel size")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "reach_vs_wheel.png"), dpi=130)


# ---------------------------------------------------------------- upright corner pass
def upright_search(args):
    """Literal corner pass: ring kept fairly upright (|tilt| <= 45 deg), outer face on the wheel
    corner. Tilt >= 0 only: a negative tilt with negative traverse is the mirror image."""
    rf_mm, thr = args
    g = _geo()
    rows = []
    with np.errstate(all="ignore"):
        for tilt in (0, 15, 30, 45):
            for trav in np.arange(-18, 18.01, 1.5):
                cov = corner_eval(tilt, trav * 1e-3, rf_mm, thr, 2.0)
                if cov.any():
                    r = summarize(g, cov)
                    r.update(tilt=float(tilt), traverse_mm=float(trav), rf_mm=rf_mm)
                    rows.append(r)
    rows.sort(key=lambda r: (face_gap(r, ["outer"]), -r["outer_strip10_pct"]))
    return rows


def upright_report(thr):
    with Pool(len(CORNER_RF)) as p:
        res = p.map(upright_search, [(rf, thr) for rf in CORNER_RF])
    L = ["# Upright corner pass (|tilt| <= 45 deg), 100 mm wheel", "",
         "Outer face on the wheel's corner, head past the wheel's side; tilt 0/15/30/45 deg, "
         "traverse -18..18 mm (1.5 mm), roll 2 deg, same 0.5 mm head margin and polish threshold. "
         "Best 3 poses per felt corner radius, ranked by the outer face's gap to the head.", "",
         "| Felt corner r | Tilt | Traverse | Outer gap (low / high side) | Outer 10 deg strip polished "
         "| Outer face shoulders polished (this pose alone) |", "|---|---|---|---|---|---|"]
    for rows in res:
        for r in rows[:3]:
            L.append(f"| {r['rf_mm']:.0f} mm | {r['tilt']:.0f} deg | {r['traverse_mm']:.1f} mm | "
                     f"{gap_cell(r, 'outer')} | {r['outer_strip10_pct']:.1f}% | {r['outer_pct']:.1f}% |")
    t0 = [r for r in res[0] if r["tilt"] == 0 and abs(r["traverse_mm"]) < 1e-9]
    if t0:
        L += ["", f"Reference, tilt 0 / traverse 0 (= current outer pass, usable rolls only): outer gap "
                  f"{gap_cell(t0[0], 'outer')}."]
    text = "\n".join(L) + "\n"
    open(os.path.join(OUT, "upright_corner.md"), "w").write(text)
    json.dump(res, open(os.path.join(OUT, "upright_corner.json"), "w"), indent=1)
    print(text)


# ---------------------------------------------------------------- main
def main():
    os.makedirs(OUT, exist_ok=True)
    g = _geo()
    with Pool(len(DIAMETERS)) as p:
        raws = dict(zip(DIAMETERS, p.map(standard_passes, [(D, 0.0) for D in DIAMETERS])))
    thr, table = calibrate(g, raws[100])
    print("calibration:", table, "-> threshold", thr * 1e3, "mm", flush=True)
    sweep = {}
    for D in DIAMETERS:
        r = summarize(g, covered_standard(raws[D], thr))
        r["limits"] = {p: raws[D][p]["limits"] for p in PASSES}
        sweep[D] = r
    with Pool(len(CORNER_RF)) as p:
        corner = p.map(corner_search, [(rf, thr) for rf in CORNER_RF])
    json.dump(dict(threshold_mm=thr * 1e3, calibration=table,
                   sweep={str(k): v for k, v in sweep.items()}, corner=corner),
              open(os.path.join(OUT, "reach.json"), "w"), indent=1)
    report(g, sweep, corner, thr, table)
    plot(sweep, corner)


if __name__ == "__main__":
    import sys
    with np.errstate(all="ignore"):
        if "upright" in sys.argv:
            upright_report(json.load(open(os.path.join(OUT, "reach.json")))["threshold_mm"] * 1e-3)
        else:
            main()
            upright_report(json.load(open(os.path.join(OUT, "reach.json")))["threshold_mm"] * 1e-3)
