"""Preston-law polish dose from all polishing logs -> outputs/dose_*

Preston's law: removal depth h = Kp * p * v * t
  p  contact pressure [Pa], v sliding speed [m/s], t time [s], Kp Preston coefficient [1/Pa]
Kp is unknown (felt, compound, alloy), so we accumulate the DOSE  D = sum(p * v * dt)
per band triangle and report it in MPa*m (relative units). h = Kp * D once Kp is calibrated.

  python dose.py
"""
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from matplotlib.colors import Normalize
import mujoco
import numpy as np
import trimesh
from PIL import Image

from analyze import (LOGS, FACE_OF_PASS, GROUP, PASS_LABEL, load_log, band_regions,
                     R_IN, R_OUT, HALF_W, SHOULDER, OUT)

DT_ROW = 10 * 1e-4         # contacts are logged every 10 physics steps = 1 ms
WHEEL_R = 0.05             # m
NBIN = 7200                # 0.05 deg angular bins per face
MERGE_DEG = 1.0            # contacts closer than this (same line across the face) are merged
HOT = (1.5, 2.0)           # "hot spot" thresholds, x mean exterior dose
# Ring surface velocity at the contact, along the rim's motion, = SIGN * roll_rate * r
# (derived from the joint axes: outer & -Z side roll against the rim, +Z side with it).
RING_SIGN = {"outer": +1, "side_pos": -1, "side_neg": +1}
FACES = ("outer", "side+Z", "side-Z")


def strip_area_mm2(face, dphi_rad):
    if face == "outer":
        return R_OUT * dphi_rad * (2 * HALF_W)
    return 0.5 * dphi_rad * (R_OUT ** 2 - R_IN ** 2)


def accumulate(logs):
    """Return dose per angular bin for each face, total and split by phase group."""
    dose = {f: np.zeros(NBIN) for f in FACES}
    by_group = {}
    stats = {f: {"p": [], "w": [], "spans": []} for f in FACES}
    for name, log in logs.items():
        face = FACE_OF_PASS[name]
        has = np.where(log["band_contacts"] != "")[0]
        roll = np.unwrap(np.radians(log["roll_deg"]))
        roll_rate = np.gradient(roll, log["time_s"])
        v_rim = log["wheel_rpm"] * 2 * np.pi / 60 * WHEEL_R
        r_mid = R_OUT if face == "outer" else 0.5 * (R_IN + R_OUT)
        starts, ends, vals, groups = [], [], [], []
        for i in has:
            pts = [tuple(map(float, c.split(":"))) for c in log["band_contacts"][i].split(";")]
            a = np.array([np.degrees(np.arctan2(x, -y)) % 360 for x, y, z, f in pts])
            fz = np.array([p[3] for p in pts])
            # unwrap around the strongest contact so a patch over 0/360 stays contiguous
            ref = a[np.argmax(fz)]
            rel = (a - ref + 180) % 360 - 180
            o = np.argsort(rel)
            rel, fz = rel[o], fz[o]
            # merge contacts on (nearly) the same line across the face
            m_rel, m_f = [rel[0]], [fz[0]]
            for r_, f_ in zip(rel[1:], fz[1:]):
                if r_ - m_rel[-1] < MERGE_DEG:
                    m_rel[-1] = (m_rel[-1] * m_f[-1] + r_ * f_) / (m_f[-1] + f_)
                    m_f[-1] += f_
                else:
                    m_rel.append(r_)
                    m_f.append(f_)
            m_rel, m_f = np.array(m_rel), np.array(m_f)
            # each contact owns the strip halfway to its neighbours
            if len(m_rel) == 1:
                lo, hi = m_rel - 5.0, m_rel + 5.0           # lone contact: one 10-deg sector
            else:
                mid = 0.5 * (m_rel[1:] + m_rel[:-1])
                edge0 = m_rel[0] - (mid[0] - m_rel[0])
                edge1 = m_rel[-1] + (m_rel[-1] - mid[-1])
                lo = np.r_[edge0, mid]
                hi = np.r_[mid, edge1]
            dphi = np.radians(hi - lo)
            p = m_f / strip_area_mm2(face, dphi)            # N/mm^2 = MPa
            v = v_rim[i] - RING_SIGN[name] * roll_rate[i] * r_mid * 1e-3
            d = p * v * DT_ROW                              # MPa * m
            s = stats[face]
            s["p"].append(p)
            s["w"].append(m_f)
            s["spans"].append(hi[-1] - lo[0])
            g = GROUP.get(log["phase"][i], "retract / transit")
            for l_, h_, d_ in zip(lo + ref, hi + ref, d):
                starts.append(l_)
                ends.append(h_)
                vals.append(d_)
                groups.append(g)
        starts, ends, vals = np.array(starts), np.array(ends), np.array(vals)
        groups = np.array(groups)
        for g in [None] + sorted(set(groups)):
            sel = slice(None) if g is None else groups == g
            arr = bin_intervals(starts[sel], ends[sel], vals[sel])
            if g is None:
                dose[face] += arr
            else:
                by_group.setdefault(face, {}).setdefault(g, np.zeros(NBIN))
                by_group[face][g] += arr
    for f, s in stats.items():
        p, w = np.concatenate(s["p"]), np.concatenate(s["w"])
        o = np.argsort(p)
        cw = np.cumsum(w[o]) / w.sum()
        s["mean_pressure_MPa"] = float((p * w).sum() / w.sum())
        s["p99_pressure_MPa"] = float(p[o][np.searchsorted(cw, 0.99)])   # force-weighted
        s["median_patch_span_deg"] = float(np.median(s["spans"]))
        del s["spans"], s["p"], s["w"]
    return dose, by_group, stats


def bin_intervals(starts, ends, vals):
    """Add each value to every 0.05-deg bin in [start, end), wrapping around 360."""
    diff = np.zeros(NBIN + 1)
    b0 = np.floor(starts / 360 * NBIN).astype(int)
    b1 = np.ceil(ends / 360 * NBIN).astype(int)
    for s0, s1, v in ((b0, b1, vals),):
        # shift into [0, NBIN) and split intervals that wrap
        k = np.floor_divide(s0, NBIN)
        s0, s1 = s0 - k * NBIN, s1 - k * NBIN
        wrap = s1 > NBIN
        np.add.at(diff, s0, v)
        np.add.at(diff, np.minimum(s1, NBIN), -v)
        np.add.at(diff, np.zeros(wrap.sum(), int), v[wrap])
        np.add.at(diff, s1[wrap] - NBIN, -v[wrap])
    return np.cumsum(diff)[:NBIN]


def triangle_dose(face, ang, dose):
    d = np.zeros(len(face))
    idx = np.minimum((ang / 360 * NBIN).astype(int), NBIN - 1)
    for f in FACES:
        m = face == f
        d[m] = dose[f][idx[m]]
    return d


def wstats(d, w):
    mean = np.average(d, weights=w)
    std = np.sqrt(np.average((d - mean) ** 2, weights=w))
    return mean, std


def render(band_mesh, dose, mean, prefix, ref="mean exterior dose"):
    vis, face, ang, _ = band_regions(band_mesh, 0.3)
    d = triangle_dose(face, ang, dose) / mean
    cmap = plt.get_cmap("viridis")
    nb = 16
    cats = {}
    exterior = face != "inner"
    cats["inner"] = (face == "inner", (0.78, 0.82, 0.90, 1))
    cats["zero"] = (exterior & (d <= 0), (0.86, 0.18, 0.18, 1))
    cats["hot"] = (exterior & (d >= 2.0), (1.0, 0.1, 0.85, 1))
    for k in range(nb):
        lo, hi = 2.0 * k / nb, 2.0 * (k + 1) / nb
        m = exterior & (d > 0) & (d >= lo) & (d < hi) if k else exterior & (d > 0) & (d < hi)
        cats[f"b{k}"] = (m, cmap((k + 0.5) / nb))
    assets, geoms = [], []
    for name, (m, rgba) in cats.items():
        if not m.any():
            continue
        fn = os.path.abspath(os.path.join(OUT, f"_dose_{name}.stl"))
        vis.submesh([np.where(m)[0]], append=True).export(fn)
        assets.append(f'<mesh name="{name}" file="{fn}" scale=".001 .001 .001" inertia="shell"/>')
        geoms.append(f'<geom type="mesh" mesh="{name}" rgba="{rgba[0]:.3f} {rgba[1]:.3f} '
                     f'{rgba[2]:.3f} 1" contype="0" conaffinity="0"/>')
    xml = f"""
<mujoco>
  <compiler inertiafromgeom="false"/>
  <visual><global offwidth="1600" offheight="1200"/>
          <headlight ambient="0.4 0.4 0.4" diffuse="0.5 0.5 0.5"/></visual>
  <asset>
    <texture type="skybox" builtin="flat" rgb1="1 1 1" rgb2="1 1 1" width="16" height="16"/>
    {''.join(assets)}
    <mesh name="head" file="{os.path.abspath('head.stl')}" scale=".001 .001 .001"/>
  </asset>
  <worldbody>
    <light pos="0.05 -0.08 0.1" dir="-0.4 0.6 -1"/>
    <light pos="-0.06 0.06 -0.05" dir="0.5 -0.5 0.5" diffuse="0.3 0.3 0.3"/>
    <body quat="0.7071068 0.7071068 0 0">
      <inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
      {''.join(geoms)}
      <geom type="mesh" mesh="head" rgba="0.62 0.62 0.64 1" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    dd = mujoco.MjData(m)
    mujoco.mj_forward(m, dd)
    for name in cats:
        fn = os.path.join(OUT, f"_dose_{name}.stl")
        if os.path.exists(fn):
            os.remove(fn)
    views = {
        "front": ("Front: +Z side face", 90, 0),
        "back": ("Back: -Z side face", -90, 0),
        "three_quarter": ("3/4 from above (stone side)", 130, -28),
        "three_quarter_below": ("3/4 from below (outer face)", 50, 30),
    }
    imgs = {}
    with mujoco.Renderer(m, 900, 1200) as r:
        for name, (_, az, el) in views.items():
            cam = mujoco.MjvCamera()
            cam.lookat[:] = [0, 0, 0.0025]
            cam.distance, cam.azimuth, cam.elevation = 0.036, az, el
            r.update_scene(dd, camera=cam)
            imgs[name] = r.render()
            Image.fromarray(imgs[name]).save(f"{prefix}_{name}.png")
    fig, axes = plt.subplots(2, 2, figsize=(12, 10.2))
    for ax, (name, img) in zip(axes.ravel(), imgs.items()):
        ax.imshow(img)
        ax.set_title(views[name][0])
        ax.axis("off")
    fig.subplots_adjust(left=0.01, right=0.86, top=0.96, bottom=0.1, wspace=0.02, hspace=0.08)
    cax = fig.add_axes([0.88, 0.25, 0.022, 0.6])
    cb = fig.colorbar(plt.cm.ScalarMappable(Normalize(0, 2), cmap), cax=cax)
    cb.set_label(f"polish dose / {ref}")
    cb.set_ticks([0, 0.5, 0.8, 1.0, 1.2, 1.5, 2.0])
    fig.legend(handles=[Patch(color=cats["zero"][1], label="not reached (dose 0)"),
                        Patch(color=cats["hot"][1], label=">= 2x reference (hot spot)"),
                        Patch(color=cats["inner"][1], label="inner face: not a target"),
                        Patch(color=(0.62, 0.62, 0.64), label="head / prongs")],
               loc="lower center", ncol=4)
    fig.suptitle("Preston polish dose (pressure x sliding speed x time), all three passes")
    fig.savefig(f"{prefix}_views.png", dpi=110)
    plt.close(fig)


def profile_plot(dose, by_group, mean, path, ref="mean over all exterior band area"):
    x = (np.arange(NBIN) + 0.5) * 360 / NBIN
    colors = {"polishing": "#2e7d32", "probe": "#ef6c00", "engage": "#1565c0",
              "retract / transit": "#757575"}
    fig, axes = plt.subplots(3, 1, figsize=(13, 8.5), sharex=True)
    for ax, f in zip(axes, FACES):
        bottom = np.zeros(NBIN)
        for g in ("polishing", "probe", "engage", "retract / transit"):
            arr = by_group.get(f, {}).get(g)
            if arr is None or not arr.any():
                continue
            ax.fill_between(x, bottom / mean, (bottom + arr) / mean, color=colors[g],
                            alpha=0.75, lw=0, label=g)
            bottom = bottom + arr
        ax.axhspan(0.8, 1.2, color="k", alpha=0.06, label="+-20% of mean")
        ax.axhline(1.0, color="k", lw=0.8, ls="--")
        ax.axhline(0.5, color="k", lw=0.8, ls=":")
        ax.axhline(HOT[1], color="#c2185b", lw=0.8, ls=":")
        ax.axvspan(166, 194, color="0.6", alpha=0.3, label="stone (head) position")
        ax.set_ylabel(f"{f}\ndose / mean")
        ax.set_ylim(0, max(3.0, (dose[f] / mean).max() * 1.05))
    axes[0].legend(ncol=6, fontsize=8, loc="upper center", bbox_to_anchor=(0.5, 1.3), frameon=False)
    axes[-1].set_xlabel("angle around the band [deg]  (0 = opposite the stone, 180 = under it)")
    axes[-1].set_xticks(range(0, 361, 30))
    fig.suptitle(f"Polish dose around the band, stacked by phase (mean = {ref})",
                 y=0.995)
    fig.tight_layout()
    fig.savefig(path, dpi=140)
    plt.close(fig)


def hot_spots(face, ang, area, d, mean, by_group, thr):
    """Contiguous angular runs above thr*mean, per face, with the dominant phase."""
    out = []
    for f in FACES:
        prof = None
        m = face == f
        if not m.any():
            continue
        # face profile from the per-bin dose
        x = (np.arange(NBIN) + 0.5) * 360 / NBIN
        tot = sum(by_group[f].values())
        above = tot / mean >= thr
        if not above.any():
            continue
        edges = np.flatnonzero(np.diff(np.r_[0, above.astype(int), 0]))
        runs = []
        for s, e in zip(edges[::2], edges[1::2]):     # merge runs separated by < 5 deg
            if runs and s - runs[-1][1] < 5 / 360 * NBIN:
                runs[-1][1] = e
            else:
                runs.append([s, e])
        for s, e in runs:
            seg = slice(s, e)
            peak = (tot[seg] / mean).max()
            dom = max(by_group[f], key=lambda g: by_group[f][g][seg].sum())
            share = by_group[f][dom][seg].sum() / tot[seg].sum()
            sel = m & (ang >= x[s] - 0.03) & (ang <= x[e - 1] + 0.03)
            if area[sel].sum() < 0.5:
                continue
            out.append(dict(face=f, from_deg=round(float(x[s]), 1), to_deg=round(float(x[e - 1]), 1),
                            peak_x_mean=round(float(peak), 2), area_mm2=round(float(area[sel].sum()), 2),
                            dominant_phase=dom, dominant_share=round(float(share), 2)))
    return out


def evenness(dose, by_group, band=None):
    """Area-weighted dose statistics over the exterior band (inner face excluded)."""
    band = band if band is not None else trimesh.load("band.stl")
    fine, face, ang, area = band_regions(band, 0.1)
    d = triangle_dose(face, ang, dose)
    ext = face != "inner"
    mean, std = wstats(d[ext], area[ext])
    A = area[ext].sum()

    def pct(mask):
        return 100 * area[mask].sum() / A

    within = ext & (np.abs(d - mean) <= 0.2 * mean)
    half = ext & (d >= 0.5 * mean)
    reached = ext & (d > 0)
    mean_r, std_r = wstats(d[reached], area[reached])
    per_face = {}
    for name, m in (("outer face", face == "outer"), ("+Z side face", face == "side+Z"),
                    ("-Z side face", face == "side-Z"),
                    ("shoulders (+-45 deg of stone, incl. bridge)",
                     ext & (ang >= SHOULDER[0]) & (ang <= SHOULDER[1]))):
        fm, fs = wstats(d[m], area[m])
        per_face[name] = dict(mean_x=fm / mean, cv=fs / fm if fm else float("nan"),
                              pct_ge_half=100 * area[m & (d >= 0.5 * mean)].sum() / area[m].sum(),
                              pct_within20=100 * area[m & (np.abs(d - mean) <= 0.2 * mean)].sum()
                              / area[m].sum())
    hots = {thr: hot_spots(face, ang, area, d, mean, by_group, thr) for thr in HOT}
    hot_area = {thr: pct(ext & (d >= thr * mean)) for thr in HOT}
    return dict(mean=mean, std=std, cv=std / mean, pct_within20=pct(within),
                pct_ge_half=pct(half), pct_reached=pct(reached), mean_reached=mean_r,
                cv_reached=std_r / mean_r, per_face=per_face, hots=hots, hot_area=hot_area)


def main():
    logs = {p: load_log(f) for p, f in LOGS.items()}
    dose, by_group, pstats = accumulate(logs)
    band = trimesh.load("band.stl")
    ev = evenness(dose, by_group, band)
    mean, std, per_face, hots, hot_area = ev["mean"], ev["std"], ev["per_face"], ev["hots"], ev["hot_area"]
    mean_r, std_r = ev["mean_reached"], ev["cv_reached"] * ev["mean_reached"]

    render(band, dose, mean, os.path.join(OUT, "dose_map"))
    profile_plot(dose, by_group, mean, os.path.join(OUT, "dose_profile.png"))

    L = ["| Metric | Value |", "|---|---|",
         f"| Mean dose, exterior band (incl. unreached) | {mean:.3f} MPa*m (relative units) |",
         f"| Coefficient of variation (exterior) | **{std/mean:.2f}** |",
         f"| Exterior area within +-20% of mean dose | **{ev['pct_within20']:.1f}%** |",
         f"| Exterior area with >= 50% of mean dose (stricter 'polished') | **{ev['pct_ge_half']:.1f}%** "
         f"(vs {ev['pct_reached']:.1f}% touched at all) |",
         f"| Reached area only: mean / CV | {mean_r/mean:.2f}x exterior mean / {std_r/mean_r:.2f} |",
         f"| Hot spots >= 1.5x mean | {hot_area[1.5]:.1f}% of exterior area |",
         f"| Hot spots >= 2x mean | {hot_area[2.0]:.1f}% of exterior area |"]
    for name, s in per_face.items():
        L.append(f"| {name} | mean {s['mean_x']:.2f}x, CV {s['cv']:.2f}, "
                 f">=50% of mean: {s['pct_ge_half']:.1f}%, within +-20%: {s['pct_within20']:.1f}% |")
    for f, s in pstats.items():
        L.append(f"| Contact pressure, {f} | force-weighted mean {s['mean_pressure_MPa']:.2f} MPa, "
                 f"99th pct {s['p99_pressure_MPa']:.2f} MPa; median patch span {s['median_patch_span_deg']:.0f} deg |")
    tot_all = sum(arr.sum() for fg in by_group.values() for arr in fg.values())
    for g in ("polishing", "probe", "engage"):
        share = sum(by_group[f].get(g, np.zeros(1)).sum() for f in by_group) / tot_all
        L.append(f"| Share of total dose from '{g}' phases | {100*share:.0f}% |")
    table = "\n".join(L)
    hl = []
    for h in hots[2.0]:
        hl.append(f"  - {h['face']} {h['from_deg']}-{h['to_deg']} deg: peak {h['peak_x_mean']}x mean, "
                  f"{h['area_mm2']} mm2; {int(h['dominant_share']*100)}% of it from '{h['dominant_phase']}'")
    hot_text = "\n".join(hl) if hl else "  (none)"

    notes = f"""
Hot spots (>= 2x mean exterior dose):
{hot_text}

How the dose is computed
- Preston: removal h = Kp * p * v * t. Dose D = sum over time of p * v * dt per band triangle,
  in MPa*m. Without Kp this is RELATIVE: compare areas with each other, not with microns.
- Pressure: each logged contact (every 1 ms) owns the strip of its face from halfway to its
  left neighbour to halfway to its right neighbour (contacts on the same line across the face
  are merged first). Strip area = arc x 1.8 mm on the outer face, annular sector
  (r 8.25-9.75 mm) on a side face. p = contact force / strip area, so the strips tile the felt
  patch and sum back to the measured force. This assumes uniform pressure across the face
  width (line contact, as in the coverage rule) and a patch that ends half a contact spacing
  beyond its last contact. Patch spans come out at the median values above, consistent with a
  soft buff pressed ~1-2 mm into a 9.75 mm-radius band.
- Sliding speed: rim speed from the logged wheel rpm (~15.7 m/s) minus the ring's own surface
  speed at the contact (roll rate x radius, signed per pass). The ring term is <= ~5 mm/s,
  i.e. < 0.05% of the total.
- Every contact counts (no force threshold) because Preston already weights light contacts
  by their low pressure.
- Limits: MuJoCo's soft felt gives a pressure distribution, not a measured one; real felt
  wraps edges, loads/glazes, and compound is not modelled. Hot spots at stationary moments
  are real in kind (dwell = removal) but their size depends on how long the sim dwelt.

Converting dose to microns: one calibration test
- Polish a flat coupon of the same alloy on the same wheel, felt and compound at the same
  speed v, with a known normal force F for a known time t (e.g. 7.5 N, 60 s). Weigh it before
  and after (0.01 mg balance) -> mass loss dm. With alloy density rho:
      removed depth h = dm / (rho * A),  pressure p = F / A
      Kp = h / (p * v * t) = dm / (rho * F * v * t)      (the contact area A cancels out)
  Then the depth on the ring is  h [um] = Kp [1/Pa] * D [MPa*m] * 1e6 [Pa/MPa] * 1e6 [um/m].
- Illustrative arithmetic only (NOT a measured value): if 60 s at 7.5 N and 15.7 m/s removed
  1.0 mg of an alloy with rho = 15,500 kg/m3, then Kp = 1e-6 / (15500 * 7.5 * 15.7 * 60)
  = 9.1e-15 1/Pa, and a dose of 1 MPa*m would mean 9.1e-15 * 1e6 * 1e6 = 0.0091 um.
- Repeat at 2-3 durations and forces to check removal really is linear in p and t
  (Preston), and use the alloy's datasheet density (karat and colour change it).
"""
    with open(os.path.join(OUT, "dose_summary.md"), "w") as f:
        f.write("# Preston polish dose (all passes)\n\n" + table + "\n" + notes)
    with open(os.path.join(OUT, "dose_metrics.json"), "w") as f:
        json.dump({"mean_MPa_m": mean, "cv": std / mean, "pct_within_20": ev["pct_within20"],
                   "pct_ge_half_mean": ev["pct_ge_half"], "pct_reached": ev["pct_reached"],
                   "hot_area_pct": hot_area, "per_face": per_face, "pressure": pstats,
                   "hot_spots": hots}, f, indent=2, default=float)
    print(table)
    print(notes)
    for fn in sorted(os.listdir(OUT)):
        if fn.startswith("dose"):
            print(f"  outputs/{fn:32s} {os.path.getsize(os.path.join(OUT, fn))/1024:7.0f} KB")


if __name__ == "__main__":
    main()
