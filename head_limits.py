"""Head limits from geometry (no probing, no contact).

For each pass and each roll angle (0.5 deg steps) the ring is placed at its polishing pose:
tilt / traverse from the pass config, approach slide = the slide position MEASURED while the
force controller held 7.5 N at that roll angle (median over the logs; the pass median where
the head zone left no measurement). Then the minimum distance between the head and the
wheel's undeformed felt cylinder is computed two ways:
  hull : mj_geomDistance(head_geom, wheel_geom) -- the head's CONVEX HULL, i.e. exactly what
         the simulator collides (the probed limits came from this)
  mesh : the real head mesh (subdivided to 0.1 mm) vs the analytic cylinder -- what a real
         ring would see (the hull fills the gaps between the prongs, so hull <= mesh)
Negative distance = the head would be inside the undeformed felt.

  python head_limits.py      -> outputs/head_limits/{clearance.png, head_limits.md, .json}
"""
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
import trimesh

from polish_run import PASSES, TARGET

OUT = "outputs/head_limits"
STEP = 0.5
MARGINS = [0.0, 0.25, 0.5]                      # mm
PROBED = {"outer": (120.9, 238.9), "side_pos": (290.8, 69.2), "side_neg": (110.8, 248.5)}
LOGS = {"outer": ["polish_log.csv", "production_outer.csv"],
        "side_pos": ["polish_log_side_pos.csv", "production_side_pos.csv"],
        "side_neg": ["polish_log_side_neg.csv", "production_side_neg.csv"]}
LABEL = {"outer": "outer face (tilt 0)", "side_pos": "+Z side face (tilt +90)",
         "side_neg": "-Z side face (tilt -90)"}


def measured_slide(name, angles):
    """Slide [m] at 7.5 N vs roll, from the logs (0.5-deg bin medians), and stats."""
    cols = ["force_ctrl_on", "roll_deg", "slide_mm", "band_force_filt_N", "head_force_filt_N"]
    t = np.concatenate([np.genfromtxt(f, delimiter=",", names=True, usecols=cols)
                        for f in LOGS[name]])
    ok = ((t["force_ctrl_on"] == 1) & (t["band_force_filt_N"] >= 5)
          & (t["band_force_filt_N"] <= 10) & (t["head_force_filt_N"] == 0))
    t = t[ok]
    b = np.round(t["roll_deg"] / STEP).astype(int) % len(angles)
    slide = np.full(len(angles), np.nan)
    for k in np.unique(b):
        slide[k] = np.median(t["slide_mm"][b == k])
    fill = float(np.median(t["slide_mm"]))
    measured = ~np.isnan(slide)
    slide[~measured] = fill
    return slide / 1000, measured, dict(median_mm=fill,
                                        p5_mm=float(np.percentile(t["slide_mm"], 5)),
                                        p95_mm=float(np.percentile(t["slide_mm"], 95)))


def cyl_signed_distance(p, pos, R, radius, half):
    """Signed distance from points p (N,3, world) to a solid cylinder (axis = local z)."""
    q = (p - pos) @ R                     # world -> geom frame (R columns = geom axes)
    dr = np.hypot(q[:, 0], q[:, 1]) - radius
    dz = np.abs(q[:, 2]) - half
    out = np.hypot(np.maximum(dr, 0), np.maximum(dz, 0))
    return out + np.minimum(np.maximum(dr, dz), 0)


def limits(angles, clearance, away, margin):
    """Walk from the away (band-only) roll angle up and down until clearance <= margin.
    Returns (limit_up, limit_down) = last safe angle each way, same convention as PROBED."""
    n = len(angles)
    i0 = int(round(away / STEP)) % n
    safe = clearance > margin
    assert safe[i0]
    up = i0
    while safe[(up + 1) % n]:
        up += 1
    dn = i0
    while safe[(dn - 1) % n]:
        dn -= 1
    return angles[up % n], angles[dn % n]


def arc_len(up, down):
    return (up - down) % 360


def main():
    os.makedirs(OUT, exist_ok=True)
    m = mujoco.MjModel.from_xml_path("scene_arm.xml")
    d = mujoco.MjData(m)
    q = {n: m.joint(n).qposadr[0] for n in ("approach", "traverse", "tilt", "roll")}
    head, wheel, ring = m.geom("head_geom").id, m.geom("wheel_geom").id, m.body("ring").id
    bands = [i for i in range(m.ngeom) if m.geom(i).name.startswith("band_")
             and m.geom(i).name != "band_visual"]
    radius, half = m.geom_size[wheel][:2]
    hm = trimesh.load("head.stl")
    v, _ = trimesh.remesh.subdivide_to_size(hm.vertices, hm.faces, max_edge=0.1)
    head_pts = np.unique(v, axis=0) * 0.001       # ring-body frame, metres
    fromto = np.zeros(6)

    angles = np.arange(0, 360, STEP)
    res = {}
    for name, cfg in PASSES.items():
        slide, measured, sstat = measured_slide(name, angles)
        hull, mesh, depth = (np.zeros(len(angles)) for _ in range(3))
        for k, a in enumerate(angles):
            d.qpos[:] = 0
            d.qpos[q["approach"]] = slide[k]
            d.qpos[q["traverse"]] = cfg.traverse_mm / 1000
            d.qpos[q["tilt"]] = np.radians(cfg.tilt_deg)
            d.qpos[q["roll"]] = np.radians(a)
            mujoco.mj_kinematics(m, d)
            hull[k] = mujoco.mj_geomDistance(m, d, head, wheel, 0.05, fromto)
            p = d.xpos[ring] + head_pts @ d.xmat[ring].reshape(3, 3).T
            mesh[k] = cyl_signed_distance(p, d.geom_xpos[wheel],
                                          d.geom_xmat[wheel].reshape(3, 3), radius, half).min()
            if measured[k]:
                depth[k] = -min(mujoco.mj_geomDistance(m, d, g, wheel, 0.05, fromto) for g in bands)
        hull, mesh = hull * 1000, mesh * 1000
        lim = {kind: {str(mg): limits(angles, c, cfg.away_roll_deg, mg) for mg in MARGINS}
               for kind, c in (("hull", hull), ("mesh", mesh))}
        res[name] = dict(angles=angles, hull=hull, mesh=mesh, measured=measured,
                         slide=sstat, lim=lim,
                         depth_mm=float(np.median(depth[measured]) * 1000),
                         min_hull=float(hull.min()), min_mesh=float(mesh.min()))
        print(name, "band depth %.2f mm" % res[name]["depth_mm"], lim)

    # ---------- plot ----------
    fig, axs = plt.subplots(3, 1, figsize=(11, 11), sharex=True)
    for ax, (name, r) in zip(axs, res.items()):
        ax.plot(angles, r["hull"], color="C0", lw=1.6, label="head hull (what the sim collides)")
        ax.plot(angles, r["mesh"], color="C2", lw=1.2, ls="--", label="real head mesh")
        for mg, col in zip(MARGINS, ("k", "C1", "C3")):
            ax.axhline(mg, color=col, lw=0.8, ls=":", label=f"margin {mg} mm")
        for i, pl in enumerate(PROBED[name]):
            ax.axvline(pl, color="m", lw=1.2, alpha=0.8,
                       label="probed limit (sim contact)" if i == 0 else None)
        ax.fill_between(angles, -3, 8, where=~r["measured"], color="0.85", lw=0,
                        label="no 7.5 N slide measurement (pass median used)")
        ax.set_ylim(-3, 8)
        ax.set_ylabel("head-to-felt clearance [mm]")
        ax.set_title(f"{LABEL[name]}: band pressed {r['depth_mm']:.2f} mm into the felt")
        ax.grid(alpha=0.3)
    axs[0].legend(fontsize=8, ncol=2, loc="upper center")
    axs[-1].set_xlabel("roll angle [deg]")
    axs[-1].set_xticks(np.arange(0, 361, 30))
    fig.suptitle("Head clearance to the undeformed felt cylinder vs roll (polishing pose at 7.5 N)")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "clearance.png"), dpi=130)

    # ---------- table ----------
    L = ["# Head limits from geometry vs probing", "",
         "Limits = last safe roll angle each side of the head zone (up / down), as probed.",
         "Safe arc = degrees of roll available for polishing.", "",
         "| Pass | Source | Limit up | Limit down | Safe arc | vs probed (up / down / arc) |",
         "|---|---|---|---|---|---|"]
    for name, r in res.items():
        pu, pd_ = PROBED[name]
        pa = arc_len(pu, pd_)
        L.append(f"| {name} | probed (sim contact) | {pu:.1f} | {pd_:.1f} | {pa:.1f} | |")
        for kind in ("hull", "mesh"):
            for mg in MARGINS:
                u, dn = r["lim"][kind][str(mg)]
                a = arc_len(u, dn)
                du = (u - pu + 180) % 360 - 180
                dd = (dn - pd_ + 180) % 360 - 180
                L.append(f"| {name} | {kind}, margin {mg} mm | {u:.1f} | {dn:.1f} | {a:.1f} | "
                         f"{du:+.1f} / {dd:+.1f} / {a - pa:+.1f} |")
    L += ["", "Pose check: median band depth into the felt at the measured slide positions: " +
          ", ".join(f"{n} {r['depth_mm']:.2f} mm" for n, r in res.items()),
          "Measured slide at 7.5 N (median, 5-95%): " +
          ", ".join(f"{n} {r['slide']['median_mm']:.2f} ({r['slide']['p5_mm']:.2f}-"
                    f"{r['slide']['p95_mm']:.2f}) mm" for n, r in res.items())]
    open(os.path.join(OUT, "head_limits.md"), "w").write("\n".join(L) + "\n")
    json.dump({n: dict(lim=r["lim"], depth_mm=r["depth_mm"], slide=r["slide"])
               for n, r in res.items()}, open(os.path.join(OUT, "head_limits.json"), "w"), indent=1)
    print("\n".join(L))


if __name__ == "__main__":
    with np.errstate(all="ignore"):     # spurious Accelerate matmul warnings (results are finite)
        main()
