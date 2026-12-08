"""Before/after report: limit-finding runs vs the production run -> outputs/production/

  python production_report.py
"""
import json
import os

import numpy as np
import trimesh

import analyze
import dose
from production import MEASURED, N_SWEEPS, safe_arc, sweep_speed

PROD_LOGS = {"outer": "production_outer.csv", "side_pos": "production_side_pos.csv",
             "side_neg": "production_side_neg.csv"}
OUTP = os.path.join("outputs", "production")
os.makedirs(OUTP, exist_ok=True)
FACE_KEY = {"outer": "outer", "side_pos": "side+Z", "side_neg": "side-Z"}


def contact_time(log):
    on = (log["force_ctrl_on"] == 1) & (log["band_force_raw_N"] > 0)
    return on.sum() * analyze.DT


SMOOTH_DEG = 10.0   # one band sector: removes the one-contact-per-sector lumping artifact


def smooth(arr):
    """Circular moving average over SMOOTH_DEG of an angular dose profile."""
    n = int(round(SMOOTH_DEG / 360 * dose.NBIN))
    k = np.ones(n) / n
    ext = np.r_[arr[-n:], arr, arr[:n]]
    return np.convolve(ext, k, mode="same")[n:-n]


def plateau(d):
    """Median dose in the middle of every face's polished arc (band angle 300..60 deg)."""
    x = (np.arange(dose.NBIN) + 0.5) * 360 / dose.NBIN
    mid = (x >= 300) | (x <= 60)
    return {f: float(np.median(d[f][mid])) for f in d}


def target_mask(face, ang):
    """Per face: band angles inside that face's production safe arc (what we aim to polish)."""
    from polish_run import PASSES
    m = np.zeros(len(face), bool)
    for p, f in FACE_KEY.items():
        a0, a1 = safe_arc(p)
        off = PASSES[p].away_roll_deg                 # band angle = roll - stone-away roll
        rel = (ang - (a0 - off)) % 360
        m |= (face == f) & (rel <= (a1 - a0))
    return m


def target_stats(d, band):
    """Area-weighted evenness over the target region, relative to the region's own mean."""
    fine, face, ang, area = analyze.band_regions(band, 0.1)
    td = dose.triangle_dose(face, ang, d)
    m = target_mask(face, ang)
    x, w = td[m], area[m]
    mean, std = dose.wstats(x, w)
    pct = lambda sel: 100 * w[sel].sum() / w.sum()
    return dict(mean=mean, cv=std / mean, within20=pct(np.abs(x - mean) <= 0.2 * mean),
                ge_half=pct(x >= 0.5 * mean), hot15=pct(x >= 1.5 * mean), hot2=pct(x >= 2 * mean),
                area_mm2=float(w.sum()))


def evaluate(logs, band, scale=None):
    """All headline numbers for one set of logs. scale: optional per-pass dose multiplier."""
    d, by_group, pstats = dose.accumulate(logs)
    if scale:
        for p, k in scale.items():
            f = FACE_KEY[p]
            d[f] = d[f] * k
            by_group[f] = {g: a * k for g, a in by_group[f].items()}
    ev = dose.evenness(d, by_group, band)
    ds = {f: smooth(a) for f, a in d.items()}
    bgs = {f: {g: smooth(a) for g, a in fg.items()} for f, fg in by_group.items()}
    ev_s = dose.evenness(ds, bgs, band)
    pl = plateau(d)
    tg, tg_s = target_stats(d, band), target_stats(ds, band)
    _, _, _, cov = analyze.coverage(logs, band)
    fs = {p: analyze.force_stats(l) for p, l in logs.items()}
    allf = analyze.combine(list(fs.values()),
                           {"polishing_filtered_pct_outside": "polishing_steps",
                            "polishing_raw_pct_outside": "polishing_steps",
                            "incl_ramp_in_filtered_pct_outside": "incl_ramp_in_steps",
                            "incl_ramp_in_raw_pct_outside": "incl_ramp_in_steps"})
    ps = {p: analyze.prong_stats(l) for p, l in logs.items()}
    return dict(dose=d, by_group=by_group, ev=ev, ev_s=ev_s, plateau=pl, tg=tg, tg_s=tg_s, cov=cov, force=allf, force_pass=fs, prong=ps,
                pressure=pstats, time=sum(l["time_s"][-1] for l in logs.values()),
                contact_time={p: contact_time(l) for p, l in logs.items()})


def main():
    band = trimesh.load("band.stl")
    before_logs = {p: analyze.load_log(f) for p, f in analyze.LOGS.items()}
    prod_logs = {p: analyze.load_log(f) for p, f in PROD_LOGS.items()}
    B = evaluate(before_logs, band)
    P = evaluate(prod_logs, band)
    # What the literal "same pass time per face" plan would have given: under Preston the
    # dose scales linearly with time, so rescale each face to the average contact time.
    t = P["contact_time"]
    t_eq = np.mean(list(t.values()))
    E = evaluate(prod_logs, band, scale={p: t_eq / t[p] for p in t})

    # ---- visuals for the production run (point the shared renderers at outputs/production) ----
    analyze.OUT = dose.OUT = OUTP
    ref = "mean dose in the target region (safe arcs)"
    dose.render(band, P["dose"], P["tg"]["mean"], os.path.join(OUTP, "dose_map"), ref=ref)
    dose.profile_plot(P["dose"], P["by_group"], P["tg"]["mean"], os.path.join(OUTP, "dose_profile.png"),
                      ref=ref)
    analyze.render_coverage(band, prod_logs, os.path.join(OUTP, "coverage"))
    zones = {p: MEASURED[p] for p in PROD_LOGS}
    analyze.force_plot(prod_logs, zones, os.path.join(OUTP, "force_plot.png"))

    # ---- before / after table ----
    def row(label, fn, fmt="{:.1f}"):
        return f"| {label} | {fmt.format(fn(B))} | **{fmt.format(fn(P))}** | {fmt.format(fn(E))} |"

    def face_mean(r, f):
        return r["ev"]["per_face"][f]["mean_x"]

    def hot_list(r):
        return "; ".join(f"{h['face']} {h['from_deg']:.0f}-{h['to_deg']:.0f} deg ({h['peak_x_mean']}x)"
                         for h in r["ev"]["hots"][2.0]) or "none"

    def head(r):
        return sum(v["steps"] for v in r["prong"].values())

    L = ["| Metric | Limit-finding runs (Steps 3-5) | **Production run** | Production, if equal time per face |",
         "|---|---|---|---|",
         row("Simulated time [s]", lambda r: r["time"]),
         "| **Target region** = each face's safe arc (%.0f mm2; same region for all columns) | | | |"
         % P["tg"]["area_mm2"],
         row("Dose CV, target region (lower = more even)", lambda r: r["tg"]["cv"], "{:.2f}"),
         row("Dose CV, target region, sector-smoothed", lambda r: r["tg_s"]["cv"], "{:.2f}"),
         row("% target area within +-20% of its mean (raw / smoothed)",
             lambda r: "%.1f / %.1f" % (r["tg"]["within20"], r["tg_s"]["within20"]), "{}"),
         row("% target area with >= 50% of its mean (raw / smoothed)",
             lambda r: "%.1f / %.1f" % (r["tg"]["ge_half"], r["tg_s"]["ge_half"]), "{}"),
         row("Hot spots >= 1.5x target mean [% area] (raw / smoothed)",
             lambda r: "%.1f / %.1f" % (r["tg"]["hot15"], r["tg_s"]["hot15"]), "{}"),
         row("Hot spots >= 2x target mean [% area] (raw / smoothed)",
             lambda r: "%.1f / %.1f" % (r["tg"]["hot2"], r["tg_s"]["hot2"]), "{}"),
         row("Arc-middle plateau dose, +Z side / outer and -Z side / outer",
             lambda r: "%.2f / %.2f" % (r["plateau"]["side+Z"] / r["plateau"]["outer"],
                                        r["plateau"]["side-Z"] / r["plateau"]["outer"]), "{}"),
         "| **Whole exterior band** (incl. the unreachable head zone, ~1/3 of it at zero dose) | | | |",
         row("Dose CV, exterior", lambda r: r["ev"]["cv"], "{:.2f}"),
         row("% exterior within +-20% / >= 50% of exterior mean",
             lambda r: "%.1f / %.1f" % (r["ev"]["pct_within20"], r["ev"]["pct_ge_half"]), "{}"),
         row("Hot spots >= 2x exterior mean [% area] (raw / smoothed)",
             lambda r: "%.1f / %.1f" % (r["ev"]["hot_area"][2.0], r["ev_s"]["hot_area"][2.0]), "{}"),
         row("Mean dose outer / +Z / -Z face (x exterior mean)",
             lambda r: "%.2f / %.2f / %.2f" % (face_mean(r, "outer face"), face_mean(r, "+Z side face"),
                                               face_mean(r, "-Z side face")), "{}"),
         row("Shoulders mean dose (x exterior mean)",
             lambda r: face_mean(r, "shoulders (+-45 deg of stone, incl. bridge)"), "{:.2f}"),
         row("Coverage outer face [%] (touch rule, >= 0.1 N)", lambda r: r["cov"]["outer face"]["pct"]),
         row("Coverage +Z / -Z side face [%]",
             lambda r: "%.1f / %.1f" % (r["cov"]["+Z side face"]["pct"], r["cov"]["-Z side face"]["pct"]), "{}"),
         row("Coverage shoulders [%]",
             lambda r: r["cov"]["shoulders (+-45 deg of stone, incl. bridge)"]["pct"]),
         row("Coverage all exterior band [%]", lambda r: r["cov"]["all exterior band surface"]["pct"]),
         row("Filtered force outside 5-10 N, polishing only [%]",
             lambda r: r["force"]["polishing_filtered_pct_outside"], "{:.2f}"),
         row("Filtered force outside 5-10 N, incl. ramp-in [%]",
             lambda r: r["force"]["incl_ramp_in_filtered_pct_outside"], "{:.2f}"),
         row("Raw force outside 5-10 N, polishing / incl. ramp-in [%]",
             lambda r: "%.2f / %.2f" % (r["force"]["polishing_raw_pct_outside"],
                                        r["force"]["incl_ramp_in_raw_pct_outside"]), "{}"),
         row("Prong (head) contact [steps]", head, "{}"),
         ]
    table = "\n".join(L)
    plan = "\n".join(
        f"  - {p}: arc {safe_arc(p)[0] % 360:.1f} -> {safe_arc(p)[1] % 360:.1f} deg "
        f"({safe_arc(p)[1] - safe_arc(p)[0]:.1f} deg), {N_SWEEPS} sweeps at {sweep_speed(p):.1f} deg/s, "
        f"band contact time {t[p]:.1f} s"
        for p in PROD_LOGS)
    notes = f"""
Production plan (no probing; limits from the limit-finding runs minus 2 deg):
{plan}
- Same number of sweeps on every face; side faces are swept faster (x{sweep_speed('side_pos')/sweep_speed('outer'):.2f})
  because a side face has less area per degree of roll (13.5 vs 17.6 mm2/rad), so every spot
  gets the same Preston dose. The literal "same pass time per face" plan was NOT used: it
  would give the side faces ~{E['ev']['per_face']['+Z side face']['mean_x']/E['ev']['per_face']['outer face']['mean_x']:.2f}x the outer face's mean dose (last column,
  computed exactly by rescaling each face's dose to the average contact time).
- Flying engage/retract: force ramps in and out while the ring is rolling (no dwell stripe).

Hot spots >= 2x mean (raw dose):
  limit-finding: {hot_list(B)}
  production   : {hot_list(P)}
  The production "hot spots" are all narrow (~2 deg) spikes on a fixed 10-deg pitch: MuJoCo
  reports one contact point per 10-deg band sector, at fixed spots on each sector hull, so the
  pressure lumps there. Real felt pressure is smooth. The "sector-smoothed" rows average the
  dose over one sector (10 deg) to remove exactly this artifact (applied to both columns);
  they also blur the arc ends by ~5 deg.
After smoothing, hot spots >= 2x mean:
  limit-finding: {"; ".join(f"{h['face']} {h['from_deg']:.0f}-{h['to_deg']:.0f} deg ({h['peak_x_mean']}x)" for h in B['ev_s']['hots'][2.0]) or "none"}
  production   : {"; ".join(f"{h['face']} {h['from_deg']:.0f}-{h['to_deg']:.0f} deg ({h['peak_x_mean']}x)" for h in P['ev_s']['hots'][2.0]) or "none"}

Which evenness numbers to quote
- Use the TARGET-REGION rows: they measure how evenly the plan polishes what it is meant to
  polish (each face's safe arc). The whole-exterior rows are dominated by the head zone,
  which is ~1/3 of the exterior at zero dose in every plan; it drags the exterior mean down
  so far that an even plateau sits at ~1.6x it and counts as a ">= 1.5x hot spot".

What is left uneven in the production run, and why
- The arc ENDS get less dose: a spot within half a felt patch (~30 deg outer, ~40 deg side) of
  an arc end is only under the patch for part of each sweep (the purple taper next to the
  head in the dose map). This is the main remaining CV (0.21). Slowing the roll near the arc
  ends (dose-feathering) would flatten it without moving closer to the head.
- Sector-seam ripple (~10 deg period) is a collision-model artifact; it alone costs part of
  the +-20% figure.
- Shoulders stay near zero: they are inside the head zone, which no rim-contact plan can
  reach without hitting the prongs.
- Same honesty note as before: fixed felt surface, friction applied by hand, no vibration;
  Preston dose is relative (see dose_summary.md for the one-coupon calibration).
"""
    with open(os.path.join(OUTP, "before_after.md"), "w") as f:
        f.write("# Production run vs limit-finding runs\n\n" + table + "\n" + notes)
    keep = ("ev", "ev_s", "plateau", "tg", "tg_s", "cov", "force", "prong", "time", "contact_time", "pressure")
    with open(os.path.join(OUTP, "metrics.json"), "w") as f:
        json.dump({k: {kk: R[kk] for kk in keep} for k, R in
                   (("limit_finding", B), ("production", P), ("production_equal_time", E))},
                  f, indent=2, default=float)
    print(table)
    print(notes)
    print("Files in outputs/production/:")
    for fn in sorted(os.listdir(OUTP)):
        print(f"  {fn:34s} {os.path.getsize(os.path.join(OUTP, fn))/1024:8.0f} KB")


if __name__ == "__main__":
    main()
