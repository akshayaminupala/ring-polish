"""Coverage of the band next to the head, measured from the head's edges.

Same coverage rule as analyze.py (contact lines, 0.5 mm, >1 N total, >=0.1 N per contact,
same-face only). Band angle: 0 = opposite the stone, 180 = stone. The head's footprint
(head.stl vertices) spans band angles HEAD = 164.9..195.1 deg.
  shoulders_60 : band within 60 deg of the head edge on each side (104.9-164.9, 195.1-255.1)
  strip_10     : band within 10 deg of the head edge on each side (154.9-164.9, 195.1-205.1)
  under_head   : the band under the head's footprint (164.9-195.1), for context
All exterior faces (outer, +Z, -Z, bridge). Read-only: writes only outputs/shoulders/.

  python experiments/shoulder_coverage.py
"""
import os
import sys

# Lives in experiments/ but imports the main-folder modules (analyze, polish_run, ...) and uses
# paths relative to the repo root (scene_arm.xml, *.stl, outputs/...): put the repo root on
# sys.path and work from it, so `python experiments/<name>.py` works from any directory.
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
os.chdir(ROOT)


import numpy as np
import trimesh

import analyze
from production_report import PROD_LOGS

OUT = "outputs/shoulders"


def head_span():
    v = trimesh.load("head.stl").vertices
    a = np.degrees(np.arctan2(v[:, 0], -v[:, 1])) % 360
    return float(a.min()), float(a.max())


def main():
    os.makedirs(OUT, exist_ok=True)
    lo, hi = head_span()
    regions = {
        "shoulders_60 (60 deg each side of head)": [(lo - 60, lo), (hi, hi + 60)],
        "strip_10 (10 deg each side of head)": [(lo - 10, lo), (hi, hi + 10)],
        "under_head (head footprint)": [(lo, hi)],
        "analyze.py shoulders (135-225 deg)": [analyze.SHOULDER],
    }
    band = trimesh.load("band.stl")
    fine, face, ang, area = analyze.band_regions(band, 0.1)
    ext = face != "inner"
    runs = {"limit-finding": {p: analyze.load_log(f) for p, f in analyze.LOGS.items()},
            "production": {p: analyze.load_log(f) for p, f in PROD_LOGS.items()}}
    cov = {k: analyze.covered_mask(face, fine.triangles_center, logs) for k, logs in runs.items()}

    faces = [("all exterior", ext), ("outer", face == "outer"), ("+Z side", face == "side+Z"),
             ("-Z side", face == "side-Z"), ("bridge", face == "bridge")]
    L = ["# Coverage next to the head", "",
         f"Head footprint on the band: {lo:.1f}-{hi:.1f} deg (stone at 180). "
         "Coverage rule as in analyze.py.", ""]
    for rname, spans in regions.items():
        inr = np.zeros(len(ang), bool)
        for a0, a1 in spans:
            inr |= (ang >= a0) & (ang <= a1)
        span_txt = ", ".join(f"{a0:.1f}-{a1:.1f}" for a0, a1 in spans)
        L += [f"## {rname}: {span_txt} deg", "",
              "| Face | Area [mm2] | Limit-finding covered | Production covered |",
              "|---|---|---|---|"]
        for fname, fm in faces:
            m = inr & fm
            A = area[m].sum()
            if A < 1e-6:
                continue
            cells = [f"{100 * area[m & cov[k]].sum() / A:.1f}% ({area[m & cov[k]].sum():.2f} mm2)"
                     for k in runs]
            L.append(f"| {fname} | {A:.2f} | {cells[0]} | {cells[1]} |")
        L.append("")
    text = "\n".join(L)
    open(os.path.join(OUT, "shoulders.md"), "w").write(text)
    print(text)


if __name__ == "__main__":
    with np.errstate(all="ignore"):
        main()
