# Production run vs limit-finding runs

| Metric | Limit-finding runs (Steps 3-5) | **Production run** | Production, if equal time per face |
|---|---|---|---|
| Simulated time [s] | 93.1 | **71.7** | 71.7 |
| **Target region** = each face's safe arc (176 mm2; same region for all columns) | | | |
| Dose CV, target region (lower = more even) | 0.50 | **0.21** | 0.25 |
| Dose CV, target region, sector-smoothed | 0.48 | **0.16** | 0.22 |
| % target area within +-20% of its mean (raw / smoothed) | 12.2 / 13.4 | **73.1 / 88.1** | 50.7 / 45.2 |
| % target area with >= 50% of its mean (raw / smoothed) | 68.9 / 67.3 | **98.1 / 98.3** | 98.3 / 98.3 |
| Hot spots >= 1.5x target mean [% area] (raw / smoothed) | 13.3 / 10.7 | **2.0 / 0.0** | 0.1 / 0.0 |
| Hot spots >= 2x target mean [% area] (raw / smoothed) | 0.0 / 0.0 | **0.0 / 0.0** | 0.0 / 0.0 |
| Arc-middle plateau dose, +Z side / outer and -Z side / outer | 4.08 / 4.05 | **1.02 / 1.03** | 1.46 / 1.46 |
| **Whole exterior band** (incl. the unreachable head zone, ~1/3 of it at zero dose) | | | |
| Dose CV, exterior | 0.93 | **0.81** | 0.83 |
| % exterior within +-20% / >= 50% of exterior mean | 4.9 / 58.7 | **4.8 / 60.6** | 9.1 / 61.1 |
| Hot spots >= 2x exterior mean [% area] (raw / smoothed) | 26.3 / 27.8 | **6.7 / 0.0** | 9.0 / 19.2 |
| Mean dose outer / +Z / -Z face (x exterior mean) | 0.60 / 1.28 / 1.29 | **1.12 / 0.96 / 0.96** | 0.90 / 1.10 / 1.10 |
| Shoulders mean dose (x exterior mean) | 0.02 | **0.01** | 0.01 |
| Coverage outer face [%] (touch rule, >= 0.1 N) | 82.0 | **79.0** | 79.0 |
| Coverage +Z / -Z side face [%] | 79.9 / 79.7 | **75.2 / 76.8** | 75.2 / 76.8 |
| Coverage shoulders [%] | 30.5 | **20.0** | 20.0 |
| Coverage all exterior band [%] | 78.8 | **75.4** | 75.4 |
| Filtered force outside 5-10 N, polishing only [%] | 0.00 | **0.00** | 0.00 |
| Filtered force outside 5-10 N, incl. ramp-in [%] | 9.19 | **2.62** | 2.62 |
| Raw force outside 5-10 N, polishing / incl. ramp-in [%] | 0.00 / 9.13 | **0.00 / 2.60** | 0.00 / 2.60 |
| Prong (head) contact [steps] | 5878 | **0** | 0 |

Production plan (no probing; limits from the limit-finding runs minus 2 deg):
  - outer: arc 240.9 -> 118.9 deg (238.0 deg), 3 sweeps at 30.0 deg/s, band contact time 23.6 s
  - side_pos: arc 71.2 -> 288.8 deg (217.6 deg), 3 sweeps at 39.0 deg/s, band contact time 16.6 s
  - side_neg: arc 250.5 -> 108.8 deg (218.3 deg), 3 sweeps at 39.0 deg/s, band contact time 16.6 s
- Same number of sweeps on every face; side faces are swept faster (x1.30)
  because a side face has less area per degree of roll (13.5 vs 17.6 mm2/rad), so every spot
  gets the same Preston dose. The literal "same pass time per face" plan was NOT used: it
  would give the side faces ~1.22x the outer face's mean dose (last column,
  computed exactly by rescaling each face's dose to the average contact time).
- Flying engage/retract: force ramps in and out while the ring is rolling (no dwell stripe).

Hot spots >= 2x mean (raw dose):
  limit-finding: outer 112-117 deg (3.02x); outer 242-256 deg (3.12x); side+Z 0-86 deg (3.07x); side+Z 274-360 deg (3.12x); side-Z 0-86 deg (3.12x); side-Z 274-360 deg (3.12x)
  production   : outer 4-7 deg (2.67x); outer 24-26 deg (2.41x); outer 34-36 deg (2.53x); outer 44-46 deg (2.57x); outer 54-56 deg (2.47x); outer 74-76 deg (2.28x); outer 84-86 deg (2.28x); outer 94-96 deg (2.51x); outer 104-106 deg (2.4x); outer 284-286 deg (2.48x); outer 294-296 deg (2.54x); outer 304-306 deg (2.46x); outer 314-316 deg (2.51x); outer 324-326 deg (2.48x); outer 334-336 deg (2.38x); outer 344-346 deg (2.55x); outer 354-356 deg (2.69x)
  The production "hot spots" are all narrow (~2 deg) spikes on a fixed 10-deg pitch: MuJoCo
  reports one contact point per 10-deg band sector, at fixed spots on each sector hull, so the
  pressure lumps there. Real felt pressure is smooth. The "sector-smoothed" rows average the
  dose over one sector (10 deg) to remove exactly this artifact (applied to both columns);
  they also blur the arc ends by ~5 deg.
After smoothing, hot spots >= 2x mean:
  limit-finding: outer 110-117 deg (2.13x); outer 242-252 deg (2.36x); side+Z 0-83 deg (2.61x); side+Z 276-360 deg (2.62x); side-Z 0-82 deg (2.63x); side-Z 276-360 deg (2.63x)
  production   : none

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
