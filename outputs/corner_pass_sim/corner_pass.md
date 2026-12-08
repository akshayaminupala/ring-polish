# Near-flat corner pass in MuJoCo (force-controlled, rounded 1 mm felt corner)

Poses: corner_pos tilt +81 deg / traverse +6.5 mm (+Z side face); corner_neg tilt -81 / -6.5 mm (-Z side face). Roll swept 128->232 deg, 3 sweeps at 30 deg/s, 7.5 N PI controller, flying engage/retract.

## Force and head

| Pass | Filt out 5-10 N (polishing / incl. ramp) | Raw out 5-10 N (polishing / incl. ramp) | Filt mean / std / min-max (polishing) | Head contact | Closest head-felt distance (sweep / whole pass) | Slide during sweep |
|---|---|---|---|---|---|---|
| corner_pos | 0.00% / 5.08% | 0.00% / 5.05% | 7.50 / 0.17 / 6.97-7.93 N | 0 steps (max 0.00 N) | 0.79 / 0.79 mm (sweep) | 12.57-12.62 mm |
| corner_neg | 0.00% / 5.08% | 0.00% / 5.05% | 7.50 / 0.17 / 6.97-7.93 N | 0 steps (max 0.00 N) | 0.79 / 0.79 mm (sweep) | 12.57-12.62 mm |

## Coverage (shoulders_60 = within 60 deg of the head edge; strip_10 = within 10 deg)

Contact-line rule = analyze.py's rule (each contact marks a line across the face it is on, 0.5 mm, > 1 N). Geometric footprint = band surface >= 0.05 mm inside the rounded felt at the simulated poses (> 1 N).

| Coverage | Shoulders_60 all | outer / +Z / -Z | Strip_10 all | outer / +Z / -Z |
|---|---|---|---|---|
| production | 68.7% | 65.3 / 68.2 / 73.6% | 0.0% | 0.0 / 0.0 / 0.0% |
| corner_pass_alone | 60.6% | 0.0 / 100.0 / 100.0% | 60.7% | 0.0 / 100.0 / 100.0% |
| production_plus_corner | 86.3% | 65.3 / 100.0 / 100.0% | 60.7% | 0.0 / 100.0 / 100.0% |
| corner_geometric_footprint | 98.4% | 96.7 / 99.5 / 99.5% | 90.5% | 80.2 / 97.1 / 97.1% |
| production_plus_corner_geometric | 98.4% | 96.7 / 99.5 / 99.5% | 90.5% | 80.2 / 97.1 / 97.1% |

Closest polished point to the head edge (deg of band angle; outer / +Z / -Z):
- production: 11.9 / 17.9 / 11.3
- corner (contact lines): none / 0.0 / 0.0
- corner (geometric footprint): 1.4 / 0.0 / 0.0
