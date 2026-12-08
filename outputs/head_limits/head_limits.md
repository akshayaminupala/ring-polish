# Head limits from geometry vs probing

Limits = last safe roll angle each side of the head zone (up / down), as probed.
Safe arc = degrees of roll available for polishing.

| Pass | Source | Limit up | Limit down | Safe arc | vs probed (up / down / arc) |
|---|---|---|---|---|---|
| outer | probed (sim contact) | 120.9 | 238.9 | 242.0 | |
| outer | hull, margin 0.0 mm | 120.5 | 239.0 | 241.5 | -0.4 / +0.1 / -0.5 |
| outer | hull, margin 0.25 mm | 119.5 | 240.5 | 239.0 | -1.4 / +1.6 / -3.0 |
| outer | hull, margin 0.5 mm | 118.5 | 241.5 | 237.0 | -2.4 / +2.6 / -5.0 |
| outer | mesh, margin 0.0 mm | 120.5 | 239.0 | 241.5 | -0.4 / +0.1 / -0.5 |
| outer | mesh, margin 0.25 mm | 119.5 | 240.5 | 239.0 | -1.4 / +1.6 / -3.0 |
| outer | mesh, margin 0.5 mm | 118.5 | 241.5 | 237.0 | -2.4 / +2.6 / -5.0 |
| side_pos | probed (sim contact) | 290.8 | 69.2 | 221.6 | |
| side_pos | hull, margin 0.0 mm | 290.5 | 69.5 | 221.0 | -0.3 / +0.3 / -0.6 |
| side_pos | hull, margin 0.25 mm | 289.5 | 70.5 | 219.0 | -1.3 / +1.3 / -2.6 |
| side_pos | hull, margin 0.5 mm | 288.5 | 71.5 | 217.0 | -2.3 / +2.3 / -4.6 |
| side_pos | mesh, margin 0.0 mm | 290.5 | 69.5 | 221.0 | -0.3 / +0.3 / -0.6 |
| side_pos | mesh, margin 0.25 mm | 289.5 | 70.5 | 219.0 | -1.3 / +1.3 / -2.6 |
| side_pos | mesh, margin 0.5 mm | 288.5 | 71.5 | 217.0 | -2.3 / +2.3 / -4.6 |
| side_neg | probed (sim contact) | 110.8 | 248.5 | 222.3 | |
| side_neg | hull, margin 0.0 mm | 110.5 | 249.0 | 221.5 | -0.3 / +0.5 / -0.8 |
| side_neg | hull, margin 0.25 mm | 109.5 | 250.0 | 219.5 | -1.3 / +1.5 / -2.8 |
| side_neg | hull, margin 0.5 mm | 108.5 | 251.0 | 217.5 | -2.3 / +2.5 / -4.8 |
| side_neg | mesh, margin 0.0 mm | 110.5 | 248.5 | 222.0 | -0.3 / +0.0 / -0.3 |
| side_neg | mesh, margin 0.25 mm | 109.5 | 250.0 | 219.5 | -1.3 / +1.5 / -2.8 |
| side_neg | mesh, margin 0.5 mm | 108.5 | 251.0 | 217.5 | -2.3 / +2.5 / -4.8 |

Pose check: median band depth into the felt at the measured slide positions: outer 1.64 mm, side_pos 1.34 mm, side_neg 1.34 mm
Measured slide at 7.5 N (median, 5-95%): outer 3.64 (3.58-3.70) mm, side_pos 12.19 (12.16-12.22) mm, side_neg 12.20 (12.16-12.22) mm
