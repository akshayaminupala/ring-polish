# Shoulder reach: wheel size and corner pass (geometry only)

Head edges at band angle 164.9 / 195.1 deg (stone at 180). Gap = closest polished band point to the head edge, in deg of band angle and mm along the band's outer edge (r = 9.75 mm). Head clearance margin 0.5 mm to the undeformed felt. Shoulders_60 = exterior band within 60 deg of the head edge.
Polished = >= 0.05 mm inside the felt at a usable pose. Threshold calibrated so the 100 mm wheel gives the sim's 68.7% (threshold mm -> %: 0.0->69.5, 0.05->68.6, 0.1->67.7, 0.15->66.8, 0.2->65.9, 0.25->65.0, 0.3->64.0, 0.35->63.0, 0.4->62.1, 0.45->61.0, 0.5->60.0, 0.55->59.0, 0.6->57.9, 0.65->56.8, 0.7->55.6, 0.75->54.5, 0.8->53.3, 0.85->52.0, 0.9->50.7, 0.95->49.3, 1.0->47.9); the result is not sensitive to it.

## (1) Wheel diameter sweep (current three passes, sharp felt, width 20 mm)

| Wheel | Gap outer face (low / high side) | Gap +Z side | Gap -Z side | Shoulders_60 covered | outer / +Z / -Z | 10 deg strip covered | Safe roll limits outer; +Z; -Z (deg) |
|---|---|---|---|---|---|---|---|
| 100 mm | 16.0 deg (2.7 mm) / 16.0 deg (2.7 mm) | 15.0 deg (2.6 mm) / 15.0 deg (2.6 mm) | 15.0 deg (2.6 mm) / 14.7 deg (2.5 mm) | **68.6%** | 73.4 / 65.3 / 65.7% | 0.0% | 118.5/241.5; 288.5/71.5; 108.5/251.0 |
| 50 mm | 13.7 deg (2.3 mm) / 13.7 deg (2.3 mm) | 12.2 deg (2.1 mm) / 12.2 deg (2.1 mm) | 12.2 deg (2.1 mm) / 12.2 deg (2.1 mm) | **73.0%** | 77.2 / 70.3 / 70.3% | 0.0% | 123.0/237.0; 291.5/68.5; 111.5/248.5 |
| 25 mm | 10.6 deg (1.8 mm) / 10.6 deg (1.8 mm) | 9.4 deg (1.6 mm) / 9.4 deg (1.6 mm) | 9.4 deg (1.6 mm) / 8.4 deg (1.4 mm) | **80.9%** | 82.3 / 79.4 / 80.4% | 0.8% | 129.5/230.5; 298.5/61.5; 118.5/240.5 |
| 15 mm | 7.9 deg (1.3 mm) / 7.9 deg (1.3 mm) | 3.2 deg (0.5 mm) / 3.2 deg (0.5 mm) | 3.2 deg (0.5 mm) / 2.1 deg (0.4 mm) | **89.7%** | 86.8 / 91.2 / 92.2% | 38.4% | 135.5/224.5; 312.0/48.0; 132.0/227.0 |

## (2) Corner pass, 100 mm wheel

Search: tilt -90..90 deg (15 deg steps, then 3 deg), traverse -18..18 mm (1.5 mm, then 0.5 mm), roll 2 deg (then 1 deg). The ring comes down from above until the band is 1.64 mm radially into the felt. Best pose per face.

| Felt corner radius | Face | Current passes: gap | Best corner pose (tilt, traverse) | Corner pass: gap | This face's 10 deg strip polished: current -> + corner | Shoulders_60: current -> + this corner pose |
|---|---|---|---|---|---|---|
| 0 mm | outer | 16.0 deg (2.7 mm) | -87 deg, -2.5 mm | **0.0 deg (0.0 mm)** | 0.0% -> 71.9% | 68.6% -> 86.5% |
| 0 mm | side+Z | 15.0 deg (2.6 mm) | 93 deg, -2.5 mm | **0.0 deg (0.0 mm)** | 0.0% -> 100.0% | 68.6% -> 86.7% |
| 0 mm | side-Z | 14.7 deg (2.5 mm) | -87 deg, -2.5 mm | **0.0 deg (0.0 mm)** | 0.0% -> 100.0% | 68.6% -> 86.5% |
| 0 mm | all three corner poses added | | | | all faces 0.0% -> 100.0% | 68.6% -> **100.0%** |
| 1 mm | outer | 16.0 deg (2.7 mm) | 81 deg, 4.0 mm | **0.0 deg (0.0 mm)** | 0.0% -> 68.0% | 68.8% -> 86.5% |
| 1 mm | side+Z | 15.0 deg (2.6 mm) | 81 deg, 6.5 mm | **0.0 deg (0.0 mm)** | 0.0% -> 100.0% | 68.8% -> 86.2% |
| 1 mm | side-Z | 14.2 deg (2.4 mm) | -81 deg, -6.5 mm | **0.0 deg (0.0 mm)** | 0.0% -> 100.0% | 68.8% -> 86.0% |
| 1 mm | all three corner poses added | | | | all faces 0.0% -> 99.1% | 68.8% -> **99.9%** |
| 2 mm | outer | 16.0 deg (2.7 mm) | 81 deg, 4.0 mm | **0.0 deg (0.0 mm)** | 0.0% -> 56.7% | 67.7% -> 85.3% |
| 2 mm | side+Z | 16.5 deg (2.8 mm) | 81 deg, 7.0 mm | **0.0 deg (0.0 mm)** | 0.0% -> 99.8% | 67.7% -> 84.9% |
| 2 mm | side-Z | 15.4 deg (2.6 mm) | -81 deg, -7.0 mm | **0.0 deg (0.0 mm)** | 0.0% -> 99.8% | 67.7% -> 84.6% |
| 2 mm | all three corner poses added | | | | all faces 0.0% -> 95.2% | 67.7% -> **99.2%** |
