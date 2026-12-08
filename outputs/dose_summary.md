# Preston polish dose (all passes)

| Metric | Value |
|---|---|
| Mean dose, exterior band (incl. unreached) | 23.489 MPa*m (relative units) |
| Coefficient of variation (exterior) | **0.93** |
| Exterior area within +-20% of mean dose | **4.9%** |
| Exterior area with >= 50% of mean dose (stricter 'polished') | **58.7%** (vs 97.8% touched at all) |
| Reached area only: mean / CV | 1.02x exterior mean / 0.90 |
| Hot spots >= 1.5x mean | 35.8% of exterior area |
| Hot spots >= 2x mean | 26.3% of exterior area |
| outer face | mean 0.60x, CV 0.98, >=50% of mean: 51.9%, within +-20%: 7.4% |
| +Z side face | mean 1.28x, CV 0.78, >=50% of mean: 64.9%, within +-20%: 4.5% |
| -Z side face | mean 1.29x, CV 0.77, >=50% of mean: 65.0%, within +-20%: 2.8% |
| shoulders (+-45 deg of stone, incl. bridge) | mean 0.02x, CV 2.25, >=50% of mean: 0.0%, within +-20%: 0.0% |
| Contact pressure, outer | force-weighted mean 1.01 MPa, 99th pct 2.33 MPa; median patch span 60 deg |
| Contact pressure, side+Z | force-weighted mean 0.56 MPa, 99th pct 1.19 MPa; median patch span 83 deg |
| Contact pressure, side-Z | force-weighted mean 0.57 MPa, 99th pct 1.22 MPa; median patch span 82 deg |
| Share of total dose from 'polishing' phases | 36% |
| Share of total dose from 'probe' phases | 59% |
| Share of total dose from 'engage' phases | 4% |

Hot spots (>= 2x mean exterior dose):
  - outer 111.8-116.6 deg: peak 3.02x mean, 1.5 mm2; 77% of it from 'probe'
  - outer 242.3-255.6 deg: peak 3.12x mean, 4.07 mm2; 67% of it from 'probe'
  - side+Z 0.0-86.1 deg: peak 3.07x mean, 20.29 mm2; 64% of it from 'probe'
  - side+Z 274.0-360.0 deg: peak 3.12x mean, 20.27 mm2; 64% of it from 'probe'
  - side-Z 0.0-86.0 deg: peak 3.12x mean, 20.27 mm2; 65% of it from 'probe'
  - side-Z 273.8-360.0 deg: peak 3.12x mean, 20.32 mm2; 64% of it from 'probe'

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
