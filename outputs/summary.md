# Ring polishing - results (outer face + both side faces)

| Metric | Value |
|---|---|
| Passes | outer face (tilt 0), +Z side face (tilt +90), -Z side face (tilt -90); 3000 rpm, 7.5 N target; 93.1 s simulated |
| Coverage - outer face | **82.0%** (91.6 of 111.7 mm2) |
| Coverage - +Z side face | **79.9%** (73.0 of 91.4 mm2) |
| Coverage - -Z side face | **79.7%** (72.8 of 91.4 mm2) |
| Coverage - shoulders (+-45 deg of stone, incl. bridge) | **30.5%** (27.9 of 91.4 mm2) |
| Coverage - inner face (finger side) | **0.0%** (0.0 of 94.7 mm2) |
| Coverage - all exterior band surface | **78.8%** (237.5 of 301.3 mm2) |
| Force, outer face (tilt 0) | filtered outside 5-10 N: **0.00%** polishing only / 15.35% incl. ramp-in; raw: 0.00% / 15.29%; filtered mean 7.50 N, std 0.18 N |
| Force, +Z side face (tilt +90) | filtered outside 5-10 N: **0.00%** polishing only / 7.31% incl. ramp-in; raw: 0.00% / 7.26%; filtered mean 7.50 N, std 0.11 N |
| Force, -Z side face (tilt -90) | filtered outside 5-10 N: **0.00%** polishing only / 7.29% incl. ramp-in; raw: 0.00% / 7.24%; filtered mean 7.50 N, std 0.10 N |
| Force, all passes | filtered outside 5-10 N: **0.00%** polishing only / 9.19% incl. ramp-in; raw: 0.00% / 9.13% |
| Prong contact, outer face (tilt 0) | 1200 steps = 120.0 ms; peak 0.18 N raw / 0.10 N filtered; only during probes: yes |
| Prong contact, +Z side face (tilt +90) | 2361 steps = 236.1 ms; peak 0.33 N raw / 0.17 N filtered; only during probes: yes |
| Prong contact, -Z side face (tilt -90) | 2317 steps = 231.7 ms; peak 0.34 N raw / 0.17 N filtered; only during probes: yes |
| Head zone (roll skipped), outer face (tilt 0) | 120.9 -> 238.9 deg through the stone = **118.1 deg** |
| Head zone (roll skipped), +Z side face (tilt +90) | 290.8 -> 69.2 deg through the stone = **138.4 deg** |
| Head zone (roll skipped), -Z side face (tilt -90) | 110.8 -> 248.5 deg through the stone = **137.6 deg** |
| Outer face inside the outer pass's head zone | **33.7%** of outer face |

Method notes
- Collision model: the band collides as 36 convex 10-degree sectors (not one convex hull,
  which would fill in the finger hole). Pressed into the soft felt, a face touches as a
  PATCH of several contacts; each contact is logged with its own normal force.
- Coverage counts a contact only if (a) the filtered total band force was > 1.0 N and
  (b) that contact itself carried >= 0.1 N (patch edges carry ~0.01 N).
  Each counted contact stands for a LINE across the face it pressed on:
    outer face: across the full 1.8 mm width (flat face, parallel to the rim)
    side face : radially across the full 1.5 mm width (the rim's top line runs
                radially across the flat face)
  A triangle (mesh subdivided to <= 0.1 mm edges) is covered if such a line passed within
  0.5 mm of it. Lines only credit triangles of the SAME face: outer-face contacts
  never count for the side faces (no edge tolerance carried over), and vice versa.
- Sensitivity to the per-contact force threshold:
    contact >= 0.05 N: outer 82.0%, +Z side 79.9%, -Z side 79.8%, shoulders 30.7%
    contact >= 0.1  N: outer 82.0%, +Z side 79.9%, -Z side 79.7%, shoulders 30.5%
    contact >= 0.3  N: outer 75.1%, +Z side 77.1%, -Z side 77.1%, shoulders 17.2%
- Shoulders = all exterior band surface (outer, both sides, bridge) within
  135-225 deg around the band (stone at 180 deg); overlaps the per-face rows.
- Furthest band angles reached either side of the stone (0 = opposite the stone, 180 = under it):
    outer face 153.4 / 206.7 deg, +Z side 155.1 / 204.6 deg, -Z side 155.1 / 205.5 deg
  Coverage reaches further toward the stone than the roll limits suggest because a whole
  felt patch (~+-30 deg on the outer face, ~+-40 deg on a side face) is in contact.
  Past the outer-face roll limits (about 122-153 and 207-235 deg) only the STATIONARY edge of
  that patch touches, lightly (< 0.3 N per contact), and MuJoCo reports one point per 10-deg
  sector there, so that arc shows thin uncovered stripes in the picture. Treat it as lightly
  touched; the 0.3 N row above is the conservative coverage figure.
- The side-face force dips briefly every ~10 deg of roll (still inside 5-10 N): that is a
  sector seam passing the wheel edge, an artefact of the 36-sector collision model.
- Side passes: tilt +-90 deg lays the ring flat; a traverse slide hangs it 17.25 mm past the
  wheel's centre plane so only one strip of the side face rests on the 20 mm-wide felt. The
  head sticks out 2.0 mm past each side face, so it hits whenever it is over the felt; the
  measured head zone is ~138 deg of roll on each side (vs 118 deg for the outer face).
- Raw force = per-step sum of mj_contactForce normals over the band; filtered = that signal
  through a first-order low-pass (tau = 3 ms), like a real force sensor. "Polishing only" =
  force-controlled sweeps and probes; "incl. ramp-in" adds the engage phases.
- Head contact is longer on the side passes (~0.23 s each) because there the head first
  touches the felt very lightly (<0.1 N) and the creep (15 deg/s) continues until the
  FILTERED head force passes the 0.1 N trip; peak head force stayed <= 0.34 N.
- Honesty note: the force trace is unusually smooth. The felt contact surface is a FIXED
  cylinder and the wheel's friction is applied by hand (mu * normal force along the rim
  motion), because MuJoCo's solver throws the ring off a surface sliding at 15.7 m/s.
  No wheel run-out, imbalance, vibration, felt wear or compound is modelled, so real
  force noise would be noticeably higher.
