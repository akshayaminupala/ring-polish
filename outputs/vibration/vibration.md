# Force robustness with wheel run-out + felt stiffness noise (outer face)

Stiffness noise: std 5% around the circumference in every vibration case.
Polishing = sweep phase with the band in contact; 'incl. ramp' adds the flying engage.

| Case | Run-out nominal (simulated) | Ctrl | 50 Hz raw amp | Filt out 5-10 N (pol / incl. ramp) | Raw out 5-10 N (pol / incl. ramp) | Filt std | Raw std | Filt min-max | Raw min-max | Head contact |
|---|---|---|---|---|---|---|---|---|---|---|
| baseline | +-0.00 (0.000) mm | pi | 0.01 N | 0.00% / 2.48% | 0.00% / 2.46% | 0.198 N | 0.229 N | 6.84-8.19 N | 6.67-9.14 N | 0 steps |
| runout_0.05 | +-0.05 (0.050) mm | pi | 0.15 N | 0.00% / 2.53% | 0.00% / 2.51% | 0.161 N | 0.223 N | 6.75-8.12 N | 6.55-9.40 N | 0 steps |
| runout_0.10 | +-0.10 (0.100) mm | pi | 0.29 N | 0.00% / 2.53% | 0.00% / 2.50% | 0.199 N | 0.287 N | 6.88-8.20 N | 6.44-8.84 N | 0 steps |
| runout_0.05_eq | +-0.05 (0.255) mm | pi | 0.73 N | 0.00% / 2.46% | 0.00% / 2.45% | 0.421 N | 0.587 N | 6.30-8.55 N | 5.47-10.99 N | 0 steps |
| runout_0.10_eq | +-0.10 (0.510) mm | pi | 1.41 N | 0.00% / 2.42% | 0.04% / 2.48% | 0.772 N | 1.071 N | 5.60-9.10 N | 4.79-23.89 N | 0 steps |
| runout_0.05_eq_ff | +-0.05 (0.255) mm | pi+ff | 0.01 N | 0.00% / 2.43% | 0.00% / 2.41% | 0.115 N | 0.196 N | 6.97-7.91 N | 6.40-9.25 N | 0 steps |
| runout_0.10_eq_ff | +-0.10 (0.510) mm | pi+ff | 0.02 N | 0.00% / 2.37% | 0.00% / 2.36% | 0.099 N | 0.214 N | 6.91-7.89 N | 5.82-13.88 N | 0 steps |

Notes
- Literal vs force-equivalent ("eq") run-out: MuJoCo's soft felt contact (20 ms time
  constant) passes only ~3 N/mm of a 50 Hz rim motion, vs 15 N/mm for slow motion. Real felt
  does not soften like that, so the literal cases under-state the ripple ~5x. The eq cases
  scale the simulated run-out x5.1 so the 50 Hz force ripple matches 15 N/mm x nominal
  (0.73 / 1.41 N measured vs 0.75 / 1.5 N intended). Quote the eq rows as the realistic ones.
- PI alone: the filtered force never leaves 5-10 N, but at +-0.10 mm (eq) the raw force dips
  below 5 N in 50 Hz troughs when the slow mean sags (0.04 % of polishing time) and spikes to
  24 N for single 0.1 ms steps. 94 % of the raw force variance is at 50 Hz; the PI loop
  (~5 Hz bandwidth, 3 mm/s rate limit) cannot and should not chase that, so gain tuning does
  not help. The 3 ms sensor filter only takes ~27 % off a 50 Hz ripple.
- pi+ff: adaptive run-out cancellation removes the 50 Hz component (1.41 -> 0.02 N) and the
  raw out-of-range time (81 -> 2 steps, both 0.1 ms single-step spikes at sector seams).
  The learned slide motion is +-0.095 mm at 50 Hz: about the nominal run-out, as expected.
- Filtered std with ff (0.10 N) is LOWER than the no-vibration baseline (0.20 N). That gain
  is in the slow (<20 Hz) sector-seam ripple (0.18 -> 0.08 N), not something the feedforward
  targets: in the eq case the felt still moves ~0.4 mm relative to the ring at 50 Hz, which
  blurs the 36-sector contact switching. Treat it as a simulation side effect, not a benefit.
- Real-world caveat for ff: the slide has to move +-0.1 mm at 50 Hz (peak 31 mm/s, ~1 g).
  A ball-screw axis or a robot wrist usually cannot; an active compliant force flange or a
  voice-coil stage can. The cheaper real fix is to true/dress the wheel (smaller run-out);
  the PI loop alone already keeps the FILTERED force in range up to +-0.1 mm.
- Stiffness noise (5 % std, fixed circumferential pattern) is in every vibration case; on
  its own it is too small to see next to the run-out (its harmonics are also low-passed by
  the contact model, the same way as the run-out).

