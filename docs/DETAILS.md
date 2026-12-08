# Details: robot ring polishing (Option 1)

This is the longer version of the README, with the full numbers and how each part works. The README already covers what broke, the reference ring, what the simulation can't tell you, the real-world plan and what I'd do with a week, so I haven't repeated those here.

![ring polishing run](../results/polishing_run.gif)

## Full results

| What the brief asks | Result |
|---|---|
| Share of the band covered | 75% of the outside of the band (outer face 79%, side faces 75–77%) |
| Shoulders (band within 60° of the head) | 68.7% with the three main passes, 86.3% after adding two corner passes |
| Force outside 5–10 N | 0% while polishing, 2.6% if you count the moment the wheel first touches down |
| Prong contact | none (at the ends of the main sweeps the head stays about 0.25–0.5 mm from the felt; in the corner passes the closest was 0.79 mm) |
| Evenness | 73% of the target area within ±20% of the average (88% after smoothing), and 98% gets at least half the average |

![coverage](../results/production_coverage.png)

## The setup

I used MuJoCo 3.17. The arm has four joints: one slides the ring toward the wheel, one slides it sideways, one tilts it up to ±94.5°, and one rolls it around the finger axis, the way you'd turn a ring in your fingers. The ring sits on a mandrel. The wheel is a felt cylinder 100 mm across, spinning at 3,000 rpm.

I split your ring file into the band and the head so I could tell which part was touching the wheel. I also had to cut the band into 36 slices of 10° each. MuJoCo wraps every part in its tightest convex shape for collisions, and for a ring that fills in the finger hole. The slices fix that, but they leave a small 10° ripple in the force, the polishing map and the coverage pictures.

At 3,000 rpm the edge of the wheel is moving at about 15.7 m/s, and MuJoCo's normal contact made the ring bounce, with force spikes up to 185 N. Softer felt and more damping didn't help. What worked was keeping the felt surface still for contact and adding the wheel's friction myself (0.5 times the pushing force, in the direction the rim moves). The felt squashes about 1.7 mm at 7.5 N.

## Force control

It's a PI controller that moves the ring in or out based on the measured force, with a 7.5 N target. The force reading goes through a 3 ms filter, the ring can't move faster than 3 mm/s, and there's anti-windup so it doesn't overshoot after hitting a limit. It responds in about 30 ms, which is ten times slower than the filter, so it stays stable.

## The passes

There are three main passes. On the outer face the ring just rolls flat against the wheel. For each side face the ring tilts 90° and shifts 17.25 mm sideways so it hangs off the edge of the wheel and only the side face touches.

On top of that there are two corner passes, which I added later for the shoulders. The ring lies almost flat (tilted about 81°) with the head hanging past the side of the wheel. Each one takes about 10 seconds.

## Staying away from the prongs

My first version found where the head was by rolling the ring until the head touched the wheel, then backing off. That works, but it means touching the prongs every time. For the final run I didn't probe. I took the limits from that early probing run and backed them off by 2°. To check them, I also worked the limits out from the ring's geometry alone (how close the head would be to the wheel at every roll angle, with a 0.5 mm gap), and the two agreed within 0.5°. Because of the 2° back-off, the head ends up about 0.25–0.5 mm from the felt at the end of each sweep. For example, the outer pass stops at 118.9°, where the 0.5 mm limit is 118.5° and the 0.25 mm limit is 119.5°. The next step would be to plan straight from the geometry with a full 0.5 mm margin, which means rerunning production.

## Even polishing

Holding a steady force doesn't mean every spot gets polished the same amount. To measure that I used Preston's law, which says the metal removed is roughly pressure × sliding speed × time, and built a map of how much polishing each spot got. My first run had perfect force but very uneven polish, and 59% of the polishing happened during the probing steps.

The final plan does three sweeps per face, never stops on the ring, touches down and lifts off while it's already moving, and sweeps the side faces about 1.3× faster because they have less area per degree of roll.

| | First run (probing) | Final run |
|---|---|---|
| Variation in polishing (CV) | 0.50 | 0.21 |
| Area within ±20% of the average | 12% | 73% |
| Prong contact | yes, while probing | none |

Polishing map from the first run. The bright spots got far more polishing than the rest:

![polishing map before](../results/limit_finding_dose_map.png)

Polishing map from the final run, which is much more even:

![polishing map after](../results/production_dose_map.png)

One thing about the coverage pictures: the thin red stripes near the head on the outer face aren't really missed spots. MuJoCo only reports contact at a few fixed points on each 10° slice, and near the head the ring only touches briefly, so the small gaps between those points get counted as unpolished. Real felt presses on a continuous patch, so if anything the coverage numbers are a bit low.

## The shoulders

With just the three main passes, the shoulders get polished except for a strip about 2–3 mm wide right next to the head. The wheel is so big that the head reaches it before the shoulder does.

I also checked smaller wheels, using geometry only (no force-controlled run):

| Wheel | Shoulders polished | Strip within 10° of the head |
|---|---|---|
| 100 mm | 69% | 0% |
| 50 mm | 73% | 0% |
| 25 mm | 81% | 0.8% |
| 15 mm | 90% | 38% |

So smaller wheels do help, but you need to go down to about 15 mm before they get near the head, and even then the strip right next to it stays mostly unpolished. A 15 mm wheel would score higher on the shoulders overall than the corner passes, but at the same rpm its edge moves about 6× slower, so it would polish much more slowly, and these numbers haven't been checked with force control.


The corner passes worked much better. With the ring nearly flat and the head hanging off the side of the wheel, both side faces get polished right up to the head with the same 7.5 N force control. The shoulders went from 68.7% to 86.3%, the force stayed in range, and the head never got closer than 0.79 mm.

![corner passes](../results/corner_pass_coverage.png)

Two things are still open. The outer face right beside the head isn't confirmed, and nothing reaches the bridge under the head. The other catch is that in this pose the gap to the head is sideways, so pressing harder is safe, but the ring has to be positioned within about ±0.2 mm along the wheel's axis.

## Wheel wobble

Real wheels aren't perfectly round, so I added ±0.05 mm and ±0.1 mm of wobble at 50 Hz (once per turn) and made the felt 5% uneven.

At first it barely changed anything. It turned out MuJoCo's soft contact absorbs fast motion: at 50 Hz the felt only pushes back about 3 N per mm instead of about 15. So I scaled the wobble up 5.1× to get a realistic swing of about ±1.4 N. With that, the filtered force still stayed within 5–10 N, and the raw force went outside for only 0.04% of the time.

Tuning the controller can't fix this, because the wobble is at 50 Hz and the controller only reacts at about 5 Hz. What did work was learning the wobble pattern on each turn and cancelling it ahead of time, the same trick hard drives use. That cut the ripple from 1.41 N to 0.02 N, but it needs a fast actuator on a real machine. The simpler real fix is to keep the wheel running true.

## A real-world example

Old Moon, a jewelry machinery maker in Thailand, showed a multi-tool machine at the 2024 Bangkok Gems & Jewelry Fair: a 6-axis arm moves the ring between several polishing stations with different tools, polishing it straight from casting, with a quick hand touch-up at the end([video](https://www.youtube.com/watch?v=dHloeR4PRCo)). 

## Where everything is

| Path | What it is |
|---|---|
| `castable_reference_solitaire_size6.stl` | the reference ring (mm) |
| `band.stl`, `head.stl`, `band_sectors/` | the ring split into band and head, and the band cut into 36 slices |
| `scene.xml`, `scene_arm.xml` | MuJoCo scenes (`scene_arm.xml` is the main one) |
| `split_ring.py`, `split_band_sectors.py` | prepare the ring meshes |
| `feasibility.py`, `arm_test.py` | contact tests, the arm setup and the bounce fix |
| `polish_run.py` | force controller and the first (probing) passes |
| `analyze.py`, `dose.py` | coverage, force stats and the polishing map |
| `production.py`, `production_report.py` | the final run and the before/after report |
| `head_limits.py` | the geometry check of the safe zones |
| `experiments/` | the extras: `vibration_test.py`, `shoulder_coverage.py`, `shoulder_reach.py`, `corner_pass_sim.py` |
| `outputs/production/` | final results |
| `outputs/` (top level) | the first, probing run |
| `outputs/head_limits/`, `vibration/`, `shoulders/`, `shoulder_reach/`, `corner_pass_sim/` | results from the extra experiments |
| `results/` | the pictures used in the README |

## How to run it

The run logs are 30–50 MB each, so they're not in the repo. Running the scripts creates them again. Run `production.py` before `production_report.py`.

```
python -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/python production.py                    # final run
.venv/bin/python production_report.py             # before/after report
.venv/bin/python experiments/corner_pass_sim.py   # shoulder corner passes
.venv/bin/python experiments/vibration_test.py    # wobble test (~2 min)
.venv/bin/python experiments/shoulder_reach.py    # wheel-size study (~20 min)
# to watch it live on a Mac:
.venv/bin/python .venv/bin/mjpython polish_run.py all --view
```