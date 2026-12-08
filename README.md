# Robot ring polishing (Castable take-home, Option 1)

I built a MuJoCo simulation where a robot arm holds your reference ring against a spinning felt wheel and polishes the band and shoulders. While it's polishing, the contact force stays between 5 and 10 N, and it never touches the prongs.

I picked this option because I'd already worked on the CAD side with Ring Agent, but I had never built a contact simulation or a force controller. It's also the job that's hardest on people right now. Polishing is still done by hand, workers cut their fingers and breathe in the dust, and finishing is over 60% of the labor that goes into a piece of jewelry.

![the robot polishing the ring](results/polishing_run.gif)

## Results

| | |
|---|---|
| Outside of the band polished | 75% |
| Shoulders polished | 69% with the three main passes, 86% after adding the two corner passes (the side faces go right up to the head) |
| Force outside 5–10 N | 0% while polishing, 2.6% if you include the moment the wheel first touches down |
| Prong contact | none. At the ends of the main sweeps the head stays about 0.25–0.5 mm from the felt, and 0.79 mm in the corner passes |

production.py runs the three main passes. The two corner passes for the shoulders are a separate script, experiments/corner_pass_sim.py, so the 86% shoulder number needs both.

The only part it can't reach is the bridge under the head and a few millimetres of the outer face right next to it. A 100 mm wheel is just too big to get in there without hitting the prongs.

![force stays in the green band](results/production_coverage.png)
![green = polished, red = not reached](results/corner_pass_coverage.png)

## How it works

The controller keeps moving the ring in or out so the force stays at 7.5 N. The robot also needs to know where to stop turning so the head never reaches the wheel. I found those limits in an early run, then backed them off by 2°, and a separate check on the ring's 3D model agrees with them within half a degree. At the end of each sweep the head ends up about 0.25–0.5 mm from the felt, and the final run never touches it.

Holding a steady force turned out to be the easy part. Getting every spot polished the same amount was harder, so I tracked how much each spot gets polished and changed the sweeps until it was even. Now 73% of the surface is within ±20% of the average, compared to 12% at the start.

For the shoulders, I lay the ring almost flat so the head hangs off the side of the wheel. That lets the felt polish the side faces all the way up to the head.

## What broke

**The ring kept bouncing off the wheel.** The felt moves at about 16 m/s and the simulator couldn't handle contact with something that fast, so the ring kept bouncing and the force was all over the place. I ended up splitting what the wheel does into two parts. The felt stays still for contact, so the ring is pressing into a calm surface, and I add the sideways rub from the spinning wheel myself in code. After that the ring stayed in contact the whole time. The downside is that the simulation is now smoother than real life, which is part of why I tested wheel wobble separately.

**My first version found the prongs by bumping into them.** It rolled the ring until the head touched the wheel and then backed off, which is exactly what you don't want with a real stone. For the final run I took those limits, backed them off by 2° so it stops short of the head, and checked them against the ring's 3D model, which agreed within half a degree. Now nothing touches. Next time I'd plan straight from the 3D model and skip the bumping run entirely.

**The force was perfect but the polish wasn't.** It held 7.5 N the whole time, but some spots got way more polishing than others, wherever the robot paused, and the side faces got about 4× more than the outer face. That's when I realised time on each spot matters as much as force. I changed the sweeps so the robot never stops and moves faster over the narrow side faces, and the variation dropped from 0.50 to 0.21.

**The wheel couldn't reach the shoulder next to the head.** The head kept hitting the wheel first. I checked smaller wheels, using geometry only. They help, but you need to go down to about 15 mm before they get near the head, and even then the strip right next to it stays mostly unpolished. Laying the ring almost flat with the head hanging off the side of the wheel is what finally worked, and the shoulders went from 69% to 86%.

**The simulator was hiding the wheel's wobble.** Real wheels wobble a little, so I added that, and almost nothing happened, which seemed too good. It turned out the simulated felt absorbs fast shaking, so the wobble looked about 5× weaker than it should. Once I made it realistic the force did slip out of range for short moments. Learning the wobble pattern each turn and cancelling it fixed that in the simulation, but on a real machine it's simpler to make sure the wheel runs true.

## Something I noticed in your reference ring

When I split the ring file into the band and head, I noticed a few things and checked them on the STEP file:

- The head isn't actually attached to the band. They're two separate solids with a 0.5 mm gap between them. (I treat them as one part in the simulation.)
- One prong is 0.55 mm thick, while the other three are 0.90 mm. That's below the usual 0.8 mm minimum.
- There's a slot under the bridge that leaves only 0.10 mm of metal on the finger side.
- The stone seat might be tight for a 5.0 mm stone. The seat ring is 4.6 mm and the prong tips are about 4.1 mm apart. That could be on purpose, since prongs get opened up to set the stone, but it wouldn't pass a strict "fits 5.0 mm ± 0.05 mm" check.

The size is right (16.5 mm inside, so a size 6), and it weighs 2.77 g in 18K, which lines up with the "3 g ring" in the brief. None of this affects the polishing results, but the first four would fail a manufacturability check.

## What the simulation can't tell you

| | |
|---|---|
| How much gold actually comes off | The polishing dose shows how much each spot was worked, not how many microns or milligrams were removed. |
| The actual shine | Good coverage and even polishing don't guarantee a mirror finish or that scratches are gone. |
| The polishing compound | Different compounds change how much it cuts, the friction and the final finish. None of that is modelled. |
| Heat | Friction heats the ring locally, which can damage heat-sensitive stones like emerald or opal. |
| How the felt really squashes | Real felt spreads around curved surfaces and can reach areas the plan treats as protected. |
| Wheel wear | The wheel's size, stiffness and polishing power change as it wears. |
| Prongs snagging | Loose felt fibres can catch a prong even when the shapes say there's enough clearance. |
| Holding the ring | In the simulation the ring is welded to its holder. A real ring can slip, turn or bend. |
| Casting differences | The real ring won't exactly match its CAD file, which can use up the safety gap. |
| A real robot's force control | Sensor noise, delays, calibration errors and play in the joints all affect how well it holds 7.5 N. |

## What I'd add in real life

The most important thing would be vision. A camera or 3D scanner at the station would check where the ring is actually sitting on the holder and where the prongs really are, and the plan would adjust to that ring instead of the design file. The corner pass especially needs this, since the ring has to be within about ±0.2 mm. A camera could also check the finish afterwards and send back anything with dull spots.

I'd also add a force sensor at the wrist (ideally a compliant force flange), a holder that grips the ring from the inside, and regular checks that the wheel is still round.

## What I'd try first on real rings

1. A robot holding the ring against fixed wheels, with a compliant force flange at the wrist. It's the closest to what I simulated, so it's the safest place to start. Old Moon in Thailand already shows a robot polishing cast rings this way([video](https://www.youtube.com/watch?v=IR9Wq3yQct0&themeRefresh=1)).
2. Having an expert polisher teach the robot by controlling it remotely while feeling the force, then training the robot to copy them. That gets at the part a simulation can't judge, which is how good the finish actually looks.
3. A small polishing tip for the area right next to the stone, where the big wheel can't reach.

## The first thing that would go wrong

I think it's that the real ring won't match the design file. Cast rings shrink a bit, have small bumps, and the prongs bend slightly when the stone is set, so a safety gap of a few tenths of a millimetre can disappear. The robot also can't feel a prong brushing the wheel because that force is tiny compared to the normal push. So the wheel catches a prong, bends it or loosens the stone, and since the wheel pulls with more than 100× the ring's weight, it can yank the ring right off the holder. Using vision to find the real ring's position and prongs, and planning from that, would fix most of this.

Polishing too much is the other risk. Every pass takes off a little metal, so the band gets thinner, and if the head is polished later with smaller tools the prongs and stone seat change too. The ring could look great and still not hold its stone properly. This ring is already close to the limit in places (the 0.55 mm prong and the 0.10 mm wall), so there isn't much metal to spare. I'd weigh each ring before and after, measure the band and prongs on the first few, and stop at a set amount rather than polishing until it looks good.

## With a full week

1. Let the robot come up with its own polishing strategy. Instead of me designing the sweeps, it would search over ring orientation, contact position and speed to get the best coverage and evenness with zero prong contact. I'd really like to see whether it finds the corner pass on its own, or something better.
2. Pick the right tool for each spot. My wheel-size test showed smaller wheels help but don't fully reach the strip next to the head on their own, so I'd add a few wheels and small tips and let the planner decide which tool to use where and in what order, balancing coverage, evenness and cycle time.
3. Learn from one ring and use it on the next. Keep the strategies that worked and test whether the robot plans faster and better on ring designs it hasn't seen.

Through all of this I'd test on slightly imperfect rings, because the gap between the CAD and the real casting is what breaks first.

---

The main project is in the top folder (`production.py` is the final run), the extra experiments are in `experiments/`, and the key pictures are in `results/`. [docs/DETAILS.md](docs/DETAILS.md) has the full numbers, every experiment, the file map and how to run everything.

