# The simulator's physics, checked on a Windows laptop

Checked: main at `a7627ae`. Compared with MuJoCo 4.2.0 and with formulas. Then the physics was changed so that things that fall hard onto each other no longer sink into each other. What that brought is in `counts.md`. Parts 1 to 3 below are from before it.

## In short
- All 95 physics tests pass on Windows.
- In the plain scenes the simulator is right. Its numbers are within 5 % of the formulas, and mostly far closer.
- The torques that hold the arm are the same in the simulator, in MuJoCo and in `arm_torques.py`, to 0.000001 N m.
- MuJoCo and a hand calculation agree on when the loose arm tips, to 0.28 degrees.
- **Fast falls in random heaps go wrong.** Things sink into each other by up to several centimetres for a moment. A few stay stuck in each other, and a few wobble for ever. Thin walls of cups and bins sometimes go right through each other and stay so.
- **Since the change** that is mostly gone: heaps with two things over 5 mm in each other went from 920 to 32 per 10,000 (alike) and from 3635 to 208 (mixed). What stays: cups that wobble for ever, and light things pressed into the floor by ones hundreds of times as heavy.

- **The faster physics** takes the time back that this cost: the slowest moments of 240 random heaps take about half as long as before it, and no fault comes more often. See the state below.

## State on 27 December 2026
Local branch `windows-rest`, on top of `64c80aa`: heaps come to rest, and things that lean over an edge no longer sink in. Two commits with tests and two with physics. They have not been on a Mac.

**Passed on this laptop:** all 29 groups of `physics_tests`; both marks with and without `looked-at`; the counts in `counts.md`, "Heaps that come to rest".

**Missed:** the 1 cm heap of `--timing` takes 2.80 ms, where 2.34 is allowed. The other three limits hold.

**Not run:** `simulator_tests` (`touches` too), `pathtracer_tests`, the Python suites, the build with Apple's clang, and the speed on a Mac. They need the Mac's own headers, window or graphics.

**What moves differently:** all in which something stands on an edge or a corner, or leans over one. `--mark` is 10084638452081876631 here and `--mark hinges` 10070200227035428467. The second one changes too, as in 2 % of all positions the lowest corner of a piece of the arm did not count. Of the 17 runs of the real arm 15 are the same in every digit. In the other two a joint is off from before by at most 0.14 and 0.19 degrees.

## Still to do: odd starts and what else is known to go wrong
Nothing of this is begun. In this order:
1. **Thin sticks and rods get out of a closed box.** Four of one shape in a box of 6 cm inside, for half a second, bounce 1. Of 1,000, before the change to hard hits / after it / now:

   | Speed | stick 2 x 2 x 14 mm | rod 3 x 14 mm |
   |---|---|---|
   | 1 m/s | 0 / 1 / 1 | 390 / 0 / 0 |
   | 2 m/s | 0 / 0 / 0 | 704 / 0 / 0 |
   | 5 m/s | 19 / 16 / 16 | 809 / 141 / 161 |
   | 10 m/s | 113 / 130 / 118 | 828 / 442 / 490 |
   | 20 m/s, slow spin | 132 / 396 / 380 | 812 / 600 / 625 |
   | 20 m/s, 500 radians/s | 185 / 382 / 396 | 834 / 594 / 645 |

   So for sticks at 20 m/s **the change to hard hits made it worse**. The faster physics did not. Things of 1 cm, balls of 4 mm and flat things of 2 mm stay in (at most 2 of 1,000 get out), which `physics_tests fast` checks.
2. **A lid that swings shut on a loose thing. Unproven.** A test said that the thing goes through in 336 of 1,200 with the lid's edge at 5 m/s and in about 1,020 at 20 m/s, as often before the faster physics. Nobody has looked yet whether that test judges rightly, so it is not in the tree.
3. An arm that begins inside a box is thrown in 1 to 2 of 60 random scenes.
4. An arm that begins pressed into the table moves too fast at first.
5. Two mixed heaps, 342868508938759 and 459600699747451, where a light ball goes below the floor under something several hundred times as heavy.
6. Last: long planks in one row that hit hard gain a little energy in 9 of 200 tries, 0.067 J at most. If the cure slows every scene by more than 2 %, leave it.

**A known weak point, left as it is:** about 1 heap of 1 m things in 700 never comes to rest (11 of 7,500 others and 1 of the 2,000 starts of the test's heap are awake after 50 s). Something in it shivers on the spot at 1 to 4 mm/s, and 3 mm/s counts as still. Before the cure it was 79 and 12.

## 1. The tests on Windows
95 tests in 21 groups, 0 failed. `--mark` is 3164999402083346149 here, the same in two runs. It need not be the Mac's number, as the two computers round the last digit differently.

`src/normalstore.cpp` does not build on Windows. It only serves the graphics, so `no_normal_store.cpp` stands in for it.

## 2. The same scenes in both simulators
Friction is the same on both things that touch, as MuJoCo and the simulator combine two frictions differently.

| Scene | Simulator | MuJoCo | Formula |
|---|---|---|---|
| Slope where a box starts to slide, friction 0.2 | 11.34° | 11.33° | 11.31° |
| the same, friction 0.4 | 21.83° | 21.82° | 21.80° |
| the same, friction 0.7 | 35.02° | 35.02° | 34.99° |
| Speed after 1 s on a 30° slope, friction 0.4 | 1.507 m/s | 1.520 | 1.507 |
| Slope where a 50 x 50 x 150 mm box tips | 18.38° | 18.41° | 18.43° |
| the same, cylinder | 17.99° | 18.40° | 18.43° |
| Lean from which the box falls over | 18.44° | 18.44° | 18.43° |
| the same, cylinder | 18.44° | 18.44° | 18.43° |
| Height of a push that tips the box, friction 0.4 | 61.7 mm | 62.5 | 62.5 |
| the same, friction 0.25 | 97.2 mm | 97.2 | 100 |
| Height of a push that tips the cylinder, friction 0.4 | 61.7 mm | 61.2 | 62.5 |
| the same, friction 0.25 | 97.5 mm | 97.2 | 100 |
| Way a ball rolls from 0.2 m/s | 285.3 mm | 285.4 | 285.4 |
| Ball thrown flat at 1 m/s, after 0.05 s | 0.804 m/s | 0.895 | 0.804 |
| the same, once it rolls | 0.714 m/s | 0.714 | 0.714 |
| Ball down a 10° slope, after 1 s | 1.217 m/s | 1.217 | 1.217 |
| Bounces from 300 mm, bounce 0.3 | 27.1, 2.44, 0.21 mm | 27.0, 2.42, 0.21 | 27.0, 2.43, 0.22 |
| the same, bounce 0.5 | 75.4, 18.8, 4.71 mm | 74.9, 19.0, 4.77 | 75.0, 18.8, 4.69 |
| the same, bounce 0.75 | 169.6, 95.4, 53.9 mm | 168.7, 95.5, 53.9 | 168.8, 94.9, 53.4 |
| Stack of five 40 mm boxes, most movement in 60 s | 0.14 mm | 0.001 mm | 0 |
| Overhang at which the top box falls off | 19.7 mm | 19.5 | 20.0 |

MuJoCo has no number for bounce. Its first bounce was set to the right height, so only its second and third say something.

### Where they differ, and which is right
- **A cylinder on a slope tips up to 0.5° too soon.** The simulator is slightly off. Turned about its own axis, and at sizes from 20 to 300 mm, it tips between 17.9° and 18.4°. The formula gives 18.43° for every one. The simulator holds a round end by at most eight or nine points of its rim. More points alone (32 allowed in a copy) did not help, so the cause is not settled.
- **Thrown ball after 0.05 s.** The simulator is right: 1 - 0.4 x 9.81 x 0.05 = 0.804. In MuJoCo the first touch throws the ball up a little, and then it does not rub. With its softer standard contacts MuJoCo gives 0.803.
- **Push at friction 0.25.** Neither is wrong. The formula holds for a push that is infinitely slow. The simulator gives 97.2 mm at 20 mm/s, 99.2 at 5 mm/s and 99.97 at 1 mm/s.
- **Speed on the 30° slope.** The simulator is right. MuJoCo's friction gives way a little.
- **The stack** sinks 0.14 mm at its top in the first second, then does not move at all for 60 s.

### The arm with a fixed base
Five poses, six joints. The largest difference between any two of the simulator, MuJoCo and `arm_torques.py` is 0.000001 N m. The largest torque is 0.906 N m, at the shoulder in the first pose. `mujoco_scenes.py` prints all thirty.

### The loose arm on a table
Shoulder angle (shoulder_lift, model degrees) at which it tips. Elbow -75, wrist -5, roll 0, gripper 0. The shoulder starts at -22 and turns 1° a second. The arm weighs 685 g and its load is in the gripper. Each cell: MuJoCo / by hand / the simulator with the arm as one stiff thing.

| Base turned, direction | empty | 20 g | 50 g | 150 g |
|---|---|---|---|---|
| 0, forward | -7.59 / -7.81 / -7.86 | -8.07 / -8.30 / -8.34 | -8.66 / -8.89 / -8.93 | -9.95 / -10.20 / -10.23 |
| 0, back | -45.01 / -45.16 / -45.30 | -43.32 / -43.46 / -43.59 | -41.28 / -41.42 / -41.53 | -36.93 / -37.09 / -37.17 |
| 90, forward | -0.05 / -0.31 / -0.48 | -0.91 / -1.16 / -1.33 | -1.96 / -2.21 / -2.37 | -4.26 / -4.50 / -4.65 |
| 90, back | -44.49 / -44.34 / -44.15 | -42.69 / -42.56 / -42.38 | -40.54 / -40.41 / -40.24 | -35.94 / -35.88 / -35.73 |
| -35, forward | -4.18 / -4.45 / -4.42 | -4.87 / -5.14 / -5.12 | -5.72 / -6.00 / -5.98 | -7.59 / -7.86 / -7.85 |
| -35, back | -50.46 / -50.72 / -50.86 | -48.39 / -48.62 / -48.75 | -45.91 / -46.13 / -46.25 | -40.71 / -40.93 / -41.00 |

- By hand: the arm tips when its centre of mass passes the edge of the base's outline.
- The arm in MuJoCo moves, and that makes up most of its gap to the hand numbers. At a quarter of the speed it tips at -7.78 instead of -7.59, and by hand it is -7.81.
- Stretched out fully, the centre of mass is about 127 mm beyond the front edge. It always tips.
- With motors as soft as the simulator's (`mujoco_soft_arm.py`) MuJoCo tips up to 1.35° earlier going back, for example at -34.99 instead of -35.94 (turned 90, back, 150 g). The Mac reports -34.74 for its loose arm there, and at most 0.63° between the two over 18 cases.
- **The third number is not the loose arm of the Mac's branch.** Main cannot hang hinges on a loose body yet, so there the arm is frozen in each pose and set down.

## 3. Random heaps
5 to 35 boxes, balls, cylinders, cups and bins fall on a floor, half of the time between walls. "Alike": sizes near each other and one material. "Mixed": sizes from 5 to 120 mm and all materials, which goes beyond the promise that a thing may stand on one a tenth as heavy.

First sweep, 20,000 heaps of each kind, seeds 1 to 20000 (`heaps --run`):

| Fault | alike | mixed |
|---|---|---|
| Not a number, or lost | 0 | 0 |
| Centre below the floor for a moment | 0 | 326 |
| Over 10 mm in each other while moving | 74 | 1485 |
| At the end deeper than allowed | 647 | 819 |
| At the end over 3 times deeper than allowed | 18 | 113 |
| Gained over 1 % of the starting energy | 3 | 85 |
| Never at rest, and it is a cup, bin or box | 194 | 342 |

Seeds next to each other give heaps of nearly the same number of things, which was noticed late. The 20,000 together cover all sizes. Later runs use scattered seeds. How often each fault comes by material, and for things that start at rest, is in `counts.md`.

"Allowed" is what the simulator's own tests allow: 1 mm, or a tenth of the smallest side if that is less. These counts look four times a second. Depths that last less than that are often missed, so the true number of deep moments is higher.

### What goes wrong
1. **Deep for a moment.** Two things are enough. In bad run 01 an ice box falls on an ice ball that lies on the floor, and they are 10.8 mm in each other. In 02 it is two cylinders and 12.9 mm. After the hit the falling thing spins fast, and in one step it turns further in than the contact expected. Plain upright drops of the same sizes from up to 1.6 m are fine.
2. **Stuck for good.** Mostly thin walls. The measured depth is 1.25 mm, the middle of a 2.5 mm wall. But the wall of one goes right through the other's and sticks out, by up to 115 mm in nudged starts of 05. A user sees that. In 04 a bin and a box stay 17 mm in each other.
3. **Never at rest.** A cup or a box that leans on others wobbles for ever at a few cm/s. Balls that still roll after a minute are fine: they slow down steadily, as rolling resistance says.
4. **Gains energy.** Rare. In 07 a bin that is squeezed deep is thrown up.
5. **Pressed through the floor.** Only in mixed heaps. A small light ball under heavy things goes in past its middle for about 0.1 s, then comes back. None was lost.

### A likely cause of the deep moments
The step is too long for fast spins. This was tried in a copy, not in the simulator:

| Bad run | 240 steps a second | 960 steps a second |
|---|---|---|
| 01, 02, 03: deepest | 10.8, 12.9, 21.5 mm | 2.7, 1.1, 0.2 mm |
| 04, 05, 06: depth at the end | 17.0, 1.25, 1.23 mm | 0.26, 0.003, 0.004 mm |
| 07: energy gained | 1.04 J | none |
| 08, 09: at rest | never | after 10 s, 32 s |
| 10: deepest | 7.0 mm | 4.2 mm |

These ten were picked because they go wrong, so any change may seem to cure them. The counts over 4,000 heaps say more (`counts.md`).

Letting things out of each other ten times as fast (`kFastestWayOut` 2 instead of 0.2) hardly helped.

### The ten bad runs
The Mac replayed them and reports that they go wrong there too. 04 gets free there after 1.6 s.

In `bad/`, each as few things as still show the fault, and as the whole heap (`-whole`). The number at the end of the name is the starting number (seed). The Mac may round differently, so load the file rather than the seed.

| File | Fault | Deepest in 5 s since the change |
|---|---|---|
| `01-deep-alike-4261` | 2 things, 10.8 mm in each other; 49 mm in the whole heap | 3.4 mm, into the floor; 19 mm in the whole heap |
| `02-deep-alike-2643` | 2 things, 12.9 mm | 1.3 mm |
| `03-deep-alike-6263` | 6 things, 21.5 mm | 0.2 mm |
| `04-stuck-mixed-863` | 4 things, 17 mm at the end | 4.5 mm for 8 ms; 0.7 mm at the end |
| `05-stuck-alike-10344` | 3 things, 1.25 mm at the end | 0.7 mm, no longer stuck |
| `06-stuck-alike-189` | 4 things, 1.23 mm at the end | 0.4 mm, no longer stuck |
| `07-energy-alike-1732` | 10 things, one gains 1.04 J | 2.7 mm, no energy gained |
| `08-restless-alike-4097` | 5 things, never at rest | 0.2 mm, still never at rest |
| `09-restless-alike-488` | 6 things, never at rest | 0.5 mm, at rest after 14 s |
| `10-squeezed-mixed-175` | 3 things, 7 mm into the floor | 1.3 mm |

These were picked to show each kind of fault, so they are not strictly the ten largest numbers.

    heaps --detail bad/01-deep-alike-4261.txt      # every step: how deep, when, how long
    heaps --replay bad/08-restless-alike-4097.txt  # one line: at rest after how long, energy, depth at the end

`heap_scene.h` reads these files into the simulator's own `World`.

## What was not checked
- The window, the graphics, and how fast the physics runs. They need the Mac.
- A real arm. None was connected, and `--live` was never used.
- The random heaps in MuJoCo. They were judged by shape, energy and rest alone.

## Run it again
    cmake -S windows-check -B build -G Ninja -DTINYXML2=path/to/tinyxml2
    cmake --build build
    build/heaps --run 1 20000 12 alike > heaps.tsv && python windows-check/rank.py heaps.tsv
    python windows-check/mujoco_scenes.py build/scenes
    python windows-check/mujoco_arm.py
