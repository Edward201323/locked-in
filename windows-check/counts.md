# Counts of what goes wrong in random heaps

All numbers are per 10,000 heaps. Few events lie behind the small ones: 10 per 10,000 in 4,000 heaps is 4 heaps.

## The change that was built, 27 December
What a step does more, and only where it is needed: it looks up to four times for what touches where something spins fast, it works out up to 16 times what squeezes a light thing under a heavy one, and its last check also finds what was not near when it began. The same 4,000 scattered heaps of each kind (`heaps --look`), before and after:

| Fault | alike before | after | mixed before | after |
|---|---|---|---|---|
| over 5 mm deep for a moment | 920 | 32 | 3635 | 208 |
| over 10 % of its size deep | 1215 | 30 | 3820 | 400 |
| stuck at the end, over 2 x the allowed depth | 12 | 10 | 138 | 78 |
| sticks through a wall at the end | 0 | 0 | 8 | 2 |
| sticks through a wall for a moment | 165 | 18 | 552 | 22 |
| the middle of a thing passed a wall of a cup or bin | 2 | 0 | 2 | 0 |
| wobbles for ever | 105 | 115 | 198 | 208 |
| gained over 1 % energy | 0 | 0 | 32 | 0 |
| centre below the floor | 0 | 0 | 192 | 5 |
| ms over 5 mm deep: middle, 90 %, most | 17, 54, 229 | 17, 38, 71 | 71, 300, 2350 | 38, 133, 346 |

No fault comes more often beyond chance: for the wobbles p = 0.7 (alike) and 0.8 (mixed), counting only the heaps in which the two differ.

**Walls.** "Through" here means in on one side of a wall and out on the opposite one, near the middle of the wall. One heap of 8,000 ends so after the change, 422228809809809 mixed: two bins hit each other at 3.4 m/s, 0.45 s after the start, and stay in each other. It ends so before the change too. Started 200 times with every thing moved by up to 1 mm, it ends so 88 times before and 47 times after.

**Wobbles.** Nearly always a cup that leans on something and rocks on its round rim. Watched for 10 s after a minute, in mixed heaps, before and after: a corner goes 13 and 12 mm (middle of all such heaps), 83 and 73 mm (90 %), at up to 0.10 and 0.11 m/s (middle). One sees that. The change neither causes nor cures it.

**What is left: a light thing under one that is hundreds of times as heavy.** Two heaps, 342868508938759 and 459600699747451 mixed, go below the floor in all of 200 slightly moved starts, and did so in 52 and 23 of them before. In the first a ball of 41 g lies under a metal ball of 24 kg. It comes out again within 0.4 s. In the second a ball of 0.3 g stays under a metal cup of 360 g for good. Before, it mostly got out.

A 5 cm plastic thing on the floor and a box that falls on it from 0.1, 0.3 or 1 m, the deepest of the three:

| The box is so many times as heavy | 17 | 58 | 138 | 193 | 342 | 653 | 1,548 |
|---|---|---|---|---|---|---|---|
| mm before | 8.3 | 50 | 49 | 49 | 49 | 37 | 50 |
| mm after | 1.5 | 4.0 | 6.6 | 9.1 | 23 | 36 | 44 |

## Time
On this laptop, one core, nothing else running, five runs, middle (least to most). ms for the slowest 1/60 s of each of 120 heaps of each kind, first 3 s:

| | alike before | after | mixed before | after |
|---|---|---|---|---|
| middle heap | 0.81 (0.81 to 0.82) | 1.42 (1.40 to 1.45) | 0.94 (0.93 to 0.94) | 1.55 (1.54 to 1.57) |
| 90 of 100 | 2.12 (2.08 to 2.15) | 4.50 (4.46 to 4.58) | 2.19 (2.17 to 2.19) | 4.76 (4.72 to 4.84) |
| slowest heap | 6.45 (6.43 to 6.61) | 8.73 (8.61 to 8.79) | 4.24 (4.16 to 4.27) | 9.55 (9.25 to 9.83) |
| all steps together | 1 | 1.22 | 1 | 1.19 |

A calm scene of 48 things, all awake, takes 0.645 ms before and 0.654 after, 1.4 % more (middle of 60 runs each; 0.633 to 0.671 and 0.639 to 0.669). It ends the same to the last bit.

`physics_tests --timing`, the slowest 1/60 s in ms. The limit is 2. Lines that changed by more than 0.1 or are over the limit:

| | before | after |
|---|---|---|
| heap of 1 cm shapes | **2.33** | **4.07** |
| heap of 4 cm shapes | 1.74 | **3.00** |
| heap of 20 cm shapes | 1.55 | **3.01** |
| heap of 100 cm shapes | 1.63 | **2.79** |
| arm sweeps a cup of ten balls away | 1.02 | 1.46 |
| arm presses on a cup of ten balls | 1.00 | 1.35 |
| three arms, inside each other at first | **14.5** | **14.2** |
| the demo on top of another arm | **2.24** | **2.26** |
| arms fall over onto things that open | **2.54** | **2.53** |
| arms sweep those about | **2.03** | **2.02** |

# The faster physics, 27 December
The same 4,000 heaps of each kind. "Before" is the change to hard hits above, per 10,000 heaps:

| Fault | alike before | after | mixed before | after |
|---|---|---|---|---|
| over 5 mm deep for a moment | 32 | 38 | 208 | 205 |
| over 10 % of its size deep | 30 | 30 | 400 | 405 |
| stuck at the end, over 2 x the allowed depth | 10 | 12 | 78 | 90 |
| sticks through a wall at the end | 0 | 0 | 2 | 2 |
| sticks through a wall for a moment | 18 | 22 | 22 | 22 |
| the middle of a thing passed a wall of a cup or bin | 0 | 0 | 0 | 0 |
| wobbles for ever | 115 | 110 | 208 | 218 |
| gained over 1 % energy | 0 | 0 | 0 | 0 |
| centre below the floor | 0 | 0 | 5 | 5 |
| ms over 5 mm deep: middle, 90 %, most | 17, 38, 71 | 21, 46, 83 | 38, 133, 346 | 38, 125, 346 |

For the wobbles p = 0.90 (alike) and 0.75 (mixed), counting only the heaps in which the two differ.

**Time**, one core, nothing else running, five runs of each version in turn, middle (least to most), in ms. "Old" is the version before the change to hard hits:

| | old | now |
|---|---|---|
| 1 cm heap of `--timing` | 2.376 | 2.324 (2.284 to 2.346) |
| 4 cm heap | 1.699 | 1.703 (1.680 to 1.736) |
| 20 cm heap | 1.540 | 1.768 (1.756 to 1.837) |
| 100 cm heap | 1.624 | 1.322 (1.309 to 1.347) |
| the default world "Big heap", slowest 1/60 s | 4.774 | 4.724 (4.591 to 4.950) |
| 120 alike heaps, middle heap | 0.816 | 0.837 (0.827 to 0.847) |
| the same, 90 of 100 | 2.261 | 2.331 (2.311 to 2.395) |
| 120 mixed heaps, middle heap | 0.941 | 0.987 (0.982 to 0.992) |
| the same, 90 of 100 | 2.211 | 2.495 (2.476 to 2.609) |
| calm scene of 48 things | 0.642 | 0.604 (0.598 to 0.610) |
| arm presses on a cup of ten balls | 1.003 | 1.375 (1.372 to 1.378) |
| the demo on top of another arm | **2.254** | 1.504 (1.494 to 1.510) |
| three arms, inside each other at first | **14.5** | **14.0** |
| arms fall over onto things that open | **2.51** | **2.41** |

The limit of `--timing` is 2, which this laptop misses in the bold lines, before and after. The 1 cm heap is a matter of luck to some degree: with gravity changed by a hair it takes 2.15 to 2.89 now and 2.29 to 2.82 in the old version, 2.43 and 2.47 on average. Over 60 other random starts it takes about a fifth longer than the old version, and the change to hard hits took two thirds longer.

# Heaps that come to rest, 27 December
"Before" is `64c80aa`, "after" is `e20d7ba`. All counts here are of the number of heaps named, not per 10,000.

**Two causes.** Only balls and the round side of cylinders resisted turning. What stood on two edges or corners rocked or spun for minutes and kept its whole heap awake. And where a flat side touched something, only the corners over that side counted. A cylinder that leaned over an edge, its lowest point beside it, sank in.

**Awake inside the box.** 30 things in a box. Those that fell out of the overfull box and roll about on the floor are counted apart:

| Heap | after | before | after the cure |
|---|---|---|---|
| that of the test, 1 m, 2,000 starts moved by a hair | 12 s | 42 | 11 |
| | 20 s | 20 | 3 |
| | 50 s | 12 | 1 |
| 7,500 others, 1 m | 12 s | 243 | 98 |
| | 20 s | 119 | 21 |
| | 50 s | 79 | 11 |
| 3,000 others, 1 / 4 / 20 cm | 6.6 / 7.2 / 8.7 s | 19 / 21 / 43 | 4 / 5 / 10 |

Of the 7,500, 276 more were awake after 12 s before, and 263 are now, only because of what rolls outside. What is left is mostly a ball or a cylinder that fell late and really rolls. 11 of 7,500 never stop: something in them shivers on the spot at 1 to 4 mm/s, where 3 mm/s counts as still. The limit for "still" was not touched.

**Depth at rest**, 600 heaps of each size, heaps with something deeper than allowed: 1 and 4 cm 0 before and after, 20 cm 2 and 0, 30 cm 8 and 0, 1 m 40 and 0. The deepest was 19 times the allowed depth before, and is 0.90 of it now.

**The 4,000 scattered heaps of each kind:**

| Fault | alike before | after | mixed before | after |
|---|---|---|---|---|
| over 5 mm deep for a moment | 15 | 11 | 82 | 79 |
| stuck at the end, over 2 x the allowed depth | 5 | 1 | 36 | 29 |
| sticks through a wall at the end | 0 | 0 | 1 | 1 |
| sticks through a wall for a moment | 9 | 2 | 10 | 9 |
| awake at the end | 95 | 77 | 211 | 170 |
| gained over 1 % energy | 0 | 0 | 0 | 1 |

The one that gains energy is heap 1042635547403107 mixed, in which two bins get caught in each other. Started 400 times with every thing moved by up to 1 mm, it does so 19 times before and 19 times after. So it is not from the cure.

Sticks and rods get out of a closed box as often as before, within chance.

**Time**, one core, nothing else running, in ms:

| | limit | before | after |
|---|---|---|---|
| calm scene of 48 things | 0.645 | 0.603 | 0.604 |
| the default world "Big heap", slowest 1/60 s | 5.6 | | 4.98 |
| 120 alike heaps, middle and 90 of 100 | 0.97, 2.54 | | 0.80, 2.25 |
| 120 mixed heaps, middle and 90 of 100 | 1.13, 2.63 | | 1.03, 2.50 |
| 1 cm heap of `--timing` | 2.34 | 2.47 | **2.80** |
| the same, 40 starts with gravity changed by a hair, on average | | 2.41 | 2.50 |
| 40 other heaps of 1 cm, on average | | 2.52 | 2.51 |

So the 1 cm heap of `--timing` **misses its limit**. That one heap got 0.09 ms slower (give or take 0.03), and its exact start is one of the slow ones. Other heaps did not (-0.01, give or take 0.04), and all steps together take as long as before.

# Counts from before the change

These helped to choose it. "Finer" stands for a copy of the simulator that cuts the step of the whole world (`finer_steps.py`, which no longer fits the physics; it is in git up to `8ba3e04`), not for what was built.

**Correction, 27 December, 05:35: the rows "a wall sticks out through another" below are wrong.** They mostly counted edges that lie less than 1 mm too deep across a rim. Every counted heap was replayed with a stricter measure: in on one side of a wall and out on the opposite one. It finds the known stuck cases (all 135 of 05, 18 of 22 of 06) and flags none of the others. What is left:

| Choice | alike | mixed |
|---|---|---|
| 240 | 5 of 10,000 heaps | 3 of 4,000 |
| finer where needed, up to 4 | 2 of 4,000 | 4 of 4,000 |
| the same, up to 2 | 1 of 4,000 | to do |

That is far too few to compare the choices.

## What was counted
`heaps --look FIRST COUNT THREADS KIND`, always FIRST = 1. The seeds are scattered, so number k is seed `scatteredSeed(k)` in `random_heap.cpp`, and every choice gets the same heaps.

| Choice | Environment | alike | mixed |
|---|---|---|---|
| 240 (as the simulator is) | FINER=1 | done, 1 to 10000 | done, 1 to 4000 |
| finer where needed, up to 4 | FINER=redo | done, 1 to 4000 | done, 1 to 4000 |
| the same, up to 2 | FINER=redo FINER_MOST=2 | done, 1 to 4000 | cut off after 481 heaps |

The program is `heaps.cpp` built with the copy that `finer_steps.py FOLDER` makes. The raw lines are only on the Windows laptop, in `tools/out/L_*.tsv`. `rates.py` makes these tables.

## Things that start at rest, one material in each heap, 240 steps
| Fault | Plastic | Wood | Metal | Rubber | Ice |
|---|---|---|---|---|---|
| heaps counted | 1374 | 1398 | 1464 | 1410 | 1422 |
| over 5 mm deep for a moment | 1230 | 722 | 546 | 184 | 2911 |
| over 10 % of its size deep | 1790 | 1280 | 1004 | 248 | 3242 |
| a wall sticks out through another, over 2 mm | 197 | 215 | 123 | 121 | 28 |
| stuck at the end, over 2 x the allowed depth | 36 | 21 | 14 | 7 | 14 |
| wobbles for ever | 160 | 193 | 164 | 99 | 49 |
| gained over 1 % energy | 0 | 0 | 0 | 0 | 7 |
| centre below the floor | 0 | 0 | 0 | 0 | 0 |
| ms over 5 mm deep: middle, 90 %, most | 29, 71, 388 | 17, 58, 200 | 17, 62, 329 | 12, 33, 62 | 17, 54, 404 |
| mm that stick out: middle, most | 18, 57 | 18, 115 | 19, 66 | 18, 45 | 20, 61 |

"At rest" means let go in the air without speed, the lowest about half a cell above the floor and others above it. A part that is placed on a table falls less far, so a user should see these less often.

## Things that start with a speed and a spin
| Fault | Plastic | Wood | Metal | Rubber | Ice |
|---|---|---|---|---|---|
| heaps counted | 612 | 588 | 584 | 563 | 585 |
| over 5 mm deep for a moment | 163 | 255 | 171 | 89 | 855 |
| a wall sticks out through another, over 2 mm | 163 | 136 | 68 | 231 | 17 |
| wobbles for ever | 49 | 34 | 103 | 36 | 17 |

## The choices of step, the same 4,000 heaps each
| Fault | alike: 240 | up to 4 | up to 2 | mixed: 240 | up to 4 |
|---|---|---|---|---|---|
| over 5 mm deep for a moment | 920 | 28 | 180 | 3635 | 1455 |
| over 10 % of its size deep | 1215 | 48 | 270 | 3820 | 1805 |
| **a wall sticks out through another, over 2 mm** | **142** | **112** | **128** | **130** | **168** |
| stuck at the end, over 2 x the allowed depth | 12 | 8 | 10 | 138 | 118 |
| wobbles for ever | 105 | 78 | 78 | 198 | 138 |
| gained over 1 % energy | 0 | 0 | 0 | 32 | 20 |
| centre below the floor | 0 | 0 | 0 | 192 | 55 |

**Finer steps where something spins fast do not cure the walls.** 142 to 112 is 57 heaps against 45, and 130 to 168 is 52 against 67. That may be chance both ways. In the two shrunk cases 05 and 06 finer steps did nearly cure it, but those were picked because the fault was there.

## Cost on one core next to 240, 60 scattered heaps of each kind, first 3 s
| Choice | all together, alike / mixed | slowest 1/60 s of each heap: middle, 90 %, most, alike | mixed |
|---|---|---|---|
| 480 everywhere | 1.99 / 1.82 | 1.56, 2.11, 3.22 | 1.52, 2.13, 4.43 |
| 960 everywhere | 3.83 / 3.50 | 3.14, 5.41, 9.25 | 2.70, 3.62, 5.32 |
| where needed, up to 4, nothing taken back | 1.61 / 1.83 | 2.09, 3.10, 6.12 | 2.13, 2.92, 4.82 |
| where needed, up to 4 | 1.79 / 2.13 | 2.33, 3.52, 6.23 | 2.67, 3.75, 5.76 |
| where needed, up to 2 | 1.52 / 1.54 | 1.51, 2.08, 3.77 | 1.58, 2.47, 4.75 |
| up to 4, with the wall rule | 2.45 / 2.75 | 2.71, 3.95, 6.54 | 2.60, 3.53, 5.79 |
| up to 8, with the wall rule | 3.18 / 3.36 | 4.40, 6.75, 15.07 | 4.18, 6.14, 9.83 |

In ms on this laptop, 13 heaps of each kind with up to 14 things, middle and slowest: 240 takes 1.31 and 3.74 alike, 1.09 and 3.91 mixed. Up to 4 takes 2.41 and 5.28, 1.89 and 6.90.

## Bad runs 05 and 06, 600 starts each, every thing moved by up to 2 mm and turned by up to 1 degree
| Choice | 05 stuck | 06 stuck |
|---|---|---|
| 240 | 135 | 22 |
| 480 everywhere | 34 | 4 |
| 960 everywhere | 2 | 1 |
| where needed, up to 4 | 0 | 1 |
| where needed, up to 2 | 45 | 4 |
| up to 4, with the wall rule | 0 | 1 |
| up to 8, with the wall rule | 0 | 0 |
