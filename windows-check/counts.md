# Counts so far, and where to go on

Unfinished: the laptop restarted at 04:28 on 27 December 2026 in the middle of a run. All numbers are per 10,000 heaps. Few events lie behind the small ones: 10 per 10,000 in 4,000 heaps is 4 heaps.

**Correction, 27 December, 05:35: the rows "a wall sticks out through another" below are wrong.** They mostly counted edges that lie less than 1 mm too deep across a rim. Every counted heap was replayed with a stricter measure: in on one side of a wall and out on the opposite one. It finds the known stuck cases (all 135 of 05, 18 of 22 of 06) and flags none of the others. What is left:

| Choice | alike | mixed |
|---|---|---|
| 240 | 5 of 10,000 heaps | 3 of 4,000 |
| finer where needed, up to 4 | 2 of 4,000 | 4 of 4,000 |
| the same, up to 2 | 1 of 4,000 | to do |

That is far too few to compare the choices. 20,000 short heaps for each choice (`heaps --fall`) are running.

## What is done
`heaps --look FIRST COUNT THREADS KIND`, always FIRST = 1. The seeds are scattered, so number k is seed `scattered(k)` in `heaps.cpp`, and every choice gets the same heaps.

| Choice | Environment | alike | mixed |
|---|---|---|---|
| 240 (as the simulator is) | FINER=1 | done, 1 to 10000 | done, 1 to 4000 |
| finer where needed, up to 4 | FINER=redo | done, 1 to 4000 | done, 1 to 4000 |
| the same, up to 2 | FINER=redo FINER_MOST=2 | done, 1 to 4000 | cut off after 481 heaps, do again |
| up to 4, with the wall rule | FINER=redo FINER_WALLS=0.5 | to do | to do |
| up to 8, with the wall rule | FINER=redo FINER_WALLS=0.5 FINER_MOST=8 | to do | to do |
| 960 everywhere | FINER=4 | to do | to do |
| 480 everywhere | FINER=2 | to do | to do |
| finer where needed, nothing taken back | FINER=needed | to do | to do |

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

To check first after the restart: replay some heaps where a wall sticks out, to see that this measure is right. It has only been seen at work in 05 and 06.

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

## Not tried
- Cutting only the few things that spin fastest. The copy cuts the step of the whole world.
- Anything with the arm in it.
