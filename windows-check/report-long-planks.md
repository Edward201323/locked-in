# Long planks (branch `long-planks`, on top of `odd-starts`)

Long planks in one row no longer jump higher than they should when they hit hard, neither loose ones side by side nor ones on hinges. All numbers are from the MSI laptop, as main -> now over the same starts.

**Commits.** 6d87ec6 merges `odd-starts`; 049b502 test for loose planks, no change of the physics; 9bddd9c rows on hinges; 2709a6a planks that sink into a bar; 2af8b22 folded rows. On a branch of its own, `long-planks-slow`: 72eb7da a plank that falls on others.

| Gained over a thousandth of the energy they had | main -> now |
|---|---|
| Loose, the test's 200 on two bars / 200 on the floor | 11 -> 0 / 7 -> 0 |
| Loose, 4,000 others on bars / 4,000 on the floor | 71 -> 1 / 37 -> 0 |
| On hinges, falling on two bars, starts 1 to 200 / 201 to 400 | 93 -> 0 / 115 -> 0 |
| On hinges, falling on the floor, starts 1 to 200 / 201 to 400 | 91 -> 0 / 105 -> 0 |
| On hinges, all 40,000 such starts | 20,908 -> 1, which gained 0.0011 |
| On hinges, 5,000 others that hang on a post, whirl, are hit by a ball or fold up | 1,282 -> 2, at most 0.0023 |
| Sunk over half its thickness into a bar while it spins, of 2,000 | 58 -> 16 |

- **Causes.** Loose planks gained when they bounced in several places at once, which the energy limit of `odd-starts` ends. Rows on hinges had no such limit: now each row that nothing drives keeps the energy it had, less what its friction takes, and in a blow it may only lose some.
- **`odd-starts` must not go into main without 9bddd9c.** By itself it more than doubles the energy of 181 of 20,000 rows on bars (main 18, now 0), some without end, as it sets them back at the end of a step. Four such starts are in the tests.
- **Who is left out:** `Linkage::isDriven` alone decides it (a motor or a path; springs come in on the Mac). While an arm presses on a lid, a door or a drawer, directly or through other things, that thing is left alone too.
- **The price:** when a row gains more than its hinges hold, the rest comes out of its spin, but only from a millionth of its energy per part of a step on. So loose rows in free flight keep their turning momentum exactly at up to 10 rad/s, to 0.01 % in 99 of 100 at up to 50, while at up to 200 one in ten loses more than 3 % of it within 2 s, and one in a hundred more than 20 %. In main they keep it, but gain energy there in 3,537 of 4,000, some without end.
- **Tests:** all 32 groups pass, 205 tests with 52,271 checks, none loosened. New: 3 in the new group `planks` and 5 in `hinge friction`. All 8 fail in main; those for rows that burst or creep up also fail without their own cure.
- **Things on hinges:** open, slide, hinge, loose hinge, real grip and pretend hand give the same counts as in `odd-starts`. A free swing keeps its energy (0.343 % off -> 0.000) and its period is off by 0.0029 % instead of 0.0014 %.
- **Heaps:** 35 of 3,000 move differently from `odd-starts`, with no more faults (over 5 mm deep 20 -> 20 alike and 240 -> 233 mixed, per 10,000).
- **Speed:** `--timing`, the slowest 1/60 s in ms, five runs of each in turns, main -> now: heaps of 1 cm 2.77 -> 2.16, 4 cm 1.82 -> 1.78, 20 cm 1.90 -> 1.51, 1 m 1.42 -> 1.40; scenes with several arms 2 to 9 % less, one arm that sweeps into boxes or presses on them the same within 1 %. Dearer than main, all from `odd-starts`: a cup of balls pressed 1.24 -> 1.61 or swept away 1.02 -> 1.03, and 99 of 100 of the 1 m heap 1.12 -> 1.34. Against `odd-starts`, 40 full heaps of 1 cm: +0.0 +- 0.1 %. Rows on hinges take 6 to 16 % less than there, as the linkage no longer asks for new memory in each part of a step.
- **Marks:** `--mark` 16671686013180990042 and `--mark hinges` 11480642419223036220, the same as in `odd-starts` (main 10084638452081876631 and 10070200227035428467). Nothing in those scenes is a row without a motor, and no plank there falls while it spins fast.
- **Left:** a plank that falls hard on others on the floor presses them a few mm in, and they gain a little as they come out: 64 -> 54 of 2,000, at most 0.02, no jump. `long-planks-slow` makes that 3. It costs 1.5 % in the busiest moments of 40 full heaps, and 4 to 15 % in the slowest moment of the four heaps of `--timing` (1 cm 2.16 -> 2.37 ms). It also changes `--mark` to 8807537898199336035 and `--mark hinges` to 8985927878129686705. So it is not for main.
- **Not checked here:** `simulator_tests`, the program, Apple's clang, speed on a Mac.
