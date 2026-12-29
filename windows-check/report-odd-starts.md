# Odd starts (branch `odd-starts`, from e199bd9)

Thin things stay in a closed box, a lid stops at what lies in its way, and an arm that begins inside something comes out calmly. All numbers are from the MSI laptop, as main -> now over the same starts (`odd_starts.cpp`).

**Commits.** af94ad5 thin things; a840b9c arms; 3691d64 lid; 2558964 and 6692286 speed; 7293863 grip; 65962d9 a quicker start.

| Went wrong | main -> now |
|---|---|
| Out of a closed box, of 4,000, at 1 / 5 / 20 m/s | sticks 1 / 78 / 1460, rods 0 / 669 / 2515, needles 1 / 53 / 1895, strips 0 / 352 / 3307, discs 0 / 0 / 3 -> all 0. Plates, cubes, drums and balls: 0 in both |
| Arm thrown (over 0.5 m/s), of 1,000: anchored, inside a loose / a still box | 456 -> 5 / 708 -> 0 |
| the same, loose arm | 638 -> 35 / 701 -> 54 |
| Pressed into the table / a slab, anchored | 3 -> 0 / 7 -> 0 |
| Three arms inside each other, anchored / loose | 2 -> 0 / 0 -> 0 |
| Through a lid, of 2,000, at 1 / 5 / 10 / 20 m/s | box fixed 0 / 38 / 65 / 130 -> 0 / 0 / 0 / 1, box loose 0 / 2 / 3 / 35 -> 0 / 1 / 0 / 0 |
| Not held, of 400, blocks 0 to 8 mm inside the jaw (0, 1, 1.5, 2, 2.5, 3, 4, 5, 6, 8) | 31 up to 5 mm, then 32, 38; the same in both. In both fingers 31 or 32 up to 5 mm, then 35, 41; the same in both |

- **Loose arms** also topple by their own weight. Beyond what falling gives, 341 -> 7 are thrown out of a loose box and 398 -> 6 out of a still one. After 1.5 s, 635 of 1,000 (main 69) are still inside the still box, and pass through it slowly; with an anchored arm 534 (main 204).
- **Not better:** boxes less than 2 mm inside an arm are pushed out as in main, 2 -> 2 (anchored) and 14 -> 14 (loose).
- **The box itself** goes faster than 0.5 m/s in 369 -> 26 (anchored arm) and 230 -> 2 (loose arm) of 1,000. The start allows it 1.1 m/s for up to three steps: with 0.5 that is 1 and 0, but the gripper loses up to 19 more of 400 blocks.
- **`loosetable`:** by its fastest corner 83 -> 83, by energy beyond falling 0 -> 0 of 1,000. I changed to energy because such an arm comes out slowly and then topples, so its corner is fast from falling. `looseslab`: 89 -> 84 by corners, 1 -> 0 by energy.
- **Tests:** all 31 groups pass. New: thin things in "fast", "began inside", "lid on things", which all fail on main, and "held from inside", which fails on 2558964.
- **Heaps:** 1,500 alike and 1,500 mixed, per 10,000: over 5 mm deep 20 -> 20 and 213 -> 240, stuck at the end 13 -> 7 and 100 -> 107, never at rest 27 -> 27 and 193 -> 173, more energy 0 in all. In 4,000 other mixed ones, counted before the last two commits: 238 -> 232, 62 -> 72, 110 -> 95, 0.
- **Speed:** `--timing`, the slowest 1/60 s in ms, five runs of each: heaps of 1 cm 2.74 -> 2.17, 4 cm 1.82 -> 1.79, 20 cm 1.91 -> 1.51, 1 m 1.43 -> 1.40; three arms inside each other 14.44 -> 14.42; the other rows with arms -3.1 to +0.9 %. Dearer: sweeps into rows of boxes 0.57 -> 0.58, a cup of balls swept away 1.03 -> 1.11 or pressed 1.24 -> 1.62, and 99 of 100 of the 1 m heap 1.13 -> 1.34. There things move differently since the energy limit, so I measured more such scenes: 20 cups -2.2 and -2.7 %, 24 heaps of 1 m things +0.5 %, 24 of 20 cm -0.7 %, 150 mixed heaps 0.0 % (+0.6 on average), 60 alike +2.0 % (+0.8 on average).
- **Start with something over 2 mm inside an arm** (main 0.1 ms): 1 arm, 1 box, 60 things beside it 6.9 ms, at most 8.5; 3 arms with 3 boxes each 72, at most 112; 5 arms with 5 boxes each 424, at most 499. `--timing` checks the first against 17 ms.
- **Marks:** `--mark` 10084638452081876631 -> 16671686013180990042, `--mark hinges` 10070200227035428467 -> 11480642419223036220. af94ad5 changes both, only by its energy limit: things that bounce in several places at once no longer gain energy. In the hinge scene an arm tumbles into six loose cubes, and there it acts 22 times. 2558964 adds the energy in another order, which changes the last digits of `--mark` here, and probably of `--mark hinges` on the Mac. No other commit changes either.
- **Not checked here:** `simulator_tests`, the program, Apple's clang, speed on a Mac.
