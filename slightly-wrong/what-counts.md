# When a move worked

Written before the first run. A limit marked "tests" is the one the project's own tests use.

| Move | Things | It worked when |
|---|---|---|
| Take | the 44 things of six default worlds, taken by Grab | the thing is lifted by more than half of the planned height, 1 s after Grab holds it (the word "lifted" of the earlier grab numbers) |
| Take and put back | those of the 44 that are boxes or cans and that Grab puts back upright when nothing is wrong | lifted, and at the end within 10 mm of the planned spot, within 5 mm of the planned height, and less than 15 degrees from upright |
| Stack | four blocks of "Pick and place", each put by Grab on the orange block, whose middle is under the hand when Grab lets go | the block ends on the orange one: within 10 mm of where it ends when nothing is wrong, within 5 mm of that height, and both less than 15 degrees from upright |
| Push at the middle | a plastic block of 4 cm, pushed 60 mm away from the arm by the shut gripper | upright (less than 15 degrees), and within 10 mm of 60 mm straight ahead of where it was meant to begin |
| Push 10 or 15 mm beside the middle | the same block | upright, moved by at least 30 mm, and within 10 mm of where it ends when nothing is wrong. The turn is reported, it does not count |
| Open a lid, a door, a drawer | those of "Open things", loose as they are there, and anchored | tests: opened by 0.75 to 1.25 of what was wanted, at the end still more than 0.75, no longer moving, and the handle within 2.5 cm of the middle between the fingertips while they pull it |
| Press a button | the usual size and force, at three spots around the arm, anchored; at one spot also loose | tests: the button is on at some moment of the press, and springs back at the end |
| Flip a switch on, and off | the usual one, at three spots, anchored | tests: at the end it is on the other side |
| Turn a knob by 90 degrees each way | the usual one, at three spots, anchored | tests: at the end it is turned within a tenth of what was wanted, plus 3 degrees |

- "Planned" and "when nothing is wrong" are the same run: the move played in the world it was made for.
- A push at the middle is held against straight ahead and not against its own run, so that a wrong push with nothing wrong shows.
- A move that does not work when nothing is wrong is named first. Its other numbers mean nothing.
- Nothing here is changed because of a result. A correction after the first run is written below with its reason.

## Changed after the first run

- The push itself, no limit: the hand first pushed straight down with the flat of its finger. That met the block's top edge over its whole width, and 10 mm beside the middle turned it by 0.2 degrees. Now it leans forward by 40 degrees and pushes with the tip of its jaw. The middle, 10 and 15 mm still mean the middle of what pushes.
- At e35b426 the bins and the big cup were no move, as Grab refused them as too wide, and the white cup slipped. Since Grab takes things by the rim, all 44 are moves. The known grab numbers are still compared over the 38 things of then.
- The push, no limit: the block stood where the unfolding hand bumped it by 18 mm, 5 s before the push. It stands 4 cm further away now, and a check holds the hand to first touching it when the push has begun.
- Button: on for at least 0.3 s in one go, as the test must see it on in two looks 0.3 s apart. Before, any moment counted.
- Push beside the middle: the 30 mm count from the moment the push begins, so that an early bump does not help.
- Switch: once over, it stays over, as in the test. Before, only the end counted.
- Lid, door, drawer: the gripper counts as shut below 0.06, the test's own number (before: 0.08), and the handle counts only up to the step at which the thing is open farthest. "Opened" is in metres or degrees of the thing itself, also when that is wider than planned.
- Known and left: the test of the default world "Open things" wants a lid at the end more than 44 degrees open. Here it is 0.75 of the 55 wanted, so 41, as in the test of typed lids.

## Changed when main had the new joint zeros and the new Grab (7bb1e1e)

- No limit changed.
- A recorded move is now sampled where the program samples it. Before, it was played one physics step (1/240 s) late.
- A plan counts as put back only if Grab still held the thing before putting it down and finished putting it down.
- Letting go now goes through the same steps of Grab as "Let go" and Enter in the program: it looks for the place right below and puts the thing down there. The program also gives up when the thing has slipped by more than 5 mm or turned in the hand before Enter; this does not look for that.
- The arm is led as the program leads it when it plays a recording: told anew at each step, so it goes straight between the samples.
- The size of the error of the joint zeros is the one that belongs to the zeros in `joint_map.txt` now. The one from before serves only to compare with the known grab numbers.
- Known and left: "blue block on the orange block" fails when nothing is wrong, and that is this program's doing. The orange block then stands inside the bin, on its floor, and the fingers knock it on their way over it. It is named among what was tried, and no share counts it.

## New known grab numbers since Grab leaves more room beside a thing (2480ca2)

- The known numbers are now 39 % for both seeds. Before, they were 28 % and 35 %, measured at e35b426.
- The rise comes from Grab, not from the measurement. Measured in the same way on one computer, fbf2a30 lifts 28.5 % and 33.1 %, and 2480ca2, which changes only Grab, lifts 39.4 % and 39.1 %. At the first seed 37 of the 38 things are lifted more often, and one as often as before.
- The limit is now 4 points to each side for both seeds, counted in whole percent. Before, it was 9 and 19. A seed gives the same worlds each time, so chance does not move the number. Rounding as a Mac does moved it by 0.2 points, and the Mac mini itself measured 39 % at the first seed. A limit of 9 or 19 points would let the Grab from before the room pass at the second seed.
- 4 points show when Grab loses half of the room: with 6 mm at most in place of 12 mm, the first number is 34.2 %. They let a smaller change pass: with 9 mm it is 37.0 %, and with 15 mm it is 41.6 %.
- When Grab is meant to change more than that, measure the commits before and after it, then write the new number here and in `check.cpp`.
