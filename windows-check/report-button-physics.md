# A push button, a switch and a knob: `simulator/src/physics/control_form.h`, `control.h` (metres, newtons, N m, radians)

| What the Toolbox needs | Call |
|---|---|
| What sizes and stiffness it may offer | `sizesOf(kind)`, `resistancesOf(kind)`: `.least`, `.common`, `.most` |
| Its shape, to draw it | `formOf(kind, size)`: `.base` is a box, `.moving` an upright cylinder; at `angle` draw the second at `movingAt(form, angle)` |
| To put it into a world | `addControl(world, control(form, material, resistance), pose, Motion::Still or Free, share)`: gives `.base`, `.moving` and `.hinge`. The pose is that of the middle of the base, so its height on a table is `form.base.size.z / 2` |
| Its state | `isOn(form, world.angle(hinge))`; `shareOf(form, world.angle(hinge))` from 0 to 1, times 300 degrees for the knob |
| To save it and set it again | save the share; `share` in `addControl`, or `world.putAt(hinge, angleAt(form, share))` |

| `ControlKind` | Size | Resistance | Moves | On |
|---|---|---|---|---|
| `Button` | cap 10, **22**, 44 mm wide | 1, **3.8**, 6 N where it switches | 4.3 mm down at 22 mm, wider ones further; springs back | from 2.6 of 4.3 mm |
| `Switch` | lever 10, **17.5**, 35 mm high | 0.5, **1.84**, 4 N at its tip | 13 degrees to either side, stays there | tipped along +x |
| `Knob` | 12, **19**, 38 mm wide | 0.002, **0.01**, 0.02 N m | 300 degrees, clockwise from above, stays where it is left | beyond 3 degrees |

The base is a box, 20 mm wider than the size and 20 mm high. **Bold** is the common one, and what `control(form, material)` takes without a resistance. A button switches at `resistance`, half of which it already has when it is up.
Measured by `physics_tests control`, for the smallest, common and largest size with the lightest, common and stiffest resistance, plastic and metal:
- Against the formulas, farthest off (5 % allowed): button's depth under a known force 2.3 %, springing back 3.6 %, force that flips the switch 2 %, its snap 2.8 %, torque that turns the knob 1 %, how far it runs on with a flywheel 0.4 %.
- Untouched for 60 s, and on a table jolted with 1.00 m/s2 along x, y, z and askew: none moves (1e-6 m or rad allowed, 1e-17 found). At rest they sleep after 0.5 s.
- The anchored SO-101 with its own motors, at 20, 15 and 17 cm from its shoulder, plastic, presses all 9 buttons to the bottom, flips all 9 switches on and off, turns all 9 knobs by 90 degrees and back, each within 6 degrees.

For the Toolbox:
- Anchor the base (`Motion::Still`). Loose, only buttons work: a switch or a small knob weighs so little that it slides or turns along with the finger.
- An arm that shows the real one is on its path. It flips and turns all of them, but a finger more than 2 mm below the bottom of a button goes through it, as through all that is anchored, and the button comes up.
- The gripper can just turn a knob of 11 mm at 0.02 N m. At 10 mm it slips, so 12 mm is the smallest.

Sources: button Schneider Harmony XB4 (3.8 N and 2.6 mm to switch, 4.3 mm in all), switch NKK toggles (1.84 N, 26 degrees, S32 lever 17.5 mm), knob Bourns PTV (0.002 to 0.02 N m, 300 degrees) and Davies 1510 (19 mm). Guesses: the button's 50 % preload, 0.02 s to settle, the knob's drag (5 % more per rad/s), the base, and the least and most force of button and switch.
