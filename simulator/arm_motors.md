# Where the numbers of the arm's motors come from

The numbers are in `src/arm_motors.h`, `src/arm_body.cpp` and `src/physics/openable.cpp`.
To simulate another arm, change `kArmMotors`. Every joint needs a gear that its `ServoKind` lists: with `kServo12Volts` all six are 345.

## The servo: Feetech STS3215 (`kServo7Volts`, `kServo12Volts`)

| Gear | Model | Data sheet |
| --- | --- | --- |
| 1:345, 7.4 V | C001 | core-electronics.com.au/attachments/uploads/sts3215-smart-servo-datasheet-translated.pdf |
| 1:191, 7.4 V | C044 | akizukidenshi.com/goodsaffix/ST-3215-C044%20SEPC.pdf |
| 1:147, 7.4 V | C046 | akizukidenshi.com/goodsaffix/ST-3215-C046%20SEPC.pdf |
| 1:345, 12 V | C018 | dfrobot.com/product-2962.html |

The sheets of the C044 and the C046 don't give the ohms of the winding. They are the voltage divided by the stall current.

Friction in the gears, as a share of the load that they bore in the substep before (`frictionPerLoad`):

- **1:345:** 0.21, and 0.056 N m of dry friction, with 2.45 ohms (the model has the 2.5 of the sheet). Rhoban measured it on a test stand (github.com/Rhoban/bam, `feetech_sts3215_7_4V/m3.json`). The log of the real arm says the same of its shoulder at rest (`tests/real_runs.txt`).
- **1:191:** 0.05, give or take as much, from the elbow in that log and in `tests/real_sag.txt`.
- **1:147:** 0.12, from its sheet: it stalls at 1.41 N m, and the winding alone would give 1.87. The wrist bears too little to tell.
- **1:345 at 12 V:** a guess, the same as the other 1:345.

Friction that grows with speed: a motor that turns freely draws a little current. What that drives against, less the dry friction, is taken to grow with speed.

`kDryFriction` is 0.056 N m. The log says 0.05 to 0.14 for the four joints for which it can tell.
The log can't tell dry friction from friction that grows with speed, because nearly everything in it moves at 42 degrees per second or stands still.

## The arm (`kArmMotors`)

- **Supply:** measured (`tests/real_runs.txt`). The motors report 4.9 V when idle, and less the more they draw; the model has 4.87 V and loses 0.3 V for each ampere. The voltage follows from what the motors did in the substep before. A motor that something turns faster in its own direction than its voltage would can feed the others, but the voltage never rises above 4.87.
- **Gears:** those of a leader arm, as which this one is calibrated, from its shop (wiki.seeedstudio.com/lerobot_so100m_new: C044, C001, C044 and three C046, for 7.4 V on a 5 V supply). LeRobot's documents say the same, and how far each joint sags and lags fits. Nobody has read the labels on the motors. A follower arm has 1:345 in all six joints.
- **`kFullVoltageDegrees`:** how far a joint lags when its motor gets the full voltage. Rhoban measured 10.8 degrees with an oscilloscope, with the servo's usual settings, which `streamer/` leaves as they are, and fitted 9.2. The lags of the real shoulder, elbow and wrist fit 10, give or take 1.
- **Rotor inertia:** 0.028 kg m2 for 1:345 is the "armature" in the model of the arm's makers (TheRobotStudio/SO-ARM100, `so101_new_calib.xml`). Rhoban found 0.023 to 0.026. Not measured on this arm.
- **`kDampingSeconds`:** a guess, just enough that no joint swings, not even the shoulder that turns the stretched arm.
- **No torque limit:** `streamer/` sets neither P, I and D nor a limit, so all six motors may give all they can.
- **Overload protection (`physics::OverloadProtection`):** off, because nobody knows whether these motors do it. The data sheets say: above 80 % of the stall torque for 2 s, then 20 % is left until a new goal comes. LeRobot writes 25 % into the gripper of a follower arm. Three things are guesses:
  - What the motor counts as load. Here it is the share of the voltage that it gets, so a stalled motor that gets all of its 4.87 V counts as 100 %, though it gives only about 60 % of its torque at 7.4 V.
  - How fast the force falls (`fallSeconds`): at once, or for example over 0.1 s. Whether Grab loses a thing hangs on this more than on how much is left.
  - What a new goal is (`newGoalRadians`): one that moved by more than 1.25 degrees, at once or smoothly, so that a goal that shakes by 1.2 degrees is none. A move counts as one new goal until it stops or turns back, and only then the 2 s begin again. So a motor does not let go while its goal keeps moving.
- **End stops (`measuredStops`):** pan, lift, elbow and flex stop where the real ones did in the calibration of 5 December 2026 (`streamer/reference_calibration.txt`). Sliders, Grab and recordings are told at most 20 ticks (1.8 degrees) less. Whether someone pushed each joint against its stop then is not written down, but the printed parts meet within about 2 degrees of each of these ends, except above the lift, which ends 19 degrees before they would, and at the pan, which ends 11 and 3 degrees before.
- **Zeros (`joint_map.txt`):** from `tools/find_zeros.py`, which cuts the printed parts beside a joint into rings around its axis, turns one side until the parts meet, and holds that against the measured ends, a side photo and how high the arm was over the table in the logged runs (`tests/real_runs.txt`). How likely the arm lay on the table in those is a guess: 14 ways of guessing gave -9.1 to -13.1 degrees for the lift.
- **`kExtraTravel`:** for the wrist roll, whose ends nobody measured, and the gripper. The real gripper opens to 112 degrees where the URDF says 100, but closes no farther.
- **Friction of its plastic on a table:** 0.4, an estimate that decides when a loose arm slides. Printed plastic on printed plastic was measured at 0.12 to 0.38 (doi.org/10.1177/1464420720978997). To measure this arm, tilt a board under it, folded, until it slides: the tangent of that angle is the friction.

## Things that open (`openable.cpp`)

- **Lid 1.25, door 0.25:** guesses, as a share of the largest torque of the moving part's weight on earth. Above 1 a lid stays at any angle. Below, a door opens by itself once the cabinet leans by more than the arc sine of the share.
- **Drawer 0.36:** wood sliding on wood, the mean of four pairs of chestnut (mdpi.com/1999-4907/13/7/1078; 0.47 before it slides, but here one number is for both). That the rails also keep the drawer from tilting is left out: a drawer that is far out would press on them harder than its weight.
- **Light 0.5, stiff 5:** measured with the SO-101 opening each of the three by its handle, 12 cm wide and of plastic. With half the friction a lid still stays where the arm lets go of it, 55 degrees up, and falls shut from below 51. With a quarter it fell. With five times the friction a lid and a door stay at any angle, with 25 % to spare. The arm opens those too, but only while they are anchored: it tips or drags loose ones.

## What the arm's parts weigh (`tests/arm_weights.py`)

`physics_tests arm` compares the weights in the URDF with the sum of these.

- **Printed parts and servos:** what TheRobotStudio's CAD gives them. With them alone, each of even density, every link of the original URDF comes out, its centre to 0.01 mm. A shop's printed set for one arm weighs 281 g (roboticgen3d.com/marketplace/so-101-robot-arm-kit), these 284 g.
- **Servo, 58 g:** Feetech's data sheet says 55 g, but not whether that includes the horns (about 3 g) and the cable (about 2 g). So this may be 3 g too much or 5 g too little.
- **Screws:** steel, pan head (DIN 7985, micrometals.co.in/iso-14583-din-7985-screw-weight-chart). Which go where: huggingface.co/docs/lerobot/en/so101, and the holes for them in the meshes.
- **Board, 16 g:** Waveshare's Bus Servo Adapter (A), waveshare.com/bus-servo-adapter-a.htm.

## The same numbers in Python (`arm_opens.py`)

`STALL_TORQUES_AT_4_87_VOLTS` and `FULL_TORQUE_LAG_DEGREES` follow from `src/arm_motors.h`. Of `LAG_SECONDS`, 0.1 is the damping, and the rest is for each motor's own speed. Change them when the motors change.
