import argparse
import math
from concurrent.futures import ProcessPoolExecutor

import mujoco

from arm_by_hand import JOINTS, HandArm
from mujoco_arm import START_DEGREES, arm_model, lean_of, set_pose

VOLTS, TORQUE_PER_VOLT, SPEED_PER_VOLT = 4.8, 1.91 / 7.4, math.radians(312) / 7.4
GEARS = [191, 345, 191, 147, 147, 147]
FULL_VOLTAGE_RADIANS, DAMPING_SECONDS = math.radians(3), 0.1


def soften(model):
    for name, gear in zip(JOINTS, GEARS):
        ratio = gear / 345
        stall = VOLTS * TORQUE_PER_VOLT * ratio
        kp, kv = stall / FULL_VOLTAGE_RADIANS, stall / FULL_VOLTAGE_RADIANS * DAMPING_SECONDS + TORQUE_PER_VOLT * ratio / (SPEED_PER_VOLT / ratio)
        i = model.actuator(name).id
        model.actuator_gainprm[i, 0] = kp
        model.actuator_biasprm[i, 1:3] = -kp, -kv
        model.actuator_forcelimited[i], model.actuator_forcerange[i] = 1, (-stall, stall)
        model.dof_armature[model.joint(name).dofadr[0]] = 0.028 * ratio**2


def compare(case):
    pan, way, grams = case
    model = arm_model(True, grams)
    soften(model)
    data = mujoco.MjData(model)
    set_pose(model, data, [pan] + START_DEGREES[1:])
    base, drive = model.body("base_link").id, model.actuator("shoulder_lift").id
    while data.time < 112:
        data.ctrl[drive] = math.radians(START_DEGREES[1] + way * max(data.time - 2, 0))
        mujoco.mj_step(model, data)
        if lean_of(data, base) > 0.1:
            break
    else:
        return case, None, None, None, None
    real = [math.degrees(data.qpos[model.joint(n).qposadr[0]]) for n in JOINTS]
    far = START_DEGREES[1] + way * 110
    asked = HandArm().first_angle_that_tips(lambda a: [pan, a] + START_DEGREES[2:], START_DEGREES[1], far, grams)
    at_real = HandArm().first_angle_that_tips(lambda a: [real[0], a] + real[2:], START_DEGREES[1], far, grams)
    return case, real, math.degrees(data.ctrl[drive]), asked, at_real


def main():
    argparse.ArgumentParser(description="The table of mujoco_arm.py again, with soft motors: 4.8 V, and the full voltage at 3 degrees (the simulator has 4.87 V and 10).").parse_args()
    cases = [(pan, way, grams) for pan in (0, 90, -35) for way in (1, -1) for grams in (0, 50, 150)]
    print("pan  way      grams  shoulder is  was sent  hand, as sent  hand, as they were   elbow   wrist (sent -75, -5)")
    with ProcessPoolExecutor(4) as pool:
        for (pan, way, grams), real, sent, asked, at_real in pool.map(compare, cases):
            if real is None:
                print(pan, way, grams, "none")
                continue
            print(f"{pan:4d} {'forward' if way > 0 else 'back':8s} {grams:4d} {real[1]:11.2f} {sent:10.2f} {asked:12.2f} {at_real:16.2f} {real[2]:14.2f} {real[3]:7.2f}")


if __name__ == "__main__":
    main()
