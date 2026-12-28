"""The scenes of scenes.cpp in MuJoCo, beside the simulator's numbers and formulas.

    python mujoco_scenes.py path/to/scenes.exe     # prints the table; runs both side by side on a few cores
"""

import math
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor

import mujoco
import numpy as np

G = 9.81
STEP = 0.0005
# MuJoCo lets things sink in and creep a little. These settings make that small; it combines two frictions by the larger one,
# and the simulator by the root of their product, so both things that touch get the same.
HARD = 'solref="0.001 1" solimp="0.99 0.999 0.0001"'


def world(bodies, floor="", friction=0.4, rolling=0.0, contact=HARD, step=STEP):
    text = f"""<mujoco><option timestep="{step}" gravity="0 0 -{G}" cone="elliptic" impratio="50" integrator="implicitfast"/>
    <default><geom friction="{friction} 0.0000001 {rolling}" condim="{6 if rolling else 3}" density="620" {contact}/></default>
    <worldbody>{floor or '<geom type="plane" size="5 5 0.1"/>'}{bodies}</worldbody></mujoco>"""
    model = mujoco.MjModel.from_xml_string(text)
    return model, mujoco.MjData(model)


def free(shape, at, turn="1 0 0 0", more=""):
    return f'<body name="b" pos="{at[0]} {at[1]} {at[2]}" quat="{turn}"><freejoint/><geom {shape} {more}/></body>'


def run(model, data, seconds):
    for _ in range(round(seconds / model.opt.timestep)):
        mujoco.mj_step(model, data)


def about_y(degrees):
    half = math.radians(degrees) / 2
    return f"{math.cos(half)} 0 {math.sin(half)} 0"


def lean(data, body=1):
    return math.degrees(math.acos(min(1, data.xmat[body].reshape(3, 3)[2, 2])))


def turning_point(no, yes, does, rounds=13):
    for _ in range(rounds):
        middle = (no + yes) / 2
        no, yes = (no, middle) if does(middle) else (middle, yes)
    return (no + yes) / 2


BOX, ROD = 'type="box" size="0.025 0.025 0.075"', 'type="cylinder" size="0.025 0.075"'
LOW = 'type="box" size="0.025 0.025 0.02"'
BALL = 'type="sphere" size="0.02"'


def on_slope(shape, half, degrees, friction):
    """Gravity is turned instead of the floor, which is the same."""
    model, data = world(free(shape, (0, 0, half)), friction=friction)
    a = math.radians(degrees)
    model.opt.gravity[:] = [G * math.sin(a), 0, -G * math.cos(a)]
    return model, data


def slide(friction):
    def does(degrees):
        model, data = on_slope(LOW, 0.02, degrees, friction)
        run(model, data, 2)
        return np.linalg.norm(data.qvel[:3]) > 0.01
    return turning_point(0, 60, does)


def slide_speed():
    model, data = on_slope(LOW, 0.02, 30, 0.4)
    run(model, data, 1)
    return float(np.linalg.norm(data.qvel[:3]))


def tip_slope(shape):
    def does(degrees):
        model, data = on_slope(shape, 0.075, degrees, 0.9)
        run(model, data, 4)
        return lean(data) > 10
    return turning_point(5, 40, does)


def push_height(shape, friction):
    def does(height):
        pusher = f'''<body name="p" mocap="true" pos="-0.0301 0 {height}"><geom type="sphere" size="0.005" friction="0 0 0" priority="1"/></body>'''
        model, data = world(free(shape, (0, 0, 0.075)) + pusher, friction=friction)
        for _ in range(round(2 / STEP)):
            data.mocap_pos[0, 0] = -0.0301 + 0.02 * data.time
            mujoco.mj_step(model, data)
        return lean(data) > 10
    return 1000 * turning_point(0.02, 0.145, does)


def lean_over(shape):
    def does(degrees):
        a = math.radians(degrees)
        height = 0.025 * math.sin(a) + 0.075 * math.cos(a)
        model, data = world(free(shape, (0, 0, height), about_y(degrees)), friction=0.9)
        run(model, data, 3)
        return lean(data) > 45
    return turning_point(5, 40, does)


def roll_way():
    model, data = world(free(BALL, (0, 0, 0.02)), rolling=0.01 * 0.02)
    data.qvel[0], data.qvel[4] = 0.2, 0.2 / 0.02
    run(model, data, 5)
    return 1000 * float(data.qpos[0])


def thrown(seconds):
    model, data = world(free(BALL, (0, 0, 0.02)))
    data.qvel[0] = 1
    run(model, data, seconds)
    return float(data.qvel[0])


def ball_down():
    model, data = on_slope(BALL, 0.02, 10, 0.4)
    run(model, data, 1)
    return float(np.linalg.norm(data.qvel[:3]))


def bounces(damping, height=0.3, stiffness=4e6):
    model, data = world(free(BALL, (0, 0, 0.02 + height)), contact=f'solref="{-stiffness} {-damping}" solimp="0.999 0.999 0.0001"', step=0.00002)
    tops, top, before, rising = [], 0, height, False
    while len(tops) < 3 and data.time < 5:
        mujoco.mj_step(model, data)
        now = data.qpos[2] - 0.02
        if now > before:
            rising, top = True, max(top, now)
        elif rising and now < before and top > 0:
            tops.append(top * 1000)
            rising, top = False, 0
        before = now
    return tops


def bounce(restitution):
    """MuJoCo has no number for bounce. The damping is set so that the first bounce is right; the next ones then show something."""
    low, high = 0.0, 8000.0
    for _ in range(12):
        middle = (low + high) / 2
        low, high = (middle, high) if bounces(middle)[0] > restitution ** 2 * 300 else (low, middle)
    return bounces((low + high) / 2)


def stack():
    boxes = "".join(f'<body name="s{i}" pos="0 0 {(i + 0.5) * 0.04}"><freejoint/><geom type="box" size="0.02 0.02 0.02"/></body>' for i in range(5))
    model, data = world(boxes)
    run(model, data, 60)
    moved = max(np.linalg.norm(data.xpos[i + 1] - [0, 0, (i + 0.5) * 0.04]) for i in range(5))
    force, total = np.zeros(6), 0.0
    for i in range(data.ncon):
        if 0 in data.contact[i].geom:
            mujoco.mj_contactForce(model, data, i, force)
            total += force[0]
    return [1000 * float(moved), float(total)]


def overhang():
    def does(shift):
        boxes = "".join(f'<body name="s{i}" pos="{shift if i == 4 else 0} 0 {(i + 0.5) * 0.04}"><freejoint/><geom type="box" size="0.02 0.02 0.02"/></body>'
                        for i in range(5))
        model, data = world(boxes)
        run(model, data, 3)
        return lean(data, 5) > 5
    return 1000 * turning_point(0, 0.04, does, 10)


def arm_torques(ours):
    """Largest differences over the five poses: the simulator against MuJoCo, and arm_torques.py against MuJoCo."""
    import os
    from mujoco_arm import JOINTS, arm_model
    model = arm_model(False)
    data = mujoco.MjData(model)
    script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "simulator", "tests", "arm_torques.py")
    urdf = os.path.join(os.path.dirname(script), "..", "model", "so101_new_calib.urdf")
    rows = []
    for pose in range(5):
        angles = [ours[f"arm_angle_{pose}_{name}"] for name in JOINTS]
        for name, angle in zip(JOINTS, angles):
            data.qpos[model.joint(name).qposadr[0]] = angle
        data.qvel[:] = 0
        mujoco.mj_forward(model, data)
        said = subprocess.run([sys.executable, script, urdf] + [repr(a) for a in angles], capture_output=True, text=True, check=True).stdout.split()
        for name, by_script in zip(JOINTS, said):
            rows.append((pose, name, ours[f"arm_torque_{pose}_{name}"], float(data.qfrc_bias[model.joint(name).dofadr[0]]), float(by_script)))
    return rows


def main():
    tasks, a = {}, lambda x: math.degrees(math.atan(x))
    for f in (0.2, 0.4, 0.7):
        tasks[f"slide_{f}"] = (slide, (f,), a(f), "deg")
    tasks["slide_speed_30deg"] = (slide_speed, (), G * (math.sin(math.radians(30)) - 0.4 * math.cos(math.radians(30))), "m/s")
    for name, shape in (("box", BOX), ("cylinder", ROD)):
        tasks[f"tip_slope_{name}"] = (tip_slope, (shape,), a(1 / 3), "deg")
        tasks[f"lean_{name}"] = (lean_over, (shape,), a(1 / 3), "deg")
        for f in (0.25, 0.4):
            tasks[f"push_height_mm_{name}_{f:.2f}"] = (push_height, (shape, f), 25 / f, "mm")
    tasks["roll_way_mm"] = (roll_way, (), 1000 * 0.2**2 / (2 * 5 / 7 * 0.01 * G), "mm")
    tasks["thrown_ball_speed_50ms"] = (thrown, (0.05,), 1 - 0.4 * G * 0.05, "m/s")
    tasks["thrown_ball_speed_end"] = (thrown, (1.0,), 5 / 7, "m/s")
    tasks["ball_down_10deg_speed"] = (ball_down, (), 5 / 7 * G * math.sin(math.radians(10)), "m/s")
    lists = {}
    for e in (0.3, 0.5, 0.75):
        lists[tuple(f"bounce_{e:.2f}_{n}" for n in (1, 2, 3))] = (bounce, (e,), [300 * e ** (2 * n) for n in (1, 2, 3)], "mm")
    lists[("stack_moved_mm", "stack_floor_N")] = (stack, (), [0, 5 * 620 * 0.04**3 * G], "mm, N")
    tasks["stack_overhang_mm"] = (overhang, (), 20, "mm")

    with ThreadPoolExecutor(5) as pool:
        said = "".join(pool.map(lambda part: subprocess.run([sys.argv[1], part], capture_output=True, text=True, check=True).stdout,
                                ("slopes", "pushes", "balls", "stack", "torques")))
    ours = {line.split()[0]: float(line.split()[1]) for line in said.splitlines()}
    print(f"{'':32s}{'simulator':>12s}{'MuJoCo':>12s}{'formula':>12s}")
    with ProcessPoolExecutor(8) as pool:
        single = {name: pool.submit(f, *args) for name, (f, args, _, _) in tasks.items()}
        several = {names: pool.submit(f, *args) for names, (f, args, _, _) in lists.items()}
        for name, job in single.items():
            print(f"{name:32s}{ours[name]:12.3f}{job.result():12.3f}{tasks[name][2]:12.3f}  {tasks[name][3]}")
        for names, job in several.items():
            for name, theirs, formula in zip(names, job.result(), lists[names][2]):
                print(f"{name:32s}{ours[name]:12.3f}{theirs:12.3f}{formula:12.3f}  {lists[names][3]}")
    print("\npose joint            simulator     MuJoCo  arm_torques.py   N m")
    for pose, name, own, theirs, script in arm_torques(ours):
        print(f"{pose + 1}    {name:14s}{own:12.6f}{theirs:12.6f}{script:12.6f}")


if __name__ == "__main__":
    main()
