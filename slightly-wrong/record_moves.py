#!/usr/bin/env python3
import argparse
import concurrent.futures
import functools
import math
import pathlib
import sys
import types
import xml.etree.ElementTree as ET

HERE = pathlib.Path(__file__).resolve().parent
SIMULATOR = HERE.parent / "simulator"
sys.path[:0] = [str(SIMULATOR), str(SIMULATOR / "tests")]
try:
    import scipy  # noqa: F401

    SOLVES_WITH = "scipy"
except ImportError:
    sys.path.insert(0, str(HERE / "without_scipy"))
    SOLVES_WITH = "slightly-wrong/without_scipy, because scipy is not installed"

import arm_opens  # noqa: E402
import arm_uses  # noqa: E402
import check_fk  # noqa: E402
import numpy as np  # noqa: E402
from scipy.optimize import least_squares  # noqa: E402

check_fk.ET = types.SimpleNamespace(parse=functools.lru_cache(ET.parse))
check_fk.joint_map = functools.lru_cache(check_fk.joint_map)

FOLDED = [0.02762, -1.62795, 1.66861, 1.37402, 1.50750, 0.13022]
REST_DEGREES = [*(math.degrees(angle) for angle in FOLDED[:5]), FOLDED[5]]

SHAPES = {
    "cabinet with drawer": "cabinet_with_drawer", "cabinet with door": "cabinet_with_door",
    "box with lid": "box_with_lid",
}
OPENINGS = {
    "drawer": ("cabinet with drawer", dict(opens=0.07, tilts=(-25, -40), roll=3, pull=1.5)),
    "door": ("cabinet with door", dict(opens=70, tilts=(-25, -40), roll=93, pull=1.5)),
    "lid": ("box with lid", dict(opens=55, tilts=(-50, -40), roll=-34, pull=1.5)),
}
SPOTS = {"20 cm ahead": (0.20, 0, 0), "15 cm, to the left": (0.15, 35, 30), "17 cm, to the right": (0.17, -50, -60)}

BLOCK_AT = (arm_opens.SHOULDER_X + 0.20, 0.0)
BLOCK, PUSHED = 0.04, 0.06
JAW_TIP_IN_GRIPPER = np.array([0.0, 0.0, -0.101])
FINGERS_LEAN_FORWARD = math.radians(40)
JAW_TIP_ABOVE_TABLE, RAISED_ABOVE_TABLE = 0.017, 0.08
STARTS_BEFORE_BLOCK, BACKS_AWAY = 0.015, 0.02
PUSH_METRES_PER_SECOND = 0.03


def write(folder: pathlib.Path, name: str, about: dict, samples: list) -> None:
    lines = ["# so101-angles v1", *(f"# {key} {value}" for key, value in about.items())]
    for n, (seconds, pose) in enumerate(samples):
        lines.append(f"{n} {seconds:.6f} " + " ".join(f"{value:.9f}" for value in pose) + " 0.000")
    (folder / f"{name}.txt").write_text("\n".join(lines) + "\n", newline="\n")


def record_opening(folder: pathlib.Path, name: str) -> None:
    world = ET.parse(SIMULATOR / "default_worlds" / "Open things" / "scene.xml").getroot()
    parts = {part.get("name"): part for part in world.iter("part")}
    part_name, how = OPENINGS[name]
    part = parts[part_name]
    size = [float(part.get(side)) for side in ("width", "depth", "height")]
    at = [float(part.get(axis)) for axis in ("x", "y")]
    thing = arm_opens.Thing(SHAPES[part_name], size, at, float(part.get("turn_z")), **how)
    samples, _ = arm_opens.opening([thing], REST_DEGREES)
    wanted = how["opens"] if name == "drawer" else math.radians(how["opens"])
    for anchored in (0, 1):
        write(folder, f"open-{name}-{'anchored' if anchored else 'loose'}", dict(
            what="open", move=f"open a {name}", thing="anchored" if anchored else "loose", part=part_name,
            wanted=wanted, anchored=anchored,
        ), samples)


USES = {
    "press": ("button", "press a button", arm_uses.press, 0, 1),
    "flip-on": ("switch", "flip a switch on", lambda switch: arm_uses.flip(switch, True), 0, 1),
    "flip-off": ("switch", "flip a switch off", lambda switch: arm_uses.flip(switch, False), 1, 1),
    "turn-right": ("knob", "turn a knob", lambda knob: arm_uses.turn(knob, 90), 0.5, 90),
    "turn-left": ("knob", "turn a knob back", lambda knob: arm_uses.turn(knob, -90), 0.5, -90),
}


def record_use(folder: pathlib.Path, job: str, number: int) -> None:
    kind, move, moves_for, share, wanted = USES[job]
    spot, where = list(SPOTS.items())[number]
    at, turn = arm_uses.place_from_shoulder(*where)
    control = arm_uses.Control(kind, at, turn)
    samples, _ = arm_uses.recording_of([(control, moves_for(control))], REST_DEGREES)
    for anchored in (1, 0) if kind == "button" and number == 0 else (1,):
        write(folder, f"{job}-{number}{'' if anchored else '-loose'}", dict(
            what=job.split("-")[0], move=move, thing=spot + ("" if anchored else ", loose"), part=kind,
            x=at[0], y=at[1], turn=turn, share=share, wanted=wanted, anchored=anchored,
        ), samples)


def pose_leaning_forward(jaw_tip, first_guess) -> list[float]:
    def errors(pose):
        gripper = check_fk.link_poses([*pose, 0])["gripper_link"]
        distance = gripper[:3, 3] + gripper[:3, :3] @ JAW_TIP_IN_GRIPPER - jaw_tip
        return [*(10 * distance), gripper[0, 2] + math.sin(FINGERS_LEAN_FORWARD), gripper[1, 0]]

    found = least_squares(errors, first_guess, x_scale=20, ftol=1e-12, xtol=1e-12)
    assert found.cost < 1e-9, (jaw_tip, found.x, found.cost)
    return list(found.x)


def pushing(beside: float) -> tuple[list, float]:
    touches, gripper = BLOCK_AT[0] - BLOCK / 2, arm_uses.gripper_at(arm_uses.JAW_SHUT_DEGREES)
    begins, ends = touches - STARTS_BEFORE_BLOCK, touches + PUSHED
    low, high = JAW_TIP_ABOVE_TABLE, RAISED_ABOVE_TABLE
    way = [
        ((begins, high), (begins, low), 1.0), ((begins, low), (begins, low), 0.3),
        ((begins, low), (ends, low), (ends - begins) / PUSH_METRES_PER_SECOND), ((ends, low), (ends, low), 0.5),
        ((ends, low), (ends - BACKS_AWAY, low), 0.6), ((ends - BACKS_AWAY, low), (ends - BACKS_AWAY, high), 1.0),
    ]

    def pose_at(place, first_guess):
        x, above_table = place
        jaw_tip = np.array([x, BLOCK_AT[1] + beside, arm_opens.TABLE_TOP_BELOW_ARM_ORIGIN + above_table])
        return pose_leaning_forward(jaw_tip, first_guess)

    pose = pose_at((begins, high), [0, -40, 88, 15, -12])
    above_block = arm_opens.motor_goals(pose, gripper)
    raised = [(REST_DEGREES[0] + above_block[0]) / 2, *arm_opens.RAISED_LIFT_ELBOW_WRIST, above_block[4], gripper]
    rests, goes = 0.5, 1.6
    poses = [REST_DEGREES] * round(rests * arm_opens.SAMPLES_PER_SECOND)
    for start, end in ((REST_DEGREES, raised), (raised, above_block)):
        poses.extend(arm_opens.between(start, end, share) for share in arm_uses.shares(goes))
    for start, end, seconds in way:
        for share in arm_uses.shares(seconds):
            pose = pose_at(arm_opens.between(start, end, share), pose)
            poses.append(arm_opens.motor_goals(pose, gripper))
    return arm_opens.samples_of(poses, arm_opens.LAG_SECONDS), rests + 2 * goes + way[0][2] + way[1][2]


def record_push(folder: pathlib.Path, beside: int) -> None:
    samples, begins = pushing(beside / 1000)
    write(folder, f"push-{beside:02d}", dict(
        what="push", move="push at the middle" if beside == 0 else f"push {beside} mm beside the middle",
        thing="block of 4 cm", part="block", x=BLOCK_AT[0], y=BLOCK_AT[1], turn=0, share=0, wanted=PUSHED, anchored=0,
        push_x=PUSHED, push_y=0, beside=beside / 1000, begins=begins,
    ), samples)


def is_recorded_here(file: pathlib.Path) -> bool:
    return file.suffix == ".txt" and file.is_file() and file.read_text(errors="replace").startswith("# so101-angles v1\n# what ")


def main() -> int:
    parser = argparse.ArgumentParser(description="Records the moves that arm_opens.py and arm_uses.py make, and a push.")
    parser.add_argument("folder", type=pathlib.Path)
    folder = parser.parse_args().folder
    folder.mkdir(parents=True, exist_ok=True)
    earlier = list(folder.iterdir())
    others = [file.name for file in earlier if not is_recorded_here(file)]
    if others:
        parser.error(f"{folder} holds something else, such as {others[0]}. Name a new folder")
    for file in earlier:
        file.unlink()
    jobs = [
        *((record_opening, folder, name) for name in OPENINGS),
        *((record_use, folder, job, number) for job in USES for number in range(len(SPOTS))),
        *((record_push, folder, beside) for beside in (0, 10, 15)),
    ]
    with concurrent.futures.ProcessPoolExecutor() as pool:
        for done in [pool.submit(*job) for job in jobs]:
            done.result()
    print(f"{len(list(folder.glob('*.txt')))} moves recorded with {SOLVES_WITH}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
