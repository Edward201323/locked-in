#!/usr/bin/env python3
import math
import os
import pathlib
import sys
import tempfile

import joint_zeros
import play_on_arm
import stream_angles
from stream_angles import JOINTS

HERE = pathlib.Path(__file__).resolve().parent
LIFT_TURN, FLEX_TURN = math.radians(3.5), math.radians(3.2)
TOLD_AT_MOST = [*(math.radians(((most - least) / 2 - 20) * 360 / 4095) for least, most in ((789, 3333), (861, 3023), (826, 3041), (790, 3133))), 2.84, 1]
SLIDERS = "# so101-angles v1\n# made with the simulator's sliders: a pretend arm, not measured on the real one\n"


def with_zeros(folder: pathlib.Path, lift: float, flex: float) -> None:
    joint_zeros.JOINT_MAP = folder / "joint_map.txt"
    joint_zeros.JOINT_MAP.write_text(
        f"# joint scale offset\nshoulder_pan 1 0\nshoulder_lift 1 {lift}  # by hand\nelbow_flex 1 -6.4\nwrist_flex 1 {flex}\nwrist_roll 1 15\ngripper 122.2 -10\n"
    )


def poses_in(path: pathlib.Path) -> list[list[float]] | None:
    try:
        return [values for _, values in stream_angles.load_session(path)]
    except SystemExit:
        return None


def check_shared_recordings(folder: pathlib.Path) -> None:
    with_zeros(folder, -12, -1.2)
    path = folder / "moves.txt"
    cases = (HERE / "recordings_with_zeros.txt").read_text().split("===\n")
    assert len(cases) > 10
    for case in cases:
        (expected, name), text = case.split("\n", 1)[0].split(": ", 1), case.split("\n", 1)[1]
        in_file = [[float(word) for word in line.split()[2:8]] for line in text.splitlines() if not line.startswith("#")]
        for ending in ("\n", "\r\n"):
            content = text.replace("\n", ending).encode()
            path.write_bytes(content)
            poses = poses_in(path)
            assert path.read_bytes() == content, name
            if expected == "unreadable":
                assert poses is None and not play_on_arm.may_move_arm(path), name
                continue
            flags = [flag == "1" for flag in expected.split()[1:]]
            assert poses is not None and len(poses) == len(flags) == len(in_file), name
            for pose, read, is_turned in zip(poses, in_file, flags):
                wanted = [max(-most, min(most, angle + turn)) for angle, turn, most in zip(read, (0, LIFT_TURN, 0, FLEX_TURN, 0, 0), TOLD_AT_MOST)]
                assert pose == read if not is_turned else max(abs(a - b) for a, b in zip(pose, wanted)) < 1e-12, f"{name}: {pose}"


def check_new_recordings(folder: pathlib.Path) -> None:
    sample = "0 1.0 0.1 -1.2 1 1.2 1.7 0.3 0.000\n"
    with_zeros(folder, -12, -1.2)
    path = folder / "new.txt"
    path.write_text(stream_angles.recording_header(stream_angles.recorded_now(120) + SLIDERS.split("\n", 1)[1], stream_angles.REFERENCE_CALIBRATION) + sample)
    made = poses_in(path)
    assert made == [[0.1, -1.2, 1, 1.2, 1.7, 0.3]]
    with_zeros(folder, -20, 7)
    (later,) = poses_in(path)
    assert math.isclose(math.degrees(later[1] - made[0][1]), 8) and math.isclose(math.degrees(later[3] - made[0][3]), -8.2)
    with_zeros(folder, -12, -1.2)
    assert poses_in(path) == made
    os.environ["SO101_JOINTS"] = joint_zeros.JOINT_MAP.read_text()
    with_zeros(folder, -20, 7)
    assert poses_in(path) == made, "the file counts more than the zeros that the simulator began with"
    path.write_text(SLIDERS + "0 1.0 0.1 1.6 1 1.2 1.7 0.3 0.000\n")
    os.environ["SO101_JOINTS"] = "shoulder_pan 1 0 -1 1\nshoulder_lift 1 -12 -1 1.5\nelbow_flex 1 -6.4 -1 1\nwrist_flex 1 -1.2 -1 1\nwrist_roll 1 15 -1 1\n"
    assert poses_in(path) == [[0.1, 1.5, 1, 1, 1.7, 0.3]], "the ends are not those of the simulator"
    del os.environ["SO101_JOINTS"]


def check_ends() -> None:
    lows, highs = (dict(zip(JOINTS, map(math.degrees, ends))) for ends in play_on_arm.limits(stream_angles.REFERENCE_CALIBRATION))
    for joint, most in {"shoulder_pan": 110.07, "shoulder_lift": 93.27, "elbow_flex": 95.60, "wrist_flex": 101.23}.items():
        assert abs(highs[joint] - most) < 0.01 and abs(lows[joint] + most) < 0.01, f"{joint}: {lows[joint]} to {highs[joint]}"


def main() -> int:
    map_before = joint_zeros.JOINT_MAP
    try:
        with tempfile.TemporaryDirectory() as folder:
            check_shared_recordings(pathlib.Path(folder))
            check_new_recordings(pathlib.Path(folder))
        check_ends()
    finally:
        joint_zeros.JOINT_MAP = map_before
    print("Old recordings made on the screen keep their poses, those of the real arm their angles, and the files stay as they are. All passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
