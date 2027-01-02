#!/usr/bin/env python3

import atexit
import builtins
import contextlib
import io
import json
import math
import os
import pathlib
import random
import signal
import sys
import tempfile
import unittest.mock

import play_on_arm
import stream_angles
from joint_zeros import line_of_zeros
from stream_angles import HOST, JOINTS, REFERENCE_CALIBRATION, PORT, parse_sample

CAL = REFERENCE_CALIBRATION
if "SO101_CALIBRATION" not in os.environ:
    pretend = tempfile.TemporaryDirectory()
    atexit.register(pretend.cleanup)
    os.environ["SO101_CALIBRATION"] = str(pathlib.Path(pretend.name) / "my_leader_arm.json")
    pathlib.Path(os.environ["SO101_CALIBRATION"]).write_text(json.dumps(CAL, indent=4))
TICKS_PER_DEGREE = play_on_arm.TICKS_PER_DEGREE
REST = [2079, 870, 3034, 2857, 3030, 2221]
LIFT, ELBOW = JOINTS.index("shoulder_lift"), JOINTS.index("elbow_flex")
SERVO_DEGREES_PER_SECOND = 250
CLOCK_STARTED_AT = 1_800_000_000.0


def side(value, reference):
    return (value > reference) - (value < reference)


class Clock:
    def __init__(self):
        self.t = 0.0
        self.events = []

    def perf_counter(self):
        return self.t

    def time(self):
        return CLOCK_STARTED_AT + self.t

    def sleep(self, seconds):
        self.t += seconds
        for event in [e for e in self.events if e[0] <= self.t]:
            self.events.remove(event)
            event[1]()


class FakeSocket:
    AF_INET = SOCK_DGRAM = None

    def __init__(self, broken=False):
        self.broken = broken
        self.datagrams = []

    def socket(self, family, kind):
        return self

    def setblocking(self, flag):
        assert not flag, "a blocking send could hold up the control loop"

    def sendto(self, data, address):
        if self.broken:
            raise OSError("Network is down")
        self.datagrams.append((data, address))


class FakeBus:
    def __init__(self, clock, start, wall=None, silent=None, reboot_at=None, calibration=CAL):
        self.clock, self.calibration = clock, calibration
        self.position = [float(x) for x in start]
        self.goal = [None] * 6
        self.stiff = set()
        self.torque_ever = self.rebooted = False
        self.updated = 0.0
        self.wall = wall
        self.wall_from, self.wall_until = 0.0, None
        self.silent, self.reboot_at = silent, reboot_at
        self.sent = []
        self.readings = []
        self.goals_after_reboot = 0
        self.released_at = None

    @property
    def torque(self):
        return bool(self.stiff)

    def _advance(self):
        dt, self.updated = self.clock.t - self.updated, self.clock.t
        if self.reboot_at is not None and self.clock.t >= self.reboot_at and not self.rebooted:
            self.rebooted = True
            self.stiff.clear()
            self.released_at = [round(p) for p in self.position]
        for i in self.stiff:
            cap = SERVO_DEGREES_PER_SECOND * TICKS_PER_DEGREE * dt
            self.position[i] += max(-cap, min(cap, (self.goal[i] - self.position[i]) * min(1, 25 * dt)))
            if self._has_wall(i):
                highest_tick = self.wall[1]
                self.position[i] = min(self.position[i], highest_tick)

    def _has_wall(self, joint):
        if not self.wall or self.wall[0] != joint or self.clock.t < self.wall_from:
            return False
        return not (self.wall_until and self.wall_until())

    def _answer(self):
        self._advance()
        if self.silent and self.silent[0] <= self.clock.t < self.silent[1]:
            self.clock.sleep(0.05)
            raise ConnectionError("There is no status packet!")

    def sync_read(self, name, normalize=True, num_retry=0, motors=None):
        self._answer()
        if motors:
            number = JOINTS.index(motors)
            values = {"Torque_Enable": int(number in self.stiff), "Present_Position": round(self.position[number]), "Present_Temperature": 30 + number}
            return {motors: values[name]}
        if name == "Operating_Mode":
            return dict.fromkeys(JOINTS, 0)
        if name == "Present_Voltage":
            return dict.fromkeys(JOINTS, 46 if self.stiff else 49)
        if name == "Torque_Enable":
            return {joint: int(i in self.stiff) for i, joint in enumerate(JOINTS)}
        assert name == "Present_Position"
        self.readings.append((self.clock.t, [round(p) for p in self.position]))
        return dict(zip(JOINTS, self.readings[-1][1]))

    def write(self, name, joint, value, normalize=True, num_retry=0):
        assert name == "Goal_Position"
        self._answer()
        self.goal[JOINTS.index(joint)] = value

    def sync_write(self, name, values, normalize=True, num_retry=0):
        assert name == "Goal_Position"
        self._advance()
        if self.rebooted:
            self.goals_after_reboot += 1
            return
        assert self.torque
        for joint, value in values.items():
            assert self.calibration[joint]["range_min"] <= value <= self.calibration[joint]["range_max"], (joint, value)
        self.goal = [values[joint] for joint in JOINTS]
        self.sent.append(list(self.goal))

    def enable_torque(self, num_retry=0):
        self._answer()
        assert self.goal == [round(p) for p in self.position], "the arm would jump when torque comes on"
        self.stiff = set(range(6))
        self.torque_ever = True

    def disable_torque(self, joint, num_retry=0):
        self._answer()
        if self.stiff and len(self.stiff) == 6:
            self.released_at = [round(p) for p in self.position]
        self.stiff.discard(JOINTS.index(joint))

    def disconnect(self, disable_torque=True):
        assert not disable_torque, "release() must switch torque off itself, servo by servo"
        if self.released_at is None:
            self.released_at = [round(p) for p in self.position]


def angles(ticks, calibration=CAL):
    values = []
    for joint, t in zip(JOINTS, ticks):
        zero = calibration if joint == "wrist_roll" else CAL
        low, high = (
            zero[joint]["homing_offset"] + zero[joint][end] - calibration[joint]["homing_offset"]
            for end in ("range_min", "range_max")
        )
        if joint == "gripper":
            values.append((t - low) / (high - low))
        else:
            values.append(math.radians((t - (low + high) / 2) * 360 / 4095))
    return values


def recording(start, seconds=8.0, flick=False, come_back=False, calibration=CAL):
    samples = []
    for k in range(int(seconds * 120)):
        t = k / 120
        away = (1 - math.cos(math.pi * min(t / 3, 1))) / 2
        if come_back and t > seconds - 3:
            away = (1 - math.cos(math.pi * (seconds - t) / 3)) / 2
        pose = [
            start[0] + 500 * away * math.sin(t),
            start[1] + 900 * away,
            start[2] - 1100 * away,
            start[3] - 700 * away,
            start[4] + 600 * away * math.sin(2 * t),
            start[5] + 1000 * away,
        ]
        if flick:
            flicked_seconds, degrees_per_second = min(max(t - 5, 0), 0.3), 300
            pose[0] = min(pose[0] + flicked_seconds * degrees_per_second * TICKS_PER_DEGREE, 3300)
        samples.append((1000.0 + t, angles(in_ticks_of(pose, calibration), calibration)))
    return samples


def check_datagrams(bus):
    assert len(bus.datagrams) == len(bus.readings), "not one datagram per position reading"
    for number, ((data, address), (read_at, ticks)) in enumerate(zip(bus.datagrams, bus.readings)):
        assert address == (HOST, PORT)
        seq, t, values = parse_sample(data.decode())
        assert seq == number, "seq must count up from 0"
        assert abs(t - (CLOCK_STARTED_AT + read_at)) < 1e-5, "the timestamp must be the moment the read started"
        for joint, sent, measured in zip(JOINTS, values, angles(ticks, bus.calibration)):
            assert abs(sent - measured) <= 1e-5, (joint, sent, measured)


def run(name, start, samples, speed=1, wall=None, ctrl_c_at=(), silent=None, reboot_at=None, stays_stiff=False,
        broken_socket=False, from_anywhere=False, wall_from=0.0, wall_until_it_says=None, calibration=CAL):
    clock = Clock()
    bus = FakeBus(clock, start, wall, silent, reboot_at, calibration)
    bus.wall_from = wall_from
    play_on_arm.time = clock
    play_on_arm.socket = wire = FakeSocket(broken_socket)
    bus.datagrams = wire.datagrams
    builtins.input = lambda prompt="": ""
    for t in ctrl_c_at:
        clock.events.append((t, lambda: signal.raise_signal(signal.SIGINT)))
    output = io.StringIO()
    if wall_until_it_says:
        bus.wall_until = lambda: wall_until_it_says in output.getvalue()
    with contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
        code = play_on_arm.play(bus, calibration, samples, speed, from_anywhere=from_anywhere)
    bus.output = output.getvalue()
    assert signal.getsignal(signal.SIGINT) is signal.default_int_handler, "Ctrl-C handler not restored"
    assert bus.torque == stays_stiff, "torque left on"
    if not broken_socket:
        check_datagrams(bus)
    print(f"\n{name}: exit {code}, {clock.t:.1f} s")
    print("    | " + output.getvalue().strip().replace("\n", "\n    | "))
    return bus, code, clock


def steps_of(poses):
    return [play_on_arm.farthest(a, b) for a, b in zip(poses, poses[1:])]


def off_rest(bus):
    return play_on_arm.farthest(bus.released_at, REST)


def speed_of(step):
    return step / TICKS_PER_DEGREE * play_on_arm.CONTROL_HZ


def check_which_recording():
    before = play_on_arm.RECORDINGS
    with tempfile.TemporaryDirectory() as folder:
        play_on_arm.RECORDINGS = pathlib.Path(folder) / "recordings"
        world = pathlib.Path(folder) / "a world" / "recordings"
        for place in (play_on_arm.RECORDINGS, world):
            place.mkdir(parents=True)
            (place / "wave.txt").write_text(str(place))
        assert play_on_arm.recording_file("wave") == play_on_arm.recording_file(
            "wave.txt"
        ) == play_on_arm.RECORDINGS / "wave.txt"
        assert play_on_arm.recording_file(str(world / "wave.txt")) == world / "wave.txt"
        (world / "wave.txt").unlink()
        gone = play_on_arm.recording_file(str(world / "wave.txt"))
        assert gone == world / "wave.txt", f"played {gone} in place of one that is gone"
        try:
            stream_angles.load_session(gone)
        except SystemExit as stopped:
            assert "No session file" in str(stopped)
        else:
            raise AssertionError("a recording that is gone was read")
        os.utime(play_on_arm.RECORDINGS / "wave.txt", (1, 1))
        (play_on_arm.RECORDINGS / "newest.txt").write_text("")
        assert play_on_arm.recording_file(None) == play_on_arm.RECORDINGS / "newest.txt"
    play_on_arm.RECORDINGS = before
    print("A whole path means that recording and no other; a name means one in streamer/recordings.")


def check_what_may_move_the_arm():
    before = "# so101-angles v1\n0 1.0 0 0 0 0 0 0 0.000\n"
    marked = before + "#w scene 2 0123456789\n#w tied 0 3\n"
    allowed = {
        "from before": before,
        "by hand": marked + "#w made_by 0 3 hand\n",
        "with the sliders": marked + "#w made_by 0 3 sliders\n",
        "by both, with the joint zeros of now": marked.replace("v1\n", "v1\n" + line_of_zeros()) + "#w made_by 0 3 hand\n#w made_by 9 3 sliders\n",
        "beside another arm that Grab moved": marked + "#w made_by 0 3 hand\n#w made_by 0 4 grab\n",
    }
    by_simulator = marked.replace("v1\n", "v1\n# made with the simulator: what its arm was told\n") + "#w made_by 0 3 sliders\n"
    scene = lambda words: by_simulator.replace("#w tied", f'#w scene     <part name="SO-101" follows_arm="true"{words}/>\n#w tied')
    posed, noted = ' joints="0 0 0 0 0 0 0"', ' joints_by="sliders"'
    allowed |= {
        "from before the notes, from rest": scene(""),
        "from before the notes, from rest and with Play": scene("") + "#w start 0 3 0 0 0 0 0 0 0\n#w begins 0 0 1\n",
        "from a pose of the sliders": scene(posed + noted),
        "from a pose of the sliders while it plays": scene(noted) + "#w start 0 3 0 0 0 0 0 0 0\n",
        "from before the notes, in the session with the sliders": scene(posed).replace("simulator:", "simulator's sliders:"),
    }
    refused = {
        "from before the notes, from a pose": scene(posed),
        "from before the notes, while it played": scene("") + "#w start 0 3 0 0 0 0 0 0 0\n",
        "by Grab": marked + "#w made_by 0 3 grab\n",
        "by Grab later on": marked + "#w made_by 0 3 hand\n#w made_by 700 3 grab\n",
        "by a recording": marked + "#w made_by 0 3 recording\n",
        "by both, before the joint zeros were noted": marked + "#w made_by 0 3 hand\n#w made_by 9 3 sliders\n",
        "by nothing": marked + "#w made_by 0 3 nothing\n",
        "by nobody": marked,
        "on another arm": marked + "#w made_by 0 4 hand\n",
        "on no arm that is tied": marked.replace("#w tied 0 3\n", "") + "#w made_by 0 3 hand\n",
        "in a way that is not known": marked + "#w made_by 0 3 dance\n",
        "with a line that is cut off": marked + "#w made_by 0 3 hand\n#w made_by 700 3\n",
        "without the arm's own samples": marked.replace("0 1.0 0 0 0 0 0 0 0.000\n", "") + "#w made_by 0 3 hand\n",
    }
    with tempfile.TemporaryDirectory() as folder:
        path = pathlib.Path(folder) / "moves.txt"
        for expected, recordings in ((True, allowed), (False, refused)):
            for name, text in recordings.items():
                path.write_text(text)
                assert play_on_arm.may_move_arm(
                    path
                ) == expected, f"made {name}: {'refused' if expected else 'would have moved the arm'}"
        odd = (pathlib.Path(__file__).resolve().parent / "recordings_for_the_gates.txt").read_text()
        for case in odd.split("===\n"):
            (expected, name), text = case.split("\n", 1)[0].split(": ", 1), case.split("\n", 1)[1]
            for ending in ("\n", "\r\n"):
                path.write_bytes(text.replace("\n", ending).encode())
                assert play_on_arm.may_move_arm(path) == (expected == "allowed"), f"{name} should be {expected}"
        path.write_text(refused["by Grab"])
        opened, play_on_arm.open_bus = [], lambda *how, **more: opened.append(how)
        arguments, sys.argv = sys.argv, ["play_on_arm.py", str(path)]
        try:
            play_on_arm.main()
        except SystemExit as stopped:
            assert "stays on the screen" in str(stopped)
        else:
            raise AssertionError("moves that Grab made were played on the arm")
        finally:
            sys.argv, play_on_arm.open_bus = arguments, stream_angles.open_bus
        assert not opened, "the arm was reached for before the recording was refused"
    print("Only moves made on the arm itself, by hand or with the sliders, are played on it.")


NEW_CALIBRATION = {
    "shoulder_pan": {**CAL["shoulder_pan"], "homing_offset": -930, "range_min": 799, "range_max": 3349},
    "shoulder_lift": {**CAL["shoulder_lift"], "homing_offset": 1882, "range_min": 807, "range_max": 3073},
    "elbow_flex": {**CAL["elbow_flex"], "homing_offset": -731, "range_min": 943, "range_max": 3166},
    "wrist_flex": {**CAL["wrist_flex"], "homing_offset": -1353, "range_min": 871, "range_max": 3222},
    "wrist_roll": {**CAL["wrist_roll"], "homing_offset": -1026},
    "gripper": {**CAL["gripper"], "homing_offset": -841, "range_min": 1350, "range_max": 2748},
}


def in_motor_counts(ticks, calibration):
    return [tick + calibration[joint]["homing_offset"] for joint, tick in zip(JOINTS, ticks)]


def in_ticks_of(ticks, calibration):
    return [count - calibration[joint]["homing_offset"] for joint, count in zip(JOINTS, in_motor_counts(ticks, CAL))]


def check_after_a_new_calibration(rec):
    lying = in_ticks_of(REST, NEW_CALIBRATION)
    within_both = [tick + away for tick, away in zip(REST, (0, 40, -40, 0, 0, 0))]
    assert in_motor_counts(play_on_arm.rest_pose(NEW_CALIBRATION), NEW_CALIBRATION) == in_motor_counts(
        play_on_arm.rest_pose(CAL),
        CAL,
    ), "rest is another place now"
    spin = random.Random(7)
    for _ in range(2000):
        ticks = [
            REST[k] if k not in (1, 2) else REST[k] + (spin.randint(-10, 140) if k == 1 else -spin.randint(-7, 140))
            for k in range(6)
        ]
        now = in_ticks_of(ticks, NEW_CALIBRATION)
        assert play_on_arm.at_rest(
            now,
            NEW_CALIBRATION,
        ) == play_on_arm.at_rest(ticks, CAL), "the same pose counts as rest under one calibration only"

    with tempfile.TemporaryDirectory() as folder:
        path = pathlib.Path(folder) / "old.txt"
        for header, expected in (
            (f"# calibration: {json.dumps(CAL)}\n", CAL),
            (f"# calibration: {json.dumps(NEW_CALIBRATION)}\n", NEW_CALIBRATION),
            ("", CAL),
            ('# calibration: {"pretend": true}\n', CAL),
        ):
            path.write_text("# so101-angles v1\n" + header + "0 1.0 0 0 0 0 0 0 0.000\n")
            assert play_on_arm.made_with(path) == expected, header
        path.write_text("# so101-angles v1\n# calibration: {cut off\n0 1.0 0 0 0 0 0 0 0.000\n")
        try:
            play_on_arm.made_with(path)
            raise AssertionError("a recording whose calibration cannot be read would be played")
        except SystemExit as stopped:
            assert "cannot be read" in str(stopped)
        played = {}
        for made, calibration in (
            (CAL, CAL),
            (CAL, NEW_CALIBRATION),
            (NEW_CALIBRATION, NEW_CALIBRATION),
            (NEW_CALIBRATION, CAL),
        ):
            samples = recording(within_both, flick=True, calibration=made)
            path.write_text(
                f"# so101-angles v1\n# calibration: {json.dumps(made)}\n"
                + "".join(
                    f"{stream_angles.format_sample(n, t, values)} 0.000\n"
                    for n, (t, values) in enumerate(samples)
                )
            )
            opened, given = [], []

            def open_pretend_bus(port, handshake=False):
                opened.append(handshake)
                return None, calibration

            def play_nothing(bus, calibration, samples, *more):
                given.append((calibration, samples))
                return 0

            with (
                unittest.mock.patch.object(sys, "argv", ["play_on_arm.py", str(path)]),
                unittest.mock.patch.object(play_on_arm, "find_port", lambda: "pretend arm"),
                unittest.mock.patch.object(play_on_arm, "open_bus", open_pretend_bus),
                unittest.mock.patch.object(play_on_arm, "play", play_nothing),
                unittest.mock.patch.object(play_on_arm, "REPORT_PROGRESS", False),
                contextlib.redirect_stdout(io.StringIO()),
                contextlib.redirect_stderr(io.StringIO()),
            ):
                play_on_arm.main()
            assert opened == [True], "the arm was not asked whether it is the calibrated one"
            assert [used for used, _ in given] == [calibration], "the arm is not driven with its own calibration"
            played[made is NEW_CALIBRATION, calibration is NEW_CALIBRATION] = given[0]

    used, samples = played[False, False]
    meant = recording(within_both, flick=True)
    assert len(samples) == len(meant) and all(
        abs(a - b) <= 1e-5
        for (_, now), (_, then) in zip(samples, meant)
        for a, b in zip(now, then)
    ), "not the poses in the file are played"
    before, code, clock = run("Q. A recording read from its file", REST, samples, calibration=used)
    assert code == 0 and off_rest(before) <= 2
    for name, start, (used, samples) in (
        ("R. The same file after a new calibration", lying, played[False, True]),
        ("S. A file made after the new calibration", lying, played[True, True]),
        ("T. That file on the arm as it was calibrated before", REST, played[True, False]),
    ):
        bus, code, clock = run(name, start, samples, calibration=used)
        apart = max(
            play_on_arm.farthest(in_motor_counts(a, used), in_motor_counts(b, CAL))
            for a, b in zip(bus.sent, before.sent)
        )
        print(f"    {len(bus.sent)} goals, each at most {apart} ticks from where the arm was sent before")
        assert code == 0 and len(bus.sent) == len(
            before.sent
        ) and apart <= 1, "a recording leads the arm to another pose"
    wrong = max(
        play_on_arm.farthest(
            in_motor_counts(play_on_arm.to_ticks(values, NEW_CALIBRATION), NEW_CALIBRATION),
            in_motor_counts(play_on_arm.to_ticks(values, CAL), CAL),
        )
        for _, values in rec
    )
    assert wrong > 50, "this check is not testing anything: the new calibration changes nothing"
    ends = play_on_arm.on_this_arm(
        [(0, angles([CAL[joint]["range_max"] for joint in JOINTS]))],
        CAL,
        NEW_CALIBRATION,
    )[0][1]
    full_turn = (
        CAL["wrist_roll"]["range_max"] - play_on_arm.MARGIN_TICKS
        + CAL["wrist_roll"]["homing_offset"] - NEW_CALIBRATION["wrist_roll"]["homing_offset"]
    )
    assert play_on_arm.to_ticks(
        ends,
        NEW_CALIBRATION,
    )[4] == full_turn == 3995, "a wrist near its full turn was sent the long way round"


def check_ticks_and_angles_agree():
    pick = random.Random(184)
    for _ in range(2000):
        ticks = [
            pick.randint(
                CAL[joint]["range_min"] + play_on_arm.MARGIN_TICKS,
                CAL[joint]["range_max"] - play_on_arm.MARGIN_TICKS,
            )
            for joint in JOINTS
        ]
        assert play_on_arm.to_ticks(play_on_arm.to_angles(ticks, CAL), CAL) == ticks
        assert play_on_arm.to_angles(ticks, CAL) == angles(ticks)


def play_a_whole_recording(rec, track, glide, targets):
    bus, code, clock = run("A. Whole recording, ending far from rest", REST, rec)
    out = len(track) - 1
    whole_run = bus.sent
    seconds = bus.readings[-1][0] - bus.readings[0][0]
    print(
        f"    {len(bus.datagrams)} datagrams, one per position reading ({len(bus.datagrams) / seconds:.0f} per second),"
        " each matching the simulated arm's position at that moment"
    )
    assert len(bus.datagrams) > out, "at least one datagram per control step"
    assert code == 0 and off_rest(bus) <= 2
    assert bus.sent[:out] == track[1:], "the arm was not sent the planned track"
    outward, back = steps_of(bus.sent[:out]), [s for s in steps_of(bus.sent[out:]) if s]
    print(f"    outward peak {speed_of(max(outward)):.0f} deg/s, way home {len(back) / 60:.1f} s at up to"
          f" {speed_of(max(back)):.0f} deg/s, arriving at {speed_of(max(back[-5:])):.0f} deg/s,"
          f" let go {off_rest(bus)} ticks from rest")
    assert (
        max(outward) <= play_on_arm.step_for(play_on_arm.PLAY_DEGREES_PER_SECOND)
        and max(back) <= play_on_arm.step_for(play_on_arm.RETURN_DEGREES_PER_SECOND)
    )
    assert max(back[-5:]) <= play_on_arm.step_for(play_on_arm.ARRIVE_DEGREES_PER_SECOND + 6)
    error = max(
        abs(a - b)
        for k, pose in enumerate(bus.sent[glide : glide + 270])
        for a, b in zip(pose, targets[min(len(targets) - 1, k * 2)])
    )
    print(f"    goals stay within {error / TICKS_PER_DEGREE:.1f} deg of the recording where it is slower than the cap")
    assert error <= 3 * TICKS_PER_DEGREE
    return whole_run


def play_one_that_ends_at_rest():
    bus, code, clock = run("B. Recording that ends back at rest", REST, recording(REST, come_back=True))
    assert code == 0 and off_rest(bus) <= 2 and clock.t < 9.5, "should not retrace the whole recording"


def stop_with_ctrl_c(rec, track):
    bus, code, clock = run("C. Ctrl-C after 4 s", REST, rec, ctrl_c_at=[4.0])
    assert code == 1 and off_rest(bus) <= 2
    assert max(steps_of(bus.sent)) <= play_on_arm.step_for(play_on_arm.PLAY_DEGREES_PER_SECOND) + 3 * TICKS_PER_DEGREE
    played = next(k for k, pose in enumerate(bus.sent) if pose != track[k + 1])
    home = bus.sent[played:]
    arrived = next(k for k, pose in enumerate(home) if pose == REST)
    turns = [
        joint
        for k, joint in enumerate(JOINTS)
        if len({side(b[k], a[k]) for a, b in zip(home, home[1:])} - {0}) > 1
    ]
    print(
        f"    stopped {played / 60:.1f} s in; straight home in {arrived / 60:.1f} s at up to "
        f"{speed_of(max(steps_of(home))):.0f} deg/s"
    )
    assert "Stopping early" in bus.output and "Back at rest." in bus.output
    assert not turns, f"{turns} turned round on the way home: it is retracing the recording"
    assert max(steps_of(home)) <= play_on_arm.step_for(play_on_arm.FOLD_DEGREES_PER_SECOND) + 1, "went home too fast"
    assert arrived / 60 < 6, "took too long to get home"

    bus, code, clock = run("D. Ctrl-C after 4 s and again at 4.5 s", REST, rec, ctrl_c_at=[4.0, 4.5])
    assert code == 1 and clock.t < 4.6 and off_rest(bus) > 50, "second Ctrl-C must let go at once"


def meet_an_obstacle(rec):
    bus, code, clock = run("E. Shoulder lift blocked at tick 1300", REST, rec, wall=(LIFT, 1300))
    assert code == 1 and off_rest(bus) <= 2
    lift = [pose[LIFT] for pose in bus.sent]
    peak = lift.index(max(lift))
    print(
        f"    lift goal got to {lift[peak]} before it was called blocked; highest goal after that: "
        f"{max(lift[peak + 1:])}"
    )
    assert max(lift[peak + 1 :]) <= 1300, "pushed into the obstacle again on the way home"


def refuse_to_start_away_from_rest(rec):
    bus, code, clock = run("F. Arm not at rest when started", [2046, 1500, 2500, 2800, 2010, 2045], rec)
    assert code == 1 and not bus.torque_ever, "must refuse before switching torque on"


def glide_to_a_far_start():
    far = recording([2400, 1700, 2000, 2000, 2010, 2045])
    bus, code, clock = run("G. Recording that starts far from rest, half speed", REST, far, speed=0.5)
    glide = len(play_on_arm.build_track(REST, [play_on_arm.to_ticks(far[0][1], CAL)], [0], 1)) - 2
    peak = speed_of(max(steps_of(bus.sent[:glide])))
    print(f"    reaches the start in {glide / 60:.1f} s, peak {peak:.0f} deg/s")
    assert code == 0 and off_rest(bus) <= 2 and peak <= play_on_arm.GLIDE_DEGREES_PER_SECOND + 3


def hold_still():
    still = [(t / 120, angles(REST)) for t in range(600)]
    bus, code, clock = run("H. Recording in which the arm never moves", REST, still)
    assert code == 0 and off_rest(bus) <= 2 and max(steps_of(bus.sent)) <= play_on_arm.MARGIN_TICKS


def lose_contact_with_the_servos(rec):
    bus, code, clock = run("I. Servos silent from 3.0 s to 3.4 s, still holding", REST, rec, silent=(3.0, 3.4))
    assert code == 1 and off_rest(bus) <= 2, "a short dropout must not drop the arm"

    bus, code, clock = run("J. Power dip at 3.0 s: servos restart", REST, rec, silent=(3.0, 3.6), reboot_at=3.0)
    assert code == 1 and bus.rebooted and bus.goals_after_reboot <= 1, "goals sent to servos that had restarted"

    bus, code, clock = run("K. Servos silent from 3.0 s on", REST, rec, silent=(3.0, 1e9), stays_stiff=True)
    assert code == 1 and clock.t < 3.0 + play_on_arm.CONTACT_SECONDS + play_on_arm.RELEASE_SECONDS + 2


def play_without_a_network(rec, whole_run):
    bus, code, clock = run("L. Whole recording again, with every socket send failing", REST, rec, broken_socket=True)
    assert code == 0 and off_rest(bus) <= 2 and not bus.datagrams
    assert bus.sent == whole_run, "a failing socket changed what the arm was sent"


class FailsToSayTheSupply(io.StringIO):
    def __init__(self, error):
        super().__init__()
        self.error = error

    def write(self, text):
        if text.startswith("Supply voltage"):
            raise self.error
        return super().write(text)


def let_go_though_a_message_fails(program):
    for error in (OSError("the pipe is closed"), MemoryError("no memory")):
        clock = play_on_arm.time = Clock()
        bus = FakeBus(clock, REST)
        play_on_arm.socket = FakeSocket()
        said = FailsToSayTheSupply(error)
        try:
            with contextlib.redirect_stdout(said):
                program(bus, clock)
        except type(error) as raised:
            assert raised is error
        else:
            raise AssertionError("no message about the supply came")
        finally:
            signal.signal(signal.SIGINT, signal.default_int_handler)
        assert bus.torque_ever and not bus.torque, f"the motors stay on after {type(error).__name__} in the message about the supply"
    print("\nThe motors are let go also when the message before that fails.")


def fold_to_rest_first():
    lying = [2046, 1500, 2500, 2800, 2010, 2045]
    rest = play_on_arm.rest_pose(CAL)
    bus, code, clock = run("M. Arm not at rest, told to start from anywhere", lying, recording(REST, come_back=True),
                           from_anywhere=True)
    arrived = next(k for k, pose in enumerate(bus.sent) if pose == rest)
    folding = steps_of([lying] + bus.sent[: arrived + 1])
    print(f"    folded to rest in {arrived / 60:.1f} s at up to {speed_of(max(folding)):.0f} deg/s; let go"
          f" {play_on_arm.farthest(bus.released_at, rest)} ticks from rest")
    assert code == 0 and "Folding it there first" in bus.output
    assert max(folding) <= play_on_arm.step_for(play_on_arm.FOLD_DEGREES_PER_SECOND) + 1, "folded to rest too fast"
    assert play_on_arm.farthest(
        bus.released_at,
        rest,
    ) <= play_on_arm.SETTLE_TICKS + 2, "must end at rest, not where it was lying"


def report_to_the_menu(rec, whole_run):
    play_on_arm.REPORT_PROGRESS = True
    bus, code, clock = run("N. Whole recording again, reporting to the menu", REST, rec)
    play_on_arm.REPORT_PROGRESS = False
    said = [line.split() for line in bus.output.splitlines()]
    volts = [words for words in said if words[:1] == ["SUPPLY"]]
    places = [(float(words[1]), float(words[2])) for words in said if words[:1] == ["AT"]]
    length = rec[-1][0] - rec[0][0]
    print(
        f"    {len(volts)} voltage lines; place in the recording went {places[0][0]:.2f} to {places[-1][0]:.2f} of "
        f"{length:.2f} s"
    )
    assert code == 0 and bus.sent == whole_run, "reporting changed what the arm was sent"
    assert len(volts) >= clock.t and all(len(words) == 3 and float(words[1]) > 0 for words in volts)
    assert places == sorted(places) and places[0][0] < 0.6 and all(total == round(length, 2) for _, total in places)
    assert length - places[-1][0] < 1, "the last place reported should be near the end of the recording"


def find_the_way_back_when_it_is_blocked(rec, track):
    bus, code, clock = run("O. Ctrl-C after 4 s, and the straight way to rest is shut", REST, rec, ctrl_c_at=[4.0],
                           wall=(ELBOW, 2000), wall_from=3.5, wall_until_it_says="the way it came instead")
    assert code == 1 and off_rest(bus) <= 2, "must still get back to rest"
    assert bus.output.count(
        "Slow going back to rest"
    ) == play_on_arm.RETURN_TRIES - 1, "should try the straight way three times"
    assert "Could not go straight back to rest" in bus.output and "Back at rest." in bus.output
    retraced = bus.sent[next(k for k, pose in enumerate(bus.sent) if pose != track[k + 1]):]
    assert len(
        {side(b[0], a[0]) for a, b in zip(retraced, retraced[1:])} - {0}
    ) > 1, "should have retraced the recording"

    bus, code, clock = run("P. Ctrl-C after 4 s, and every way to rest is shut", REST, rec, ctrl_c_at=[4.0],
                           wall=(ELBOW, 2000), wall_from=3.5)
    assert code == 1 and off_rest(bus) > 50 and "Could not get back to rest" in bus.output
    assert "Back at rest." not in bus.output, "must not say it is at rest when it is not"


def main():
    check_which_recording()
    check_what_may_move_the_arm()
    rec = recording(REST, flick=True)
    targets = [play_on_arm.to_ticks(values, CAL) for _, values in rec]
    track = play_on_arm.build_track(REST, targets, [t - rec[0][0] for t, _ in rec], 1)
    glide = len(play_on_arm.build_track(REST, targets[:1], [0], 1)) - 2

    check_ticks_and_angles_agree()
    whole_run = play_a_whole_recording(rec, track, glide, targets)
    play_one_that_ends_at_rest()
    stop_with_ctrl_c(rec, track)
    meet_an_obstacle(rec)
    refuse_to_start_away_from_rest(rec)
    glide_to_a_far_start()
    hold_still()
    lose_contact_with_the_servos(rec)
    play_without_a_network(rec, whole_run)
    let_go_though_a_message_fails(lambda bus, clock: play_on_arm.play(bus, CAL, rec, 1))
    fold_to_rest_first()
    report_to_the_menu(rec, whole_run)
    find_the_way_back_when_it_is_blocked(rec, track)
    check_after_a_new_calibration(rec)

    print("\nAll simulated-arm checks passed.")


if __name__ == "__main__":
    main()
