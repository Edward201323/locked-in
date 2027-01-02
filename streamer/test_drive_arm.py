#!/usr/bin/env python3

import ast
import contextlib
import io
import os
import pathlib
import re
import signal

import drive_arm
import play_on_arm
import test_play_on_arm
from stream_angles import JOINTS

CAL, REST, TICKS_PER_DEGREE = test_play_on_arm.CAL, test_play_on_arm.REST, play_on_arm.TICKS_PER_DEGREE
LIFT, ELBOW = JOINTS.index("shoulder_lift"), JOINTS.index("elbow_flex")
ARM_RAISED = [2400, 1700, 2000, 2000, 2400, 3000]
TO_THE_SIDE = [1500, 1500, 2600, 2400, 1500, 2100]
SAGGING_TENTHS_OF_VOLT = 40
ELBOW_OUT = [*REST[:2], 900, *REST[3:]]


class PretendSliders:
    def __init__(self, clock, steps, quit_at):
        self.clock, self.steps, self.quit_at = clock, steps, quit_at
        self.done = False

    def poll(self):
        if self.quit_at is not None and self.clock.t >= self.quit_at:
            self.done = True
        asked = [pose for at, pose in self.steps if at <= self.clock.t]
        return test_play_on_arm.angles(asked[-1]) if asked else None


def sliders_through_a_pipe(clock, steps, quit_at):
    read_end, write_end = os.pipe()
    lines = [(at, " ".join(map(str, test_play_on_arm.angles(pose)))) for at, pose in steps] + [(quit_at, "q")]
    for at, line in lines:
        clock.events.append((at, lambda line=line: os.write(write_end, f"{line}\n".encode())))
    clock.events.append((quit_at + 60, lambda: os.close(write_end)))
    return drive_arm.Goals(os.fdopen(read_end, "rb", buffering=0))


class WeakServos(test_play_on_arm.FakeBus):
    weak = frozen = sag = None

    def _advance(self):
        dt, self.updated = self.clock.t - self.updated, self.clock.t
        for i in self.stiff:
            speed = test_play_on_arm.SERVO_DEGREES_PER_SECOND
            if self.weak and self.weak[0] == i:
                speed = 0 if self.frozen and self.frozen[0] <= self.clock.t < self.frozen[1] else self.weak[1]
            cap = speed * TICKS_PER_DEGREE * dt
            self.position[i] += max(-cap, min(cap, (self.goal[i] - self.position[i]) * min(1, 25 * dt)))

    def sync_read(self, name, normalize=True, num_retry=0, motors=None):
        if name == "Present_Voltage" and self.sag and self.sag[0] <= self.clock.t < self.sag[1]:
            self._answer()
            return dict.fromkeys(JOINTS, SAGGING_TENTHS_OF_VOLT)
        return super().sync_read(name, normalize, num_retry, motors)


def run(name, start, steps, quit_at, wall=None, ctrl_c_at=(), silent=None, reboot_at=None, stays_stiff=False,
        weak=None, frozen=None, sag=None, sliders=PretendSliders):
    clock = test_play_on_arm.Clock()
    bus = (WeakServos if weak or sag else test_play_on_arm.FakeBus)(clock, start, wall, silent, reboot_at)
    bus.weak, bus.frozen, bus.sag = weak, frozen, sag
    play_on_arm.time = clock
    play_on_arm.socket = wire = test_play_on_arm.FakeSocket()
    bus.datagrams = wire.datagrams
    for t in ctrl_c_at:
        clock.events.append((t, lambda: signal.raise_signal(signal.SIGINT)))
    output = io.StringIO()
    with contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
        code = drive_arm.drive(bus, CAL, sliders(clock, steps, quit_at))
    assert signal.getsignal(signal.SIGINT) is signal.default_int_handler, "Ctrl-C handler not restored"
    assert bus.torque == stays_stiff, "torque left on"
    test_play_on_arm.check_datagrams(bus)
    lines = [line for line in output.getvalue().strip().split("\n") if not line.startswith(("RANGES", "POSE"))]
    print(f"\n{name}: exit {code}, {clock.t:.1f} s")
    print("    | " + "\n    | ".join(lines))
    return bus, code, clock, output.getvalue()


def follow_two_moves():
    bus, code, clock, text = run(
        "A. Two slider moves, then Done",
        REST,
        [(1.0, ARM_RAISED), (6.0, TO_THE_SIDE)],
        quit_at=11.0,
    )
    assert code == 0 and test_play_on_arm.off_rest(bus) <= 2
    steps = test_play_on_arm.steps_of(bus.sent)
    reached = [pose for pose in bus.sent if play_on_arm.farthest(pose, ARM_RAISED) <= 2]
    print(
        f"    fastest step {test_play_on_arm.speed_of(max(steps)):.0f} deg/s, reached the first pose: {bool(reached)},"
        f" let go {test_play_on_arm.off_rest(bus)} ticks from rest, {len(bus.datagrams)} datagrams"
    )
    assert reached, "never got to the pose the sliders asked for"
    assert max(steps) <= play_on_arm.step_for(drive_arm.EDIT_DEGREES_PER_SECOND), "moved faster than the cap"
    assert play_on_arm.RETURN_DEGREES_PER_SECOND == 60, "play_on_arm.py's own return speed must be put back afterwards"
    ranges = next(line for line in text.split("\n") if line.startswith("RANGES")).split()[1:]
    pose = next(line for line in text.split("\n") if line.startswith("POSE")).split()[1:]
    assert len(ranges) == 12 and len(pose) == 6, "the simulator needs both lines to draw the sliders"
    assert all(float(low) < float(high) for low, high in zip(ranges[::2], ranges[1::2]))
    assert [round(float(v), 4) for v in pose] == [round(v, 4) for v in test_play_on_arm.angles(REST)]


def fold_to_rest_first():
    lying = [2046, 1500, 2500, 2800, 2010, 2045]
    rest = play_on_arm.rest_pose(CAL)
    bus, code, clock, text = run(
        "B. Arm not at rest when started: folds to rest first",
        lying,
        [(12.0, ARM_RAISED)],
        quit_at=18.0,
    )
    assert "Folding it there first" in text and code == 0
    assert play_on_arm.farthest(
        bus.released_at,
        rest,
    ) <= drive_arm.SETTLE_TICKS, "must end at rest, not where it was lying"
    arrived = next(k for k, pose in enumerate(bus.sent) if pose == rest)
    folding = test_play_on_arm.steps_of([lying] + bus.sent[: arrived + 1])
    print(
        f"    folded to rest in {arrived / 60:.1f} s at up to {test_play_on_arm.speed_of(max(folding)):.0f} deg/s, "
        "then followed the sliders"
    )
    assert max(folding) <= play_on_arm.step_for(play_on_arm.FOLD_DEGREES_PER_SECOND) + 1, "folded to rest too fast"
    assert [p for p in bus.sent if play_on_arm.farthest(p, ARM_RAISED) <= 2], "did not follow the sliders after folding"

    bus, code, clock, text = run(
        "B2. Not at rest, and the elbow will not move",
        lying,
        [(12.0, ARM_RAISED)],
        quit_at=18.0,
        weak=(ELBOW, 120),
        frozen=(0.0, 1e9),
    )
    assert code == 1 and "Could not fold the arm to rest" in text


def stay_inside_the_limits():
    beyond = [9000, -500, 9000, -500, 2000, 9000]
    bus, code, clock, _ = run("C. Sliders asking for poses outside the limits", REST, [(0.5, beyond)], quit_at=8.0)
    assert code == 0 and test_play_on_arm.off_rest(bus) <= 2


def go_home_when_blocked():
    bus, code, clock, _ = run(
        "D. Shoulder lift blocked at tick 1300",
        REST,
        [(1.0, ARM_RAISED)],
        quit_at=None,
        wall=(LIFT, 1300),
    )
    assert code == 1 and test_play_on_arm.off_rest(bus) <= 2, "must go back to rest by itself when a joint is blocked"


def stop_with_ctrl_c():
    bus, code, clock, _ = run("E. Ctrl-C once: back to rest", REST, [(1.0, ARM_RAISED)], quit_at=None, ctrl_c_at=[4.0])
    assert code == 0 and test_play_on_arm.off_rest(bus) <= 2

    bus, code, clock, _ = run(
        "F. Ctrl-C twice: lets go at once",
        REST,
        [(1.0, ARM_RAISED)],
        quit_at=None,
        ctrl_c_at=[4.0, 4.5],
    )
    assert code == 1 and clock.t < 4.6 and test_play_on_arm.off_rest(bus) > 50


def stay_still_unless_asked():
    bus, code, clock, _ = run("G. Done straight away, nothing asked for", REST, [], quit_at=0.5)
    assert code == 0 and test_play_on_arm.off_rest(bus) <= 2 and max(
        test_play_on_arm.steps_of(bus.sent),
        default=0,
    ) == 0, "moved without being asked"


def lose_contact_with_the_servos():
    bus, code, clock, _ = run(
        "H. Servos silent from 3.0 s to 3.4 s, still holding",
        REST,
        [(1.0, ARM_RAISED)],
        quit_at=None,
        silent=(3.0, 3.4),
    )
    assert code == 1 and test_play_on_arm.off_rest(bus) <= 2, "a short dropout must not drop the arm"

    bus, code, clock, _ = run(
        "I. Power dip at 3.0 s: servos restart",
        REST,
        [(1.0, ARM_RAISED)],
        quit_at=None,
        silent=(3.0, 3.6),
        reboot_at=3.0,
    )
    assert code == 1 and bus.rebooted and bus.goals_after_reboot <= 1, "goals sent to servos that had restarted"


def come_home_after_wandering():
    wander = [(1.0 + 4 * k, ARM_RAISED if k % 2 == 0 else TO_THE_SIDE) for k in range(8)]
    bus, code, clock, _ = run(
        "J. Back and forth eight times, then Done", REST, wander, quit_at=34.0, sliders=sliders_through_a_pipe,
    )
    home_seconds = clock.t - 34.0
    print(f"    way home took {home_seconds:.1f} s")
    assert code == 0 and test_play_on_arm.off_rest(bus) <= 2 and home_seconds < 25


def read_poses_from_the_simulator():
    read_end, write_end = os.pipe()
    goals = drive_arm.Goals(os.fdopen(read_end, "rb", buffering=0))
    assert goals.poll() is None and not goals.done
    os.write(write_end, b"0.1 -1.5 1.6 1.2 0.3 0.5\nnot six numbers\n0.2 -1.4")
    assert goals.poll() == [0.1, -1.5, 1.6, 1.2, 0.3, 0.5] and not goals.done, "half a line must wait for its end"
    os.write(write_end, b" 1.5 1.1 0.2 0.4\n")
    assert goals.poll() == [0.2, -1.4, 1.5, 1.1, 0.2, 0.4]
    os.close(write_end)
    goals.poll()
    assert goals.done, "the simulator closing its end must count as Done"
    read_end, write_end = os.pipe()
    goals = drive_arm.Goals(os.fdopen(read_end, "rb", buffering=0))
    os.write(write_end, b"q\n")
    goals.poll()
    assert goals.done
    print("\nK. Reading poses, a half line, rubbish, 'q' and a closed pipe: all handled.")


def wait_for_a_slow_elbow():
    bus, code, clock, _ = run(
        "N. Elbow that can only manage 14 degrees/s",
        REST,
        [(1.0, ELBOW_OUT)],
        quit_at=20.0,
        weak=(ELBOW, 14),
    )
    ahead = max(abs(goal[ELBOW] - at[ELBOW]) for goal, (_, at) in zip(bus.sent, bus.readings[2:])) / TICKS_PER_DEGREE
    print(f"    furthest the goal got ahead of the elbow: {ahead:.1f} deg; whole run {clock.t:.0f} s")
    print(f"    let go {test_play_on_arm.off_rest(bus)} ticks from rest")
    assert code == 0 and test_play_on_arm.off_rest(
        bus
    ) <= drive_arm.SETTLE_TICKS, "a slow joint must be waited for, not given up on"
    assert ahead < 15, "the goal ran ahead of the arm"

    bus, code, clock, text = run(
        "O. Elbow frozen for 4 s on the way back, then free",
        REST,
        [(1.0, ELBOW_OUT)],
        quit_at=6.0,
        weak=(ELBOW, 120),
        frozen=(8.0, 12.0),
    )
    assert "Slow getting back" in text and code == 0 and test_play_on_arm.off_rest(
        bus
    ) <= drive_arm.SETTLE_TICKS, "must rest the motors and try again"

    bus, code, clock, text = run("P. Elbow frozen for good on the way back", REST, [(1.0, ELBOW_OUT)], quit_at=6.0,
                                 weak=(ELBOW, 120), frozen=(8.0, 1e9))
    assert code == 1 and text.count("Slow getting back") == play_on_arm.RETURN_TRIES - 1 and "Letting go" in text
    assert test_play_on_arm.off_rest(bus) > 50, "this case is meant to end away from rest"


def wait_while_the_supply_sags():
    bus, code, clock, _ = run(
        "Q. Supply sagging to 4.0 V for a second while moving",
        REST,
        [(1.0, ARM_RAISED)],
        quit_at=9.0,
        sag=(2.0, 3.0),
    )
    during = [pose for pose, (at, _) in zip(bus.sent, bus.readings[2:]) if 2.1 <= at < 2.9]
    print(f"    goals sent during the sag: {len(during)}, all the same: {len({tuple(p) for p in during}) == 1}")
    assert code == 0 and test_play_on_arm.off_rest(bus) <= 2 and len(
        {tuple(p) for p in during}
    ) == 1, "the goal must wait while the supply is low"


def put_the_arm_away_when_the_simulator_is_gone():
    class Gone:
        def write(self, text):
            raise BrokenPipeError("the simulator has gone")

        def flush(self):
            raise BrokenPipeError("the simulator has gone")

    clock = test_play_on_arm.Clock()
    bus = test_play_on_arm.FakeBus(clock, REST)
    play_on_arm.time, play_on_arm.socket = clock, test_play_on_arm.FakeSocket()
    with contextlib.redirect_stdout(drive_arm.NeverFailingOutput(Gone())), contextlib.redirect_stderr(drive_arm.NeverFailingOutput(Gone())):
        code = drive_arm.drive(bus, CAL, PretendSliders(clock, [(1.0, ARM_RAISED)], quit_at=5.0))
    assert code == 0 and not bus.torque and test_play_on_arm.off_rest(
        bus
    ) <= 2, "the arm was not put away after the simulator went"
    try:
        with contextlib.redirect_stdout(Gone()):
            drive_arm.drive(
                test_play_on_arm.FakeBus(test_play_on_arm.Clock(), REST),
                CAL,
                PretendSliders(test_play_on_arm.Clock(), [], quit_at=0.5),
            )
        raise AssertionError("this check is not testing anything: printing to a closed pipe did not fail")
    except BrokenPipeError:
        pass
    print("\nL. Simulator gone while the motors are on: the arm still goes back to rest and lets go.")


def write_a_log():
    log_file = io.StringIO()
    clock = test_play_on_arm.Clock()
    bus = test_play_on_arm.FakeBus(clock, REST, wall=(LIFT, 1300))
    play_on_arm.time, play_on_arm.socket = clock, test_play_on_arm.FakeSocket()
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        code = drive_arm.drive(bus, CAL, PretendSliders(clock, [(1.0, ARM_RAISED)], quit_at=None), log=log_file)
    written = log_file.getvalue()
    assert code == 1 and "goal [" in written and "measured [" in written and "FAILED with Blocked" in written, written
    print(
        "\n"
        f"M. The log records the arm once a second and the moment a joint was blocked ({len(written.splitlines())} "
        "lines)."
    )


PRINTED_BY_THE_ARM = {
    "play_on_arm.py": None, "drive_arm.py": None, "stream_angles.py": {"find_port", "open_bus", "load_session"},
    "motor_log.py": {"close", "keep_a_copy", "start_log", "watched"},
}


def patterns_of(said, functions):
    if isinstance(said, ast.Constant):
        return [re.escape(str(said.value))]
    if isinstance(said, ast.JoinedStr):
        return ["".join(re.escape(part.value) if isinstance(part, ast.Constant) else ".+" for part in said.values)]
    if isinstance(said, ast.IfExp):
        return patterns_of(said.body, functions) + patterns_of(said.orelse, functions)
    if isinstance(said, ast.BinOp):
        return [a + b for a in patterns_of(said.left, functions) for b in patterns_of(said.right, functions)]
    if isinstance(said, ast.Call) and isinstance(said.func, ast.Name) and said.func.id in functions:
        ends = [node.value for node in ast.walk(functions[said.func.id]) if isinstance(node, ast.Return)]
        return [pattern for end in ends for pattern in patterns_of(end, functions)]
    return [".+"]


def functions_in(tree):
    return {node.name: node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef)}


def patterns_printed_by(script, tree, only, functions):
    for place in [functions_in(tree)[name] for name in sorted(only)] if only else [tree]:
        for call in ast.walk(place):
            kind = ast.unparse(call.func) if isinstance(call, ast.Call) else ""
            ends_with_a_number = kind == "sys.exit" and isinstance(call.args[0], ast.Call)
            if kind not in ("print", "input", "sys.exit") or ends_with_a_number:
                continue
            for pattern in patterns_of(call.args[0], functions):
                assert pattern.replace(".+", "").strip(), f"{script}:{call.lineno}: this check can't tell what is printed here"
                yield f"{script}:{call.lineno}", pattern.removeprefix("\\\n") + (".*" if kind == "input" else "")


def know_every_line_that_is_printed():
    cases = (pathlib.Path(__file__).resolve().parent / "lines_of_the_arm.txt").read_text(encoding="utf8").splitlines()
    lines = {case.split(": ", 1)[1].replace("\\n", "\n") for case in cases}
    assert all(case.startswith(("fine: ", "problem: ")) for case in cases)
    trees = {script: ast.parse((pathlib.Path(__file__).resolve().parent / script).read_text(encoding="utf8")) for script in PRINTED_BY_THE_ARM}
    functions = {name: node for tree in trees.values() for name, node in functions_in(tree).items()}
    printed = [found for script, only in PRINTED_BY_THE_ARM.items() for found in patterns_printed_by(script, trees[script], only, functions)]
    fits = lambda pattern, line: re.fullmatch(pattern, line, re.DOTALL)
    unknown = [f"{where} prints {pattern}" for where, pattern in printed if not any(fits(pattern, line) for line in lines)]
    assert not unknown, "say in lines_of_the_arm.txt whether the simulator must take it as a problem:\n" + "\n".join(unknown)
    gone = [line for line in lines if not any(fits(pattern, line) for _, pattern in printed)]
    assert not gone, f"no script prints these any more, so take them out of lines_of_the_arm.txt: {gone}"
    print(f"\nN. Each of the {len(printed)} things that the scripts can say while the arm is theirs is in the list that the simulator is tested with.")


def main():
    follow_two_moves()
    fold_to_rest_first()
    stay_inside_the_limits()
    go_home_when_blocked()
    stop_with_ctrl_c()
    stay_still_unless_asked()
    lose_contact_with_the_servos()
    test_play_on_arm.let_go_though_a_message_fails(lambda bus, clock: drive_arm.drive(bus, CAL, PretendSliders(clock, [(1.0, ARM_RAISED)], 4.0)))
    come_home_after_wandering()
    read_poses_from_the_simulator()
    wait_for_a_slow_elbow()
    wait_while_the_supply_sags()
    put_the_arm_away_when_the_simulator_is_gone()
    write_a_log()
    know_every_line_that_is_printed()
    print("\nAll simulated-arm checks passed.")


if __name__ == "__main__":
    main()
