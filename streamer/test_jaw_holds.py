#!/usr/bin/env python3
import math
import random
import sys

import play_on_arm
import test_play_on_arm
from test_play_on_arm import JOINTS, REST, TICKS_PER_DEGREE
from test_way_home import ABOVE_B, JAW, OPEN, PLACE_A, PLACE_B, REACH_TICKS, SECONDS_PER_MOVE, ThingInReach, check_the_thing_stays, on_pretend_servos, play, slide

SHUT = 2060
FULL_PUSH_TICKS = 10 * TICKS_PER_DEGREE
BOX_30_MM = SHUT + round(19.4 * TICKS_PER_DEGREE)
CARRIED_FROM = 2 * SECONDS_PER_MOVE
PUT_DOWN_AT = 4 * SECONDS_PER_MOVE
MOTOR_PROTECTS_ITSELF_DEGREES = 8
WAYS = play, slide


def carry(shut=SHUT):
    return [[*PLACE_A, OPEN], [*PLACE_A, shut], [*ABOVE_B, shut], [*PLACE_B, shut], [*PLACE_B, OPEN], [*ABOVE_B, OPEN]]


class Box(ThingInReach):
    width = BOX_30_MM
    softness = 0
    trouble_from = math.inf
    jaw_has_torque = True
    stopped_at = None

    def _advance(self):
        was_at, self.seconds_passed = list(self.position), self.clock.t - self.updated
        firm_width = self.width
        if self.taken_from and self.torque:
            push = min(max(self.position[JAW] - self.goal[JAW], 0), FULL_PUSH_TICKS)
            self.width = firm_width - self.softness * push
        super()._advance()
        self.width = firm_width
        if self.stopped_at is None and "Going back to rest..." in sys.stdout.getvalue():
            self.stopped_at = self.clock.t
        if self.trouble_from <= self.clock.t and self.stopped_at is None:
            self.trouble(was_at)

    def trouble(self, was_at):
        pass

    def sync_read(self, name, normalize=True, num_retry=0):
        answer = super().sync_read(name, normalize, num_retry)
        if name == "Torque_Enable" and not self.jaw_has_torque:
            answer[JOINTS[JAW]] = 0
        return answer


def box(**more):
    return type("Box", (Box,), more)


def told_and_reached(bus, joint):
    readings = bus.readings[-len(bus.sent):]
    return [(goal[joint] - ticks[joint]) / TICKS_PER_DEGREE for goal, (_, ticks) in zip(bus.sent, readings)]


def longest_run(flags):
    longest = run = 0
    for flag in flags:
        run = run + 1 if flag else 0
        longest = max(longest, run)
    return longest


def check_it_was_carried(bus, what):
    assert "Stopped" not in bus.output, f"{what}: a held thing counted as stuck: {bus.output}"
    check_the_thing_stays(bus, what)
    assert play_on_arm.farthest(bus.thing, PLACE_B) <= REACH_TICKS, f"{what}: the thing never came to B"


def check_it_presses_gently(bus, what):
    presses_hard = [lag < -MOTOR_PROTECTS_ITSELF_DEGREES for lag in told_and_reached(bus, JAW)]
    assert longest_run(presses_hard) <= play_on_arm.CONTROL_HZ / 2, f"{what}: the jaw went on pressing with all it has"


def check_it_stopped(bus, joints, what, before):
    assert any(f"Stopped: {JOINTS[joint]}" in bus.output for joint in joints), f"{what}: the arm went on: {bus.output}"
    assert bus.stopped_at <= before, f"{what}: it stopped only after {bus.stopped_at:.1f} s"


def carry_a_30_mm_box():
    for way in WAYS:
        bus = way(carry(), bus_kind=Box)
        check_it_was_carried(bus, way.__name__)
        check_it_presses_gently(bus, way.__name__)
    print("A 30 mm box goes from A to B with the jaw told to shut all the way.")


def carry_anything():
    pick = random.Random(27)
    squeezed = 0
    for number in range(60):
        width = pick.randint(SHUT + 60, OPEN - 150)
        shut = pick.choice([SHUT, pick.randint(SHUT, width - 20)])
        way, softness, seconds = pick.choice(WAYS), pick.choice([0, pick.uniform(0, 0.25)]), pick.uniform(2, 6)
        what = f"{number}: {way.__name__}, {width} wide, told {shut}, {softness:.2f} soft, {seconds:.1f} s for each move"
        bus = way(carry(shut), seconds, box(width=width, softness=softness))
        check_it_was_carried(bus, what)
        check_it_presses_gently(bus, what)
        squeezed += width - shut > 15 * TICKS_PER_DEGREE
    assert squeezed > 20, "hardly any jaw was told to shut far past its thing"
    print("60 random things, wide or thin, hard or soft, pressed hard or gently: each comes to B.")


def stop_when_the_jaw_is_jammed():
    def cannot_move(bus, was_at):
        bus.position[JAW] = was_at[JAW]

    def is_forced_open(bus, was_at):
        degrees = min(40 * (bus.clock.t - bus.trouble_from), 12)
        bus.position[JAW] = max(bus.position[JAW], bus.width + degrees * TICKS_PER_DEGREE)

    def has_no_torque(bus, was_at):
        bus.position[JAW], bus.jaw_has_torque = was_at[JAW], False

    def crawls(bus, was_at):
        bus.position[JAW] = max(bus.position[JAW], was_at[JAW] - 10 * TICKS_PER_DEGREE * bus.seconds_passed)

    for name, trouble, begins, before in (
        ("jammed before it opens for the first time", cannot_move, 0.1, 3.5),
        ("jammed open, so it never shuts", cannot_move, 2.9, 6),
        ("jammed on the thing, so it never opens", cannot_move, CARRIED_FROM + 1, PUT_DOWN_AT + 3),
        ("forced open by something while it holds", is_forced_open, CARRIED_FROM + 1, CARRIED_FROM + 3.5),
        ("without torque while it holds", has_no_torque, CARRIED_FROM + 1, CARRIED_FROM + 2.5),
    ):
        for way in WAYS:
            bus = way(carry(), bus_kind=box(trouble=trouble, trouble_from=begins))
            check_it_stopped(bus, [JAW], f"{way.__name__}, a jaw {name}", before)
    bus = play(carry(), bus_kind=box(trouble=crawls, trouble_from=2.9))
    check_it_stopped(bus, [JAW], "a jaw that shuts far too slowly", CARRIED_FROM)
    print("A jaw that can't open, can't shut, is forced open or has no torque still stops the arm.")


def stop_when_the_thing_is_fixed():
    def holds_the_arm(bus, was_at):
        if bus.taken_from:
            slack = 2 * TICKS_PER_DEGREE
            arm = [min(max(at, place - slack), place + slack) for at, place in zip(bus.position, bus.taken_from)]
            bus.position = [*arm, bus.position[JAW]]

    for way in WAYS:
        bus = way(carry(), bus_kind=box(trouble=holds_the_arm, trouble_from=0))
        check_it_stopped(bus, range(JAW), f"{way.__name__}, holding a fixed thing", CARRIED_FROM + 3.5)
    print("A jaw that holds something fixed: the other joints stop the arm.")


def stop_for_every_other_joint_as_before():
    gently = BOX_30_MM - 4 * TICKS_PER_DEGREE
    for joint in range(JAW):
        def cannot_move(bus, was_at, joint=joint):
            bus.position[joint] = was_at[joint]

        away = list(PLACE_A)
        away[joint] += 500 if joint != 2 else -500
        for way in WAYS:
            stops = []
            for shut in (round(gently), SHUT):
                moves = [[*PLACE_A, OPEN], [*PLACE_A, shut], [*away, shut], [*away, OPEN]]
                bus = way(moves, bus_kind=box(trouble=cannot_move, trouble_from=CARRIED_FROM + 0.3))
                check_it_stopped(bus, [joint], f"{way.__name__}, jaw told {shut}", CARRIED_FROM + 3.5)
                stops.append(bus.stopped_at)
            assert abs(stops[0] - stops[1]) <= 0.1, f"{way.__name__}, {JOINTS[joint]}: a hard grip changed when it stops: {stops}"
    print("Each other joint stops the arm at the same moment, however hard the jaw is told to shut.")


def lose_the_thing_on_the_way():
    def slips(bus, was_at):
        bus.taken_from, bus.came_open = None, False

    for way in WAYS:
        bus = way(carry()[:4], bus_kind=box(trouble=slips, trouble_from=CARRIED_FROM + 2))
        check_the_thing_stays(bus, f"{way.__name__}, the thing slipped")
        assert "Stopped" not in bus.output and "Putting it back" not in bus.output
        assert min(ticks[JAW] for _, ticks in bus.readings) <= SHUT + play_on_arm.SETTLE_TICKS, "the jaw never shut on nothing"
    print("When the thing slips out, the jaw shuts and the arm comes home without it.")


def lose_contact_while_it_holds():
    for way in WAYS:
        bus = way(carry(), bus_kind=Box, silent=(CARRIED_FROM + 1, CARRIED_FROM + 1.4))
        assert "servos stopped answering" in bus.output
        check_the_thing_stays(bus, f"{way.__name__}, silent while it holds")
        check_it_presses_gently(bus, f"{way.__name__}, silent while it holds")
    print("Motors that stop answering while it holds: it stops, puts the thing back and goes home.")


def do_not_fold_around_a_thing():
    def something_is_in_it(bus, was_at):
        bus.position[JAW] = max(bus.position[JAW], 2600)

    for jaw in (2600, OPEN):
        with on_pretend_servos(box(trouble=something_is_in_it, trouble_from=0)):
            bus, code, _ = test_play_on_arm.run(
                "fold", [2400, 1700, 2000, 2000, 2400, jaw], test_play_on_arm.recording(REST), from_anywhere=True
            )
        assert code == 1 and "Could not fold the arm to rest: gripper" in bus.output, bus.output
    print("An arm whose jaw meets something before the move doesn't fold around it.")


def main():
    carry_a_30_mm_box()
    stop_when_the_jaw_is_jammed()
    stop_when_the_thing_is_fixed()
    stop_for_every_other_joint_as_before()
    lose_the_thing_on_the_way()
    lose_contact_while_it_holds()
    do_not_fold_around_a_thing()
    carry_anything()
    print("\nA jaw that holds something is not stuck, and a jammed one is.")


if __name__ == "__main__":
    main()
