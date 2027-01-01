#!/usr/bin/env python3
import itertools
import math
import random
import sys

import play_on_arm
import test_drive_arm
import test_play_on_arm
from test_play_on_arm import JOINTS, REST, TICKS_PER_DEGREE
from test_way_home import ABOVE_B, JAW, OPEN, PLACE_A, PLACE_B, REACH_TICKS, SECONDS_PER_MOVE, ThingInReach, check_the_thing_stays, on_pretend_servos, play, slide

SHUT = 2060
FULL_PUSH_TICKS = 10 * TICKS_PER_DEGREE
BOX_30_MM = SHUT + round(19.4 * TICKS_PER_DEGREE)
CARRIED_FROM = 2 * SECONDS_PER_MOVE
PUT_DOWN_AT = 4 * SECONDS_PER_MOVE
GENTLE_DEGREES = 5.6
WAYS = play, slide


def carry(shut=SHUT):
    return [[*PLACE_A, OPEN], [*PLACE_A, shut], [*ABOVE_B, shut], [*PLACE_B, shut], [*PLACE_B, OPEN], [*ABOVE_B, OPEN]]


class Box(ThingInReach):
    width = BOX_30_MM
    softness = dent = 0
    trouble_from = math.inf
    jaw_has_torque = True
    stopped_at = None
    seconds_pressed_hard = longest_pressed_hard = 0
    noise_ticks = 0
    forced_degrees = 12
    misread_at, misread_as = math.inf, 0

    def _advance(self):
        assert self.clock.t < 120, f"the arm waits for ever: {sys.stdout.getvalue()}"
        was_at, self.seconds_passed = list(self.position), self.clock.t - self.updated
        firm_width = self.width
        if self.taken_from and self.torque:
            push = min(max(self.position[JAW] - self.goal[JAW], 0), FULL_PUSH_TICKS)
            self.dent += (self.softness * push - self.dent) * min(1, 15 * self.seconds_passed)
            self.width = firm_width - self.dent
            presses_hard = push > GENTLE_DEGREES * TICKS_PER_DEGREE
            self.seconds_pressed_hard = self.seconds_pressed_hard + self.seconds_passed if presses_hard else 0
            self.longest_pressed_hard = max(self.longest_pressed_hard, self.seconds_pressed_hard)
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
        if name == "Present_Position" and self.torque:
            answer[JOINTS[JAW]] += self.noise_ticks * (-1) ** len(self.readings)
            if self.clock.t >= self.misread_at:
                answer[JOINTS[JAW]], self.misread_at = self.misread_as, math.inf
        if name == "Torque_Enable" and not self.jaw_has_torque:
            answer[JOINTS[JAW]] = 0
        return answer


def box(**more):
    return type("Box", (Box,), more)


def check_it_was_carried(bus, what):
    assert "Stopped" not in bus.output, f"{what}: a held thing counted as stuck: {bus.output}"
    check_the_thing_stays(bus, what)
    assert play_on_arm.farthest(bus.thing, PLACE_B) <= REACH_TICKS, f"{what}: the thing never came to B"


def check_it_presses_gently(bus, what):
    assert bus.longest_pressed_hard <= 0.3, f"{what}: the jaw pressed with more than half its strength for {bus.longest_pressed_hard:.1f} s"


def check_it_stopped(bus, joints, what, before):
    assert any(f"Stopped: {JOINTS[joint]}" in bus.output for joint in joints), f"{what}: the arm went on: {bus.output}"
    assert bus.stopped_at >= bus.trouble_from or bus.trouble_from == math.inf, f"{what}: it stopped before anything went wrong"
    assert bus.stopped_at <= before, f"{what}: it stopped only after {bus.stopped_at:.1f} s"


def carry_a_30_mm_box():
    for way in WAYS:
        bus = way(carry(), bus_kind=Box)
        check_it_was_carried(bus, way.__name__)
        check_it_presses_gently(bus, way.__name__)
    print("A 30 mm box goes from A to B with the jaw told to shut all the way.")


def carry_a_sponge():
    for width, seconds in ((2450, 1), (2550, 1.5), (2650, 1.5)):
        for way in WAYS:
            bus = way(carry(), seconds, box(width=width, softness=0.95, noise_ticks=1))
            check_it_was_carried(bus, f"{way.__name__}, a sponge {width} wide, {seconds} s for each move")
            check_it_presses_gently(bus, f"{way.__name__}, a sponge {width} wide, {seconds} s for each move")
    print("A sponge that springs back in the jaw is carried too.")


def carry_with_a_jaw_that_lags():
    for speed in (30, 35):
        def lags(bus, was_at):
            bus.position[JAW] = max(bus.position[JAW], was_at[JAW] - speed * TICKS_PER_DEGREE * bus.seconds_passed)

        for way in WAYS:
            check_it_was_carried(way(carry(), bus_kind=box(trouble=lags, trouble_from=0)), f"{way.__name__}, a jaw that shuts at {speed} degrees per second")
    print("A jaw that lags behind while it shuts still holds the box afterwards.")


def carry_anything():
    pick = random.Random(27)
    squeezed = 0
    for number in range(60):
        width = pick.randint(SHUT + 60, OPEN - 150)
        shut = pick.choice([SHUT, pick.randint(SHUT, width - 20)])
        noise = pick.choice([0, 1, 2])
        way, softness, seconds = pick.choice(WAYS), pick.choice([0, pick.uniform(0, 0.9)]), pick.uniform(2, 6)
        what = f"{number}: {way.__name__}, {width} wide, told {shut}, {softness:.2f} soft, {noise} ticks of noise, {seconds:.1f} s for each move"
        bus = way(carry(shut), seconds, box(width=width, softness=softness, noise_ticks=noise))
        check_it_was_carried(bus, what)
        check_it_presses_gently(bus, what)
        squeezed += width - shut > 15 * TICKS_PER_DEGREE
    assert squeezed > 20, "hardly any jaw was told to shut far past its thing"
    print("60 random things, wide or thin, hard or soft, pressed hard or gently: each comes to B.")


def stop_when_the_jaw_is_jammed():
    def cannot_move(bus, was_at):
        bus.position[JAW] = was_at[JAW]

    def is_forced_open(bus, was_at):
        degrees = min(40 * (bus.clock.t - bus.trouble_from), bus.forced_degrees)
        bus.position[JAW] = max(bus.position[JAW], bus.width + degrees * TICKS_PER_DEGREE)

    def has_no_torque(bus, was_at):
        bus.position[JAW], bus.jaw_has_torque = was_at[JAW], False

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
    for way, noise in ((play, 1), (play, 2), (slide, 1)):
        bus = way(carry(), bus_kind=box(trouble=is_forced_open, trouble_from=CARRIED_FROM + 1, noise_ticks=noise, forced_degrees=3.1))
        check_it_stopped(bus, [JAW], f"{way.__name__}, a jaw forced open a little, {noise} ticks of noise", CARRIED_FROM + 3.5)
    just_holding = BOX_30_MM - 62
    for way, noise in itertools.product(WAYS, (0, 1)):
        bus = way(carry(just_holding), bus_kind=box(trouble=is_forced_open, trouble_from=CARRIED_FROM + 1.01, noise_ticks=noise))
        check_it_stopped(bus, [JAW], f"{way.__name__}, a jaw forced open as it begins to hold, {noise} ticks of noise", CARRIED_FROM + 3.5)
    for way in WAYS:
        bus = way(carry(BOX_30_MM - round(4 * TICKS_PER_DEGREE)), bus_kind=box(trouble=is_forced_open, trouble_from=CARRIED_FROM + 1))
        check_it_stopped(bus, [JAW], f"{way.__name__}, a jaw forced open while it is told to press gently", CARRIED_FROM + 3.5)
    for way, noise in itertools.product(WAYS, (0, 1)):
        thing = box(trouble=is_forced_open, trouble_from=2.9, forced_degrees=6, noise_ticks=noise)
        check_it_stopped(way(carry(2130), 1.5, thing), [JAW], f"{way.__name__}, a jaw forced open by 6 degrees just after it shut", 5)

    for way, (told_to_press, degrees), noise in itertools.product(WAYS, ((4.5, 3.75), (4, 2.5)), range(3)):
        hardly_shut = [*PLACE_A, BOX_30_MM - round(told_to_press * TICKS_PER_DEGREE)]
        thing = box(trouble=is_forced_open, trouble_from=CARRIED_FROM + 1, forced_degrees=degrees, noise_ticks=noise)
        bus = way([[*PLACE_A, OPEN], hardly_shut, hardly_shut, *carry()[2:]], bus_kind=thing)
        check_it_stopped(bus, [JAW], f"{way.__name__}, a jaw forced open by {degrees} degrees before it is told to press, {noise} ticks of noise", PUT_DOWN_AT - 1)

    def lags_and_is_forced_open(bus, was_at):
        bus.position[JAW] = max(bus.position[JAW], was_at[JAW] - 28 * TICKS_PER_DEGREE * bus.seconds_passed)
        bus.met_at = bus.met_at or (bus.taken_from and bus.clock.t)
        if bus.met_at and bus.clock.t > bus.met_at + 0.05:
            bus.position[JAW] = max(bus.position[JAW], bus.width + 9 * TICKS_PER_DEGREE)

    thing = box(trouble=lags_and_is_forced_open, trouble_from=0, met_at=None)
    check_it_stopped(play(carry(), bus_kind=thing), [JAW], "a jaw that lags and is forced open as it meets the box", CARRIED_FROM + 0.5)
    print("A jaw that can't open, can't shut, is forced open or has no torque still stops the arm.")


def stop_when_the_jaw_jams_after_a_bump():
    def is_bumped_open_then_jams(bus, was_at):
        since = bus.clock.t - bus.trouble_from
        if since < 0.1:
            bus.position[JAW] = OPEN + 240 * since
        elif since > 1.5:
            bus.position[JAW] = was_at[JAW]

    for way in WAYS:
        bus = way([[*PLACE_A, OPEN], *carry()], bus_kind=box(trouble=is_bumped_open_then_jams, trouble_from=4))
        check_it_stopped(bus, [JAW], f"{way.__name__}, a jaw bumped open, then jammed", 9)
    print("A jaw that only came back from a bump hasn't shut on anything.")


def stop_when_the_jaw_crawls():
    for speed in (2, 3, 5, 10, 20):
        def crawls(bus, was_at):
            bus.position[JAW] = max(bus.position[JAW], was_at[JAW] - speed * TICKS_PER_DEGREE * bus.seconds_passed)

        bus = play(carry(), bus_kind=box(trouble=crawls, trouble_from=2.9))
        check_it_stopped(bus, [JAW], f"a jaw that shuts at {speed} degrees per second", CARRIED_FROM)

    def crawls_then_jams(bus, was_at):
        speed = 4.5 if bus.clock.t <= 4.3 else 0
        bus.position[JAW] = max(bus.position[JAW], was_at[JAW] - speed * TICKS_PER_DEGREE * bus.seconds_passed)

    for noise in range(3):
        bus = play(carry(), bus_kind=box(trouble=crawls_then_jams, trouble_from=3, noise_ticks=noise))
        check_it_stopped(bus, [JAW], f"a jaw that crawls, then jams, {noise} ticks of noise", CARRIED_FROM)

    def sticks_and_slips(bus, was_at):
        speed = 40 if (bus.clock.t - bus.trouble_from) % 0.8 < 0.1 else 0
        bus.position[JAW] = max(bus.position[JAW], was_at[JAW] - speed * TICKS_PER_DEGREE * bus.seconds_passed)

    for noise in range(3):
        bus = play(carry(), bus_kind=box(trouble=sticks_and_slips, trouble_from=3, noise_ticks=noise))
        check_it_stopped(bus, [JAW], f"a jaw that shuts in short bursts, {noise} ticks of noise", CARRIED_FROM + 1)
    print("A jaw that shuts far too slowly still stops a played move.")


def stop_when_the_jaw_jams_after_folding():
    def cannot_shut(bus, was_at):
        bus.position[JAW] = max(bus.position[JAW], REST[JAW])

    unfolded = [2400, 1700, 2000, 2000, 2400, OPEN]
    shut = [*REST[:JAW], SHUT]
    with on_pretend_servos(box(trouble=cannot_shut, trouble_from=0)):
        bus, _, _, text = test_drive_arm.run("slide", unfolded, [(0, REST), (6, shut), (9, [*PLACE_A, SHUT])], 12)
    assert "Stopped: gripper" in text, f"the folding counted as shutting on something: {text}"
    print("A jaw that shut only while the arm folded doesn't hold anything.")


def notice_a_motor_that_lets_go():
    def lets_go(bus, was_at):
        bus.position[JAW], bus.jaw_has_torque = was_at[JAW], False

    gentle = BOX_30_MM - round(4 * TICKS_PER_DEGREE)
    poses = [(0.1, PLACE_A, OPEN), (3, PLACE_A, gentle), (5, PLACE_A, SHUT), (5.4, PLACE_A, gentle), (6, PLACE_B, gentle), (8, PLACE_B, gentle)]
    samples = [(at, test_play_on_arm.angles([*place, jaw])) for at, place, jaw in poses]
    for at in (5.1, 5.15, 5.2, 5.25, 5.3, 5.35):
        with on_pretend_servos(box(trouble=lets_go, trouble_from=at)):
            bus = test_play_on_arm.run("play", REST, samples)[0]
        check_it_stopped(bus, [JAW], f"a motor that lets go at {at} s, as the jaw is told to press less", at + 0.3)
    for way in WAYS:
        bus = way(carry(), bus_kind=Box, reboot_at=CARRIED_FROM + 1)
        assert "servos restarted" in bus.output, bus.output
        assert bus.goals_after_reboot <= play_on_arm.CONTROL_HZ / 2, f"{bus.goals_after_reboot} goals for servos that restarted"
    raised = [1700, 1650, 2250, 2300, 3030, 2221]

    def wrist_lets_go(bus, was_at):
        bus.stiff.discard(JOINTS.index("wrist_roll"))

    for way in WAYS:
        bus = way([raised, raised], bus_kind=box(trouble=wrist_lets_go, trouble_from=4))
        assert "Back at rest." in bus.output and "servos restarted" not in bus.output, f"the other motors let go as well: {bus.output}"
    print("A jaw motor that lets go stops the arm, and servos that restarted get no more goals.")


def stop_when_the_jaw_jams_on_the_way_back_from_a_failed_fold():
    def cannot_shut(bus, was_at):
        if bus.position[JAW] >= 2200 or bus.cannot_shut:
            bus.cannot_shut = True
            bus.position[JAW] = max(bus.position[JAW], 2180)

    unfolded = [2400, 1700, 2000, 2000, 2400, SHUT]
    elbow_stops_at = 2900
    with on_pretend_servos(box(trouble=cannot_shut, trouble_from=0, cannot_shut=False)):
        bus, code, _ = test_play_on_arm.run(
            "fold", unfolded, test_play_on_arm.recording(REST), from_anywhere=True, wall=(2, elbow_stops_at)
        )
    assert code == 1 and "gripper" in bus.output.split("Putting it back where it was")[1], f"it went on: {bus.output}"
    print("On the way back from a fold that failed, a jammed jaw stops the arm.")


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
            if bus.far_behind_since is None and abs(bus.goal[joint] - bus.position[joint]) > bus.far_behind:
                bus.far_behind_since = bus.clock.t

        away = list(PLACE_A)
        away[joint] += 500 if joint != 2 else -500
        for way, far_behind, patience in ((play, 15, 0.25), (slide, 6, 1.5)):
            stops = []
            for shut in (round(gently), SHUT):
                moves = [[*PLACE_A, OPEN], [*PLACE_A, shut], [*away, shut], [*away, OPEN]]
                thing = box(trouble=cannot_move, trouble_from=CARRIED_FROM + 0.3, far_behind=far_behind * TICKS_PER_DEGREE, far_behind_since=None)
                bus = way(moves, bus_kind=thing)
                check_it_stopped(bus, [joint], f"{way.__name__}, jaw told {shut}", CARRIED_FROM + 3.5)
                waited = bus.stopped_at - bus.far_behind_since
                assert abs(waited - patience) <= 0.04, f"{way.__name__}, {JOINTS[joint]}: it waited {waited:.3f} s for a blocked joint"
                stops.append(bus.stopped_at)
            assert abs(stops[0] - stops[1]) <= 0.1, f"{way.__name__}, {JOINTS[joint]}: a hard grip changed when it stops: {stops}"
    print("Each other joint stops the arm at the same moment, however hard the jaw is told to shut.")


def keep_hold_of_a_thing_that_turns():
    def turns(bus, was_at):
        bus.width = 2400 - 6 * TICKS_PER_DEGREE

    def settles(bus, was_at):
        steps = min(int((bus.clock.t - bus.trouble_from) / 0.3), 2)
        bus.width = 2400 - steps * TICKS_PER_DEGREE

    def narrows(bus, was_at):
        bus.width = BOX_30_MM - min(2 * (bus.clock.t - bus.trouble_from), 4) * TICKS_PER_DEGREE

    def narrows_then_widens(bus, was_at):
        since = bus.clock.t - bus.trouble_from
        bus.width = BOX_30_MM - TICKS_PER_DEGREE * min(50 * since, max(6, 9 - 30 * (since - 0.18)))

    for way in WAYS:
        bus = way(carry(), bus_kind=box(trouble=narrows_then_widens, trouble_from=CARRIED_FROM + 1))
        check_it_presses_gently(bus, f"{way.__name__}, a thing that gets narrower, then wider")
        bus = way(carry(2090), bus_kind=box(trouble=narrows, trouble_from=CARRIED_FROM + 1))
        check_it_presses_gently(bus, f"{way.__name__}, a thing that gets slowly narrower")
        check_the_thing_stays(bus, f"{way.__name__}, a thing that gets slowly narrower")
        bus = way(carry(), bus_kind=box(width=2400, trouble=turns, trouble_from=CARRIED_FROM + 1))
        check_it_was_carried(bus, f"{way.__name__}, the thing turned to its narrow side")
        bus = way(carry(), bus_kind=box(width=2400, trouble=settles, trouble_from=CARRIED_FROM))
        check_it_was_carried(bus, f"{way.__name__}, the thing shifted a little, twice")
    print("When the thing turns in the jaw and gets narrower, the jaw follows and still holds it.")


def believe_no_single_reading_of_the_jaw():
    def notes_how_wide_it_gets(bus, was_at):
        if bus.clock.t < PUT_DOWN_AT - 0.1:
            bus.widest_while_held = max(bus.widest_while_held, bus.position[JAW])

    for way, wrong in itertools.product(WAYS, (BOX_30_MM + 120, BOX_30_MM - 120, 3493, 4095, 0)):
        what = f"{way.__name__}, one reading of {wrong}"
        thing = box(misread_at=CARRIED_FROM + 2, misread_as=wrong, trouble=notes_how_wide_it_gets, trouble_from=CARRIED_FROM + 1, widest_while_held=0)
        bus = way(carry(BOX_30_MM - 45), bus_kind=thing)
        check_it_was_carried(bus, what)
        assert bus.widest_while_held <= BOX_30_MM + 2, f"{what}: the jaw opened to {bus.widest_while_held:.0f} on the way"
    print("One wrong reading of the jaw doesn't make it let go.")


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
        for stopped in ({"quit_at": 5.5} if way == slide else {"ctrl_c_at": [5.5]}, {"silent": (5.5, 5.86)}):
            bus = way(carry(2150), bus_kind=Box, **stopped)
            check_the_thing_stays(bus, f"{way.__name__}, stopped where it was taken, {stopped}")
            check_it_presses_gently(bus, f"{way.__name__}, stopped where it was taken, {stopped}")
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


def put_back_what_springs_back():
    def turns(bus, was_at):
        bus.width = BOX_30_MM + round(2 * TICKS_PER_DEGREE)

    for way in WAYS:
        for name, thing in (
            ("a soft thing", box(softness=0.6)),
            ("a thing that turned in it", box(trouble=turns, trouble_from=2.5)),
        ):
            for seconds in (1, SECONDS_PER_MOVE):
                bus = way(carry()[:3], seconds, bus_kind=thing)
                what = f"{way.__name__}, stopped while it holds {name}, {seconds} s for each move"
                check_the_thing_stays(bus, what)
                assert play_on_arm.farthest(bus.thing, PLACE_A) <= REACH_TICKS, f"{what}: it let go of it on the way"
        hardly_open = [*ABOVE_B, BOX_30_MM + 20]
        bus = way([*carry(BOX_30_MM - 100)[:3], hardly_open], bus_kind=Box)
        check_the_thing_stays(bus, f"{way.__name__}, hardly opened")
        assert not bus.taken_from and "Putting it back" not in bus.output, f"{way.__name__}: a jaw that let go still counts as holding"
    print("What springs back or turns in the jaw still counts as held, and goes back to A. What it let go of doesn't.")


def main():
    carry_a_30_mm_box()
    carry_a_sponge()
    carry_with_a_jaw_that_lags()
    stop_when_the_jaw_is_jammed()
    stop_when_the_jaw_jams_after_a_bump()
    stop_when_the_jaw_crawls()
    stop_when_the_jaw_jams_after_folding()
    stop_when_the_jaw_jams_on_the_way_back_from_a_failed_fold()
    notice_a_motor_that_lets_go()
    stop_when_the_thing_is_fixed()
    stop_for_every_other_joint_as_before()
    keep_hold_of_a_thing_that_turns()
    believe_no_single_reading_of_the_jaw()
    lose_the_thing_on_the_way()
    lose_contact_while_it_holds()
    do_not_fold_around_a_thing()
    put_back_what_springs_back()
    carry_anything()
    print("\nAll checks passed: a jaw that holds something is not stuck, and a jammed one is.")


if __name__ == "__main__":
    main()
