#!/usr/bin/env python3
import argparse
import collections
import contextlib
import dataclasses
import itertools
import json
import math
import pathlib
import select
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np

from play_on_arm import (
    CONTACT_SECONDS,
    CONTROL_HZ,
    MAX_DROPOUTS,
    RETURN_TRIES,
    SETTLE_TICKS,
    TICKS_PER_DEGREE,
    WAITING_LAG_TICKS,
    Blocked,
    NeverFailingOutput,
    PatientDriver,
    ServosRestarted,
    StopRequests,
    at_rest,
    farthest,
    farthest_off,
    glide_path,
    in_position_mode,
    release,
    rest_pose,
    supply_summary,
    switch_motors_on,
    to_angles,
    to_ticks,
)
from stream_angles import HOST, JOINTS, PORT, REFERENCE_CALIBRATION, find_port, format_sample, open_bus, recording_header
from table_touches import (
    FOUND,
    JOINT_MAP,
    SIMULATOR,
    TOUCH_MM,
    ArmShape,
    Fit,
    Spot,
    fit,
    gaps,
    prior,
    read_joint_map,
    slopes,
)

READY = Spot(pan=15, radius=200, lean=20, roll=0)
READY_MM = 140
SPOTS = [
    Spot(15, 200, 10, 0),
    Spot(45, 200, 10, 0),
    Spot(30, 180, 30, 0),
    Spot(0, 180, 30, 0),
    Spot(15, 240, 60, 0),
    Spot(45, 240, 60, 0),
    Spot(0, 240, 60, 0),
    Spot(0, 280, 30, 0),
    Spot(30, 320, 40, 0),
    Spot(15, 160, 20, 0),
]
CHECK_SPOTS = [Spot(40, 130, 10, 0), Spot(10, 320, 60, 0)]
UNSURE = (1.7, 0.6, 0.9)
UNSURE_WITHOUT_END_STOPS = (3.0, 3.0, 5.0)
FIXED = 1e-3
TAPS = pathlib.Path(__file__).resolve().parent / "taps"

TRAVEL_DEGREES_PER_SECOND = 25
APPROACH_MM_PER_SECOND = 15
TAP_MM_PER_SECOND = 10
TRAVEL_MM = 100
SDS_TO_EXPECT = 3.5
CLOSER_MM = 12
MOST_MM_BELOW_TABLE = 65
MOST_DEGREES_BEHIND_IN_TAP = 6
MOST_DEGREES_BEHIND_ON_THE_WAY = 9
STARTING_STEPS = 36
FEEL_STEPS = 24
TOUCHED_SHARE = 0.45
GIVES_WAY_STEPS = 90
GIVES_WAY_MM = 4.5
GIVES_WAY_IN_ALL_MM = 8
SLOW_RISE_STEPS = 90
RISE_TIMES_FASTER = 2
BEHIND_TICKS = round(2 * TICKS_PER_DEGREE)
PULLED_BACK_TICKS = round(1 * TICKS_PER_DEGREE)
MOST_SDS_OFF = 2.5
TAPS_TO_BE_SURER = 6
MOST_DEGREES_OFF_THEN = 3
FEWEST_TO_COMPARE = 3
MISFIT_SDS = 5
LOWEST_VOLTS = 4.2
STEPS_OF_LOW_VOLTS = 6


class TapsFailed(Exception):
    pass


class StopAsked(Exception):
    pass


@dataclasses.dataclass
class Touch:
    spot: Spot
    ticks: list[int]
    pose: np.ndarray
    expected_mm: float
    unsure_mm: float


class CarefulDriver(PatientDriver):
    def __init__(self, bus, calibration: dict, stop: StopRequests, udp_port: int = PORT) -> None:
        super().__init__(bus, calibration, udp_port, patient=False)
        self.stop = stop
        self.most_degrees_behind = None
        self.steps_of_low_volts = 0
        self.trace = []

    def return_speed(self) -> float:
        return TRAVEL_DEGREES_PER_SECOND

    def let_go_if_asked_twice(self) -> None:
        if self.stop.presses >= 2:
            raise KeyboardInterrupt

    def wait_for_contact(self) -> None:
        deadline = time.perf_counter() + CONTACT_SECONDS
        while True:
            self.let_go_if_asked_twice()
            try:
                torque = self.bus.sync_read("Torque_Enable", normalize=False)
                break
            except ConnectionError:
                if time.perf_counter() >= deadline:
                    raise
                time.sleep(0.1)
        if not all(torque.values()):
            raise ServosRestarted
        self.next_step = time.perf_counter()

    def send_once(self, pose: list[int], due: list[int] | None = None) -> None:
        self.let_go_if_asked_twice()
        super().send_once(pose, due)
        self.trace.append((round(time.perf_counter(), 4), list(pose), list(self.measured), self.volts))
        if self.most_degrees_behind is None:
            return
        lag, joint = farthest_off(self.measured, due or pose)
        if lag > self.most_degrees_behind * TICKS_PER_DEGREE:
            raise Blocked(f"{joint} is {lag / TICKS_PER_DEGREE:.0f} degrees behind its goal")
        self.steps_of_low_volts = self.steps_of_low_volts + 1 if self.volts < LOWEST_VOLTS else 0
        if self.steps_of_low_volts >= STEPS_OF_LOW_VOLTS:
            raise Blocked(f"the supply is down to {self.volts:.1f} V")


class Zeros:
    def __init__(self, calibration: dict, joint_map: pathlib.Path, unsure: tuple[float, float, float]) -> None:
        self.calibration, self.joint_map = calibration, joint_map
        self.scales, self.offsets = read_joint_map(joint_map)
        self.shape = ArmShape()
        self.unsure = prior(unsure)
        self.found = Fit(np.zeros(7), self.unsure, 0.0, np.zeros(0), np.diag(self.unsure**2))

    def pose_of(self, ticks: list[int]) -> np.ndarray:
        values = np.array(to_angles(ticks, self.calibration))
        values[:5] = np.degrees(values[:5])
        return self.offsets + self.scales * values

    def ticks_of(self, pose: np.ndarray) -> list[int]:
        values = (pose - self.offsets) / self.scales
        values[:5] = np.radians(values[:5])
        ticks = to_ticks(list(values), self.calibration)
        if np.abs(self.pose_of(ticks) - pose).max() > 0.5:
            raise TapsFailed("A planned pose lies beyond the ends of the calibration.")
        return ticks

    def heights(self, *poses: list[int]) -> np.ndarray:
        return gaps(self.shape, np.array([self.pose_of(ticks) for ticks in poses]), self.found.off)

    def way_down(self, spot: Spot, heights: np.ndarray) -> np.ndarray:
        jaw = self.pose_of(to_ticks([0] * 6, self.calibration))[-1]
        poses = self.shape.way_down(spot, heights, jaw)
        if poses is None:
            raise TapsFailed(f"The arm cannot come straight down at {words(spot)}.")
        poses[:, 1:5] -= self.found.off[:4]
        return poses

    def learn(self, touches: list[Touch]) -> None:
        self.found = fit(self.shape, np.array([touch.pose for touch in touches]), self.unsure)


def words(spot: Spot) -> str:
    return f"{spot.radius / 10:.0f} cm from the shoulder, {spot.pan:.0f} degrees to the right"


@dataclasses.dataclass
class Tap:
    spot: Spot
    hover: list[int]
    approach: list[list[int]]
    down: list[list[int]]
    unsure_mm: float


def plan_tap(zeros: Zeros, spot: Spot) -> Tap:
    levels = np.linspace(TRAVEL_MM + 10, -MOST_MM_BELOW_TABLE - 10, 60)
    poses = zeros.way_down(spot, levels)
    above = gaps(zeros.shape, poses, zeros.found.off)
    at_table = poses[[np.abs(above).argmin()]]
    slope = slopes(zeros.shape, at_table, zeros.found.off)[0]
    unsure = math.sqrt(slope @ zeros.found.covariance @ slope + TOUCH_MM**2)
    top = min(TRAVEL_MM, SDS_TO_EXPECT * unsure + CLOSER_MM)
    bottom = -min(MOST_MM_BELOW_TABLE, SDS_TO_EXPECT * unsure)

    def between(start: float, end: float, speed: float) -> list[list[int]]:
        steps = max(1, math.ceil((start - end) / speed * CONTROL_HZ))
        wanted = np.linspace(start, end, steps + 1)
        columns = [np.interp(-wanted, -above, poses[:, joint]) for joint in range(len(JOINTS))]
        return [zeros.ticks_of(pose) for pose in np.stack(columns, 1)]

    approach = between(TRAVEL_MM, top, APPROACH_MM_PER_SECOND)
    return Tap(spot, approach[0], approach, between(top, bottom, TAP_MM_PER_SECOND), unsure)


def enter_pressed() -> bool:
    with contextlib.suppress(OSError, ValueError):
        return bool(select.select([sys.stdin], [], [], 0)[0]) and b"\n" in sys.stdin.buffer.raw.read(4096)
    return False


def pulled_back(steps: list[tuple], here: list[int]) -> tuple[str, int] | None:
    if not steps:
        return None
    goals, readings = (np.array([step[column] for step in steps]) for column in (1, 2))
    for joint, name in enumerate(JOINTS):
        if abs(goals[-1, joint] - here[joint]) < BEHIND_TICKS:
            continue
        ahead = np.sign(goals[-1, joint] - here[joint])
        goal, reading = ahead * (goals[:, joint] - here[joint]), ahead * (readings[:, joint] - here[joint])
        goal_went_back = goal - np.minimum.accumulate(goal[::-1])[::-1]
        back = int((np.minimum(reading, goal) - goal_went_back).max())
        if back >= PULLED_BACK_TICKS:
            return name, back
    return None


class Walker:
    def __init__(self, driver: CarefulDriver, home: list[int], stop: StopRequests) -> None:
        self.driver, self.stop = driver, stop
        self.track, self.was_at = [home], [home]
        self.steps_until_it_hung = self.pulled = None

    def stop_if_asked(self) -> None:
        if self.stop.presses:
            raise StopAsked

    def go(self, pose: list[int]) -> None:
        self.stop_if_asked()
        self.track.append(pose)
        self.was_at.append(self.driver.measured)
        self.driver.send(pose)

    def glide(self, end: list[int]) -> None:
        for pose in glide_path(self.track[-1], end, TRAVEL_DEGREES_PER_SECOND):
            self.go(pose)

    def back_to(self, place: int, every: int = 1) -> None:
        while len(self.track) > place + 1:
            self.stop_if_asked()
            end = max(place + 1, len(self.track) - every)
            self.driver.send(self.track[end - 1])
            del self.track[end:], self.was_at[end:]

    def hold_still_until_freed(self, joint: str, ticks: int) -> None:
        print(
            f"\nSomething pulled {joint} back by {ticks / TICKS_PER_DEGREE:.0f} degrees, perhaps a cable or the table. The arm holds still there.\n"
            "Free what is caught, then press Enter, and the arm goes back to rest. Ctrl-C twice lets go at once: hold the arm first.",
            flush=True,
        )
        while enter_pressed():
            pass
        here = self.driver.measured
        while not enter_pressed():
            try:
                self.driver.send_once(here)
            except ConnectionError:
                self.driver.wait_for_contact()

    def rest_then_go_back_through_where_it_was(self) -> None:
        self.steps_until_it_hung = self.steps_until_it_hung or list(self.driver.trace)
        self.pulled = self.pulled or pulled_back(self.steps_until_it_hung, self.driver.measured)
        self.driver.rest_motors()
        self.pulled = self.pulled or pulled_back(self.steps_until_it_hung, self.driver.measured)
        if self.pulled:
            self.hold_still_until_freed(*self.pulled)
        self.steps_until_it_hung = self.pulled = None
        here = self.driver.measured
        self.track = self.was_at[:1]
        for before, after in itertools.pairwise([*self.was_at, here]):
            self.track += glide_path(before, after, TRAVEL_DEGREES_PER_SECOND)
        self.was_at = list(self.track)

    def back_to_rest(self, lost_contact: bool) -> None:
        driver = self.driver
        driver.most_degrees_behind, driver.patient, driver.steps_behind = None, True, 0
        dropouts, times_stuck = int(lost_contact), 0
        is_sure_of_contact = False
        self.pulled = pulled_back(driver.trace, driver.measured)
        is_stuck = self.pulled is not None or farthest(driver.measured, self.track[-1]) > WAITING_LAG_TICKS
        while True:
            try:
                if not is_sure_of_contact:
                    driver.wait_for_contact()
                    is_stuck = is_stuck or farthest(driver.read(), self.track[-1]) > WAITING_LAG_TICKS
                    is_sure_of_contact = True
                    if lost_contact:
                        print("The servos are answering again and still holding the arm.")
                if is_stuck:
                    self.rest_then_go_back_through_where_it_was()
                    is_stuck = False
                if len(self.track) == 1:
                    driver.wait_for_arrival(self.track[0])
                    return
                driver.send(self.track[-2])
                self.track.pop(), self.was_at.pop()
            except ConnectionError:
                dropouts += 1
                if dropouts > MAX_DROPOUTS:
                    raise
                lost_contact, is_sure_of_contact = True, False
            except Blocked:
                times_stuck += 1
                if times_stuck >= RETURN_TRIES:
                    raise
                is_stuck = True


def feel(walker: Walker, zeros: Zeros, tap: Tap) -> Touch:
    driver = walker.driver
    lags = collections.deque(maxlen=GIVES_WAY_STEPS)
    asked = collections.deque(maxlen=FEEL_STEPS + 1)
    for way, in_the_air in ((tap.approach, True), (tap.down, False)):
        lags.clear()
        asked.clear()
        least = math.inf
        for step, goal in enumerate(way):
            walker.go(goal)
            if step < STARTING_STEPS:
                continue
            goal_mm, tip_mm = zeros.heights(goal, driver.measured)
            lags.append(tip_mm - goal_mm)
            least = min(least, lags[-1])
            asked.append(goal_mm)
            if len(asked) <= FEEL_STEPS:
                continue
            went_down = asked[0] - asked[-1]
            fell_behind = lags[-1] - lags[-1 - FEEL_STEPS]
            if fell_behind > TOUCHED_SHARE * went_down:
                if in_the_air:
                    raise TapsFailed(f"Something is in the way {tip_mm:.0f} mm above the table, {words(tap.spot)}.")
                return Touch(tap.spot, list(driver.measured), zeros.pose_of(driver.measured), float(tip_mm), tap.unsure_mm)
            if not in_the_air and (lags[-1] - min(lags) > GIVES_WAY_MM or lags[-1] - least > GIVES_WAY_IN_ALL_MM):
                raise TapsFailed(
                    f"Something gives way under the gripper, {words(tap.spot)}: a soft table, or the arm lifts its own base."
                )
    raise TapsFailed(f"No table down to {-zeros.heights(tap.down[-1])[0]:.0f} mm below where it should be, {words(tap.spot)}.")


def tap_at(walker: Walker, zeros: Zeros, spot: Spot) -> Touch:
    driver = walker.driver
    tap = plan_tap(zeros, spot)
    ready = len(walker.track) - 1
    driver.most_degrees_behind = MOST_DEGREES_BEHIND_ON_THE_WAY
    walker.glide(tap.hover)
    hover = len(walker.track) - 1
    driver.most_degrees_behind = MOST_DEGREES_BEHIND_IN_TAP
    touch = feel(walker, zeros, tap)
    driver.most_degrees_behind = MOST_DEGREES_BEHIND_ON_THE_WAY
    top_of_tap = hover + len(tap.approach)
    walker.back_to(max(top_of_tap, len(walker.track) - 1 - SLOW_RISE_STEPS))
    walker.back_to(top_of_tap, every=RISE_TIMES_FASTER)
    walker.back_to(hover)
    walker.back_to(ready)
    return touch


def most_misfit(count: int) -> float:
    return count + MISFIT_SDS * math.sqrt(2 * count)


def check_the_fit(touches: list[Touch], found: Fit, unsure: np.ndarray) -> None:
    if len(touches) >= FEWEST_TO_COMPARE and found.misfit > most_misfit(len(touches)):
        worst = int(np.abs(found.gaps).argmax())
        raise TapsFailed(
            f"The {len(touches)} touches don't fit together: the one {words(touches[worst].spot)} is {abs(found.gaps[worst]):.0f} mm off."
            " Something may lie on the table, the table may be uneven, or a joint slipped."
        )
    for joint, off, sd in zip(FOUND, found.off, unsure):
        if abs(off) > MOST_SDS_OFF * sd:
            raise TapsFailed(f"{joint} seems to be {abs(off):.0f} degrees off, further than the way was checked for. Or something lies on the table.")


def asked_poses(zeros: Zeros, home: list[int], spots: list[Spot]) -> tuple[list[list[int]], list[list[int]], list[list[int]]]:
    ready = zeros.ticks_of(zeros.way_down(READY, np.array([READY_MM]))[0])
    unfolding, above, down = [home, *glide_path(home, ready, TRAVEL_DEGREES_PER_SECOND)], [], []
    for spot in spots:
        tap = plan_tap(zeros, spot)
        above += [ready, *glide_path(ready, tap.hover, TRAVEL_DEGREES_PER_SECOND)]
        down += tap.approach + tap.down
    return unfolding, above, down


def ask_simulator(program: pathlib.Path, zeros: Zeros, question: str, poses: list[list[float]]) -> None:
    with tempfile.TemporaryDirectory() as folder:
        file = pathlib.Path(folder) / "planned way.txt"
        lines = [f"{format_sample(number, number / CONTROL_HZ, pose)} 0.000\n" for number, pose in enumerate(poses)]
        file.write_text(recording_header("# planned\n", zeros.calibration) + "".join(lines))
        try:
            answer = subprocess.run([str(program), "--joint-map", str(zeros.joint_map), question, str(file)], capture_output=True, text=True, timeout=120)
        except OSError as error:
            raise TapsFailed(f"The simulator cannot say whether the way is free: {error}. Build it first.") from error
    if answer.returncode:
        raise TapsFailed(f"The simulator says the way is not free: {(answer.stdout + answer.stderr).strip()}")


def check_the_way(zeros: Zeros, home: list[int], spots: list[Spot], program: pathlib.Path) -> None:
    unfolding, above, down = asked_poses(zeros, home, spots)
    start = zeros.heights(home)[0]
    if zeros.heights(*unfolding, *above).min() < start - 2:
        raise TapsFailed("On its way over the table the gripper would come lower than it lies now.")
    ask_simulator(program, zeros, "--check-table", [to_angles(pose, zeros.calibration) for pose in unfolding + above])
    poses = [to_angles(pose, zeros.calibration) for pose in unfolding + above + down[::4]]
    columns = [JOINTS.index(joint) for joint in FOUND]
    for number, spot in enumerate(spots):
        _, above, down = asked_poses(zeros, home, [spot])
        most_off = MOST_SDS_OFF * zeros.unsure[: len(FOUND)]
        if number >= TAPS_TO_BE_SURER:
            most_off = np.minimum(most_off, MOST_DEGREES_OFF_THEN)
        for signs in itertools.product((-1, 1), repeat=len(FOUND)):
            wrong = np.array([to_angles(pose, zeros.calibration) for pose in above[::8] + down[::4]])
            wrong[:, columns] += np.radians(signs * most_off)
            poses += wrong.tolist()
    ask_simulator(program, zeros, "--check-self", poses)


@dataclasses.dataclass
class Result:
    alone: Fit
    both: Fit
    misses_before: np.ndarray
    misses_now: np.ndarray

    def predicts_better(self) -> bool:
        return float((self.misses_now**2).sum()) < float((self.misses_before**2).sum())


def compare(zeros: Zeros, touches: list[Touch], checks: list[Touch]) -> Result:
    used, unseen = (np.array([touch.pose for touch in group]) for group in (touches, checks))
    zeros_as_before = prior((FIXED, FIXED, FIXED))
    before = fit(zeros.shape, used, zeros_as_before)
    return Result(
        fit(zeros.shape, used, prior(UNSURE_WITHOUT_END_STOPS)),
        zeros.found,
        gaps(zeros.shape, unseen, before.off),
        gaps(zeros.shape, unseen, zeros.found.off),
    )


def report(zeros: Zeros, result: Result) -> bool:
    print("\nOffsets for joint_map.txt, in degrees; ± holds 19 times out of 20. Nothing has been changed in the file.")
    print(f"{'':15s}{'before':>16s}{'taps alone':>16s}{'both together':>16s}")
    apart = []
    for k, joint in enumerate(FOUND):
        offset, before_unsure = zeros.offsets[JOINTS.index(joint)], zeros.unsure[k]
        columns = [(offset, before_unsure)] + [(offset + found.off[k], found.unsure[k]) for found in (result.alone, result.both)]
        print(f"{joint:15s}" + "".join(f"{value:9.1f} ± {2 * unsure:3.1f} " for value, unsure in columns))
        if abs(result.alone.off[k]) > 2 * math.hypot(before_unsure, result.alone.unsure[k]):
            apart.append(joint)
    for name, misses in (("before", result.misses_before), ("new", result.misses_now)):
        print(f"The two touches kept aside, with the zeros {name}: {misses[0]:+.1f} mm near the arm, {misses[1]:+.1f} mm far from it.")
    if apart:
        print(f"Keep the zeros before: {' and '.join(apart)} differ from the taps by more than the two uncertainties allow.")
    elif not result.predicts_better():
        print("Keep the zeros before: the new ones don't predict the two touches better.")
    else:
        print("The new zeros predict the two touches better, and agree with the ones before within the uncertainties.")
    return not apart and result.predicts_better()


def save(zeros: Zeros, driver: CarefulDriver, touches: list[Touch]) -> None:
    TAPS.mkdir(exist_ok=True)
    path = TAPS / time.strftime("%Y%m%d-%H%M%S.json")
    path.write_text(json.dumps({
        "calibration": zeros.calibration,
        "offsets": zeros.offsets.tolist(),
        "unsure": zeros.unsure.tolist(),
        "touches": [{"spot": dataclasses.asdict(touch.spot), "ticks": touch.ticks, "above_expected_mm": touch.expected_mm} for touch in touches],
        "columns_of_steps": ["seconds", "goal ticks", "measured ticks", "volts"],
        "steps": driver.trace,
    }))
    print(f"Saved what the joints did in {path}")


def tap_everywhere(walker: Walker, zeros: Zeros, only_one: bool, touches: list[Touch]) -> bool:
    walker.driver.most_degrees_behind = MOST_DEGREES_BEHIND_ON_THE_WAY
    walker.glide(zeros.ticks_of(zeros.way_down(READY, np.array([READY_MM]))[0]))
    for number, spot in enumerate(SPOTS[:1] if only_one else SPOTS + CHECK_SPOTS, 1):
        if number > TAPS_TO_BE_SURER and MOST_SDS_OFF * zeros.found.unsure[: len(FOUND)].max() > MOST_DEGREES_OFF_THEN:
            raise TapsFailed(f"The {number - 1} touches don't say well enough where the zeros are to go closer to the base.")
        touches.append(tap_at(walker, zeros, spot))
        print(f"Touch {number}: {words(spot)}, {touches[-1].expected_mm:+.1f} mm from where the table should be.", flush=True)
        if number <= len(SPOTS):
            zeros.learn(touches)
            check_the_fit(touches, zeros.found, zeros.unsure)
            walker.driver.wait_for_contact()
    return True


def run(
    bus, calibration: dict, zeros: Zeros, only_one: bool, udp_port: int = PORT, simulator: pathlib.Path = SIMULATOR / "build" / "simulator"
) -> int:
    stop = StopRequests()
    old_handler = signal.getsignal(signal.SIGINT)
    motors_on = finished = False
    driver, touches = None, []
    try:
        if not in_position_mode(bus):
            return 1
        print(
            "Fold the arm into its rest position. The table must be empty and reach 36 cm ahead of the arm, 20 cm to its right and"
            " 5 cm to its left. Clamp the base, or it tips over. Keep your hands off."
        )
        if input("Type yes to start (Ctrl-C sends it back to rest; Ctrl-C twice lets go at once)... ").strip().lower() != "yes":
            raise KeyboardInterrupt
        driver = CarefulDriver(bus, calibration, stop, udp_port)
        home = driver.read()
        driver.volts_before_start = driver.read_volts()
        if not at_rest(home, calibration):
            print("The arm is not in its rest position. Fold it all the way down and run this again.", file=sys.stderr)
            return 1
        check_the_way(zeros, home, SPOTS + CHECK_SPOTS, simulator)
        checked_from, home = home, driver.read()
        if farthest(home, checked_from) > SETTLE_TICKS:
            raise TapsFailed("The arm was moved while the simulator checked the way.")
        motors_on = True
        switch_motors_on(bus, home, stop)
        walker = Walker(driver, home, stop)
        lost_contact = False
        try:
            finished = tap_everywhere(walker, zeros, only_one, touches)
        except StopAsked:
            print("\nStopping early.")
        except (TapsFailed, Blocked) as error:
            print(f"\nStopped: {error}", file=sys.stderr)
        except ConnectionError:
            print("\nStopped: the servos stopped answering.", file=sys.stderr)
            lost_contact = True
        except ServosRestarted:
            raise
        except Exception as error:
            print(f"\nStopped by a fault in this program: {type(error).__name__}: {error}", file=sys.stderr)
        print("Going back to rest...")
        walker.back_to_rest(lost_contact)
        print("Back at rest.")
    except TapsFailed as error:
        print(f"The arm was not moved. {error}", file=sys.stderr)
    except (KeyboardInterrupt, EOFError):
        finished = False
        print("\nLetting go of the arm now." if motors_on else "\nCancelled; the arm was not moved.")
    except ServosRestarted:
        finished = False
        print("\nThe servos restarted, which makes them let go of the arm. That is what a dip in their supply voltage does.", file=sys.stderr)
    except Blocked as error:
        finished = False
        print(f"\nCould not get back to rest: {error}. Letting go of the arm now.", file=sys.stderr)
    except (ConnectionError, OSError):
        finished = False
        print("\nThe servos are not answering, so the arm cannot be driven back to rest.", file=sys.stderr)
    finally:
        if motors_on:
            release(bus)
        else:
            bus.disconnect(disable_torque=False)
        signal.signal(signal.SIGINT, old_handler)
    if motors_on:
        print(supply_summary(driver))
        save(zeros, driver, touches)
    if not finished:
        print("No zeros were found.")
        return 1
    if only_one:
        return 0
    return 0 if report(zeros, compare(zeros, touches[: len(SPOTS)], touches[len(SPOTS) :])) else 1


def main() -> int:
    parser = argparse.ArgumentParser(
        allow_abbrev=False,
        description="Let the real SO-101 tap the table to find the zeros of its shoulder lift, elbow and wrist flex. Without --live it only checks the way."
    )
    parser.add_argument("--live", action="store_true", help="move the real arm")
    parser.add_argument("--one", action="store_true", help="only one tap, in the middle of the table")
    parser.add_argument("--joint-map", type=pathlib.Path, default=JOINT_MAP, help="the zeros to start from (default: simulator/joint_map.txt)")
    parser.add_argument(
        "--unsure", type=float, nargs=3, default=UNSURE, metavar=("LIFT", "ELBOW", "FLEX"),
        help="how far off these may be, as one standard deviation in degrees (default: %(default)s)",
    )
    parser.add_argument("--port", help="serial port of the arm (default: auto-detect)")
    parser.add_argument("--udp-port", type=int, default=PORT, help=f"UDP port on {HOST} the simulator listens on (default: {PORT})")
    args = parser.parse_args()
    if min(args.unsure) <= 0:
        parser.error("--unsure takes three numbers above 0")
    if not args.live:
        zeros = Zeros(REFERENCE_CALIBRATION, args.joint_map, tuple(args.unsure))
        try:
            check_the_way(zeros, rest_pose(REFERENCE_CALIBRATION), SPOTS + CHECK_SPOTS, SIMULATOR / "build" / "simulator")
        except TapsFailed as error:
            sys.exit(str(error))
        print("The way is free as far as the simulator can say. Nothing was moved.")
        return 0
    try:
        bus, calibration = open_bus(args.port or find_port(), handshake=True)
    except (ConnectionError, RuntimeError) as error:
        sys.exit(f"Could not reach all six servos: {error}\nCheck power and cables, and that nothing else is using the arm.")
    sys.stdout, sys.stderr = NeverFailingOutput(sys.stdout), NeverFailingOutput(sys.stderr)
    return run(bus, calibration, Zeros(calibration, args.joint_map, tuple(args.unsure)), args.one, args.udp_port)


if __name__ == "__main__":
    sys.exit(main())
