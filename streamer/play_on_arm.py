#!/usr/bin/env python3
import argparse
import bisect
import datetime
import json
import math
import pathlib
import signal
import socket
import sys
import time

from stream_angles import (
    HOST,
    JOINTS,
    MEASURED_WITH,
    PORT,
    RECORDINGS,
    REST,
    find_port,
    format_sample,
    load_session,
    tick_shift,
    open_bus,
    reference_ends,
)

TICKS_PER_DEGREE = 4096 / 360
CONTROL_HZ = 60
PLAY_SPEED = 120
GLIDE_SPEED = 45
RETURN_SPEED = 60
ARRIVE_SPEED = 10
MARGIN_TICKS = 20
REST_TOLERANCE_TICKS = round(6 * TICKS_PER_DEGREE)
FAR_START_TICKS = round(15 * TICKS_PER_DEGREE)
SHORTCUT_TICKS =round(2 * TICKS_PER_DEGREE)
MAX_LAG_TICKS = round(15 * TICKS_PER_DEGREE)
MAX_LAG_STEPS = CONTROL_HZ // 4
CONTACT_SECONDS = 2
RELEASE_SECONDS = 3
CUTOFF_VOLTS = 4.0
POSITION_MODE = 0
PACKET_RETRIES = 3
FOLD_SPEED = 30
WAITING_LAG_TICKS = round(6 * TICKS_PER_DEGREE)
STALL_SECONDS = 1.5
STALL_TICKS = 3
WAITING_VOLTS = 4.2
MAX_SAG_WAIT_SECONDS = 1.0
RETURN_TRIES = 3
REST_MOTORS_SECONDS = 1.5
SETTLE_TICKS = 6
MAX_ARRIVAL_SECONDS = 3.0
LIVE = False


class Blocked(Exception):
    pass


class ServosRestarted(Exception):
    pass


def may_move_arm(path: pathlib.Path) -> bool:
    if not path.is_file():
        return True
    has_samples = has_world = False
    tied_arm, makers_of_arm = None, {}
    with path.open() as file:
        for line in file:
            has_samples = has_samples or bool(line.strip()) and not line.startswith("#")
            if not line.startswith("#w "):
                continue
            has_world = True
            words = line.split()
            if len(words) < 2 or words[1] not in ("tied", "made_by"):
                continue
            if words[1] == "tied" and len(words) == 4:
                tied_arm = words[3]
            elif words[1] == "made_by" and len(words) == 5:
                makers_of_arm.setdefault(words[3], set()).add(words[4])
            else:
                return False
    return not has_world or has_samples and bool(makers_of_arm.get(tied_arm)) and makers_of_arm[tied_arm] <= {"hand", "sliders"}


class Quiet:
    def __init__(self, stream) -> None:
        self.stream = stream

    def write(self, text: str) -> int:
        try:
            return self.stream.write(text)
        except (OSError, ValueError):
            return len(text)

    def flush(self) -> None:
        try:
            self.stream.flush()
        except (OSError, ValueError):
            pass


class StopRequests:
    presses = 0

    def __call__(self, signum, frame) -> None:
        # Raising an exception here instead could cut a packet to the servos in half.
        self.presses += 1


def to_ticks(values: list[float], calibration: dict) -> list[int]:
    pose = []
    for joint, value in zip(JOINTS, values):
        low, high = reference_ends(joint, calibration)
        if joint == "gripper":
            ticks = low + value * (high - low)
        else:
            ticks = (low + high) / 2 + math.degrees(value) * 4095 / 360
        pose.append(ticks)
    return clamp_to_range(pose, calibration)


def clamp_to_range(pose: list[float], calibration: dict) -> list[int]:
    return [
        round(min(max(ticks, calibration[joint]["range_min"] + MARGIN_TICKS), calibration[joint]["range_max"] - MARGIN_TICKS))
        for joint, ticks in zip(JOINTS, pose)
    ]


def convert_ticks(pose: list[int], before: dict, now: dict) -> list[int]:
    return clamp_to_range([ticks + tick_shift(before[joint], now[joint]) for joint, ticks in zip(JOINTS, pose)], now)


def to_angles(ticks: list[int], calibration: dict) -> list[float]:
    values = []
    for joint, position in zip(JOINTS, ticks):
        low, high = reference_ends(joint, calibration)
        if joint == "gripper":
            values.append((position - low) / (high - low))
        else:
            values.append(math.radians((position - (low + high) / 2) * 360 / 4095))
    return values


def step_toward(pose: list[int], target: list[int], max_step: int) -> list[int]:
    return [position + min(max(goal - position, -max_step), max_step) for position, goal in zip(pose, target)]


def step_for(degrees_per_second: float) -> int:
    return max(1, round(degrees_per_second * TICKS_PER_DEGREE / CONTROL_HZ))


def farthest(a: list[int], b: list[int]) -> int:
    return max(abs(x - y) for x, y in zip(a, b))


def build_track(home: list[int], targets: list[list[int]], offsets: list[float], speed: float) -> list[list[int]]:
    glide_seconds = farthest(home, targets[0]) / TICKS_PER_DEGREE * (math.pi / 2) / GLIDE_SPEED
    steps = max(1, math.ceil(glide_seconds * CONTROL_HZ))
    track = [home]
    for step in range(1, steps + 1):
        eased = (1 - math.cos(math.pi * step / steps)) / 2
        track.append([round(h + (t - h) * eased) for h, t in zip(home, targets[0])])

    step = 0
    while True:
        t = step / CONTROL_HZ * speed
        target = targets[max(0, bisect.bisect_right(offsets, t) - 1)]
        track.append(step_toward(track[-1], target, step_for(PLAY_SPEED)))
        if t >= offsets[-1] and track[-1] == target:
            return track
        step += 1


class Driver:
    def __init__(self, bus, calibration: dict, udp_port: int = PORT) -> None:
        self.bus = bus
        self.calibration = calibration
        self.steps_behind = 0
        self.next_step = time.perf_counter()
        self.volts_before_start = self.lowest_volts = None
        self.simulator_address = (HOST, udp_port)
        self.seq = 0
        try:
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.socket.setblocking(False)
        except OSError:
            self.socket = None

    def read(self) -> list[int]:
        read_at = time.time()
        reading = self.bus.sync_read("Present_Position", normalize=False, num_retry=PACKET_RETRIES)
        ticks = [int(reading[name]) for name in JOINTS]
        self.send_to_simulator(read_at, ticks)
        return ticks

    def send_to_simulator(self, read_at: float, ticks: list[int]) -> None:
        if self.socket is None:
            return
        try:
            line = format_sample(self.seq, read_at, to_angles(ticks, self.calibration))
            self.socket.sendto(line.encode(), self.simulator_address)
        except OSError:
            pass
        self.seq += 1

    def read_volts(self) -> float:
        reading = self.bus.sync_read("Present_Voltage", normalize=False, num_retry=PACKET_RETRIES)
        volts = min(reading.values()) / 10
        self.lowest_volts = volts if self.lowest_volts is None else min(self.lowest_volts, volts)
        return volts

    def wait_for_contact(self) -> None:
        deadline = time.perf_counter() + CONTACT_SECONDS
        while True:
            try:
                torque = self.bus.sync_read("Torque_Enable", normalize=False, num_retry=PACKET_RETRIES)
                break
            except ConnectionError:
                if time.perf_counter() >= deadline:
                    raise
                time.sleep(0.1)
        if not all(torque.values()):
            raise ServosRestarted
        self.next_step = time.perf_counter()

    def send(self, pose: list[int]) -> None:
        self.bus.sync_write("Goal_Position", dict(zip(JOINTS, pose)), normalize=False, num_retry=PACKET_RETRIES)
        self.next_step += 1 / CONTROL_HZ
        delay = self.next_step - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
        else:
            self.next_step = time.perf_counter()
        lag, joint = max((abs(position - goal), joint_name) for position, goal, joint_name in zip(self.read(), pose, JOINTS))
        self.read_volts()
        self.steps_behind = self.steps_behind + 1 if lag > MAX_LAG_TICKS else 0
        if self.steps_behind >= MAX_LAG_STEPS:
            self.steps_behind = 0
            raise Blocked(f"{joint} is {lag / TICKS_PER_DEGREE:.0f} degrees behind its goal")


def write_log_line(log, text: str) -> None:
    try:
        log.write(f"{datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]}  {text}\n")
        log.flush()
    except (OSError, ValueError):
        pass


class PatientDriver(Driver):
    def __init__(self, bus, calibration: dict, udp_port: int = PORT, log=None, patient: bool = True) -> None:
        super().__init__(bus, calibration, udp_port)
        self.log, self.patient, self.steps_sent, self.steps_waited = log, patient, 0, 0
        self.measured = self.goal = self.volts = None
        self.playback_place = None

    def read(self) -> list[int]:
        self.measured = super().read()
        return self.measured

    def read_volts(self) -> float:
        self.volts = super().read_volts()
        return self.volts

    def describe(self) -> str:
        return (
            f"goal {self.goal}  measured {self.measured}  supply {self.volts} V (lowest {self.lowest_volts} V)"
            f"  waited {self.steps_waited} steps for the arm or the supply"
        )

    def send_once(self, pose: list[int]) -> None:
        super().send(pose)
        self.steps_sent += 1
        if self.log and self.steps_sent % CONTROL_HZ == 0:
            write_log_line(self.log, self.describe())
        if LIVE and self.steps_sent % (CONTROL_HZ // 2) == 0 and self.volts is not None:
            print(f"SUPPLY {self.volts:.1f} {self.lowest_volts:.1f}", flush=True)
            if self.playback_place:
                print(f"AT {self.playback_place[0]:.2f} {self.playback_place[1]:.2f}", flush=True)

    def send(self, pose: list[int]) -> None:
        self.goal = pose
        try:
            self.send_once(pose)
            steps_without_moving = steps_waited_for_supply = 0
            last_moved_to = self.measured
            while self.patient:
                lag, joint = max((abs(position - goal), joint_name) for position, goal, joint_name in zip(self.measured, pose, JOINTS))
                behind = lag > WAITING_LAG_TICKS
                supply_is_low = self.volts is not None and self.volts < WAITING_VOLTS and steps_waited_for_supply < MAX_SAG_WAIT_SECONDS * CONTROL_HZ
                if not behind and not supply_is_low:
                    return
                if behind:
                    if farthest(self.measured, last_moved_to) > STALL_TICKS:
                        last_moved_to, steps_without_moving = self.measured, 0
                    else:
                        steps_without_moving += 1
                    if steps_without_moving >= STALL_SECONDS * CONTROL_HZ:
                        raise Blocked(f"{joint} has stopped {lag / TICKS_PER_DEGREE:.0f} degrees short of its goal")
                if supply_is_low:
                    steps_waited_for_supply += 1
                self.steps_waited += 1
                self.send_once(pose)
        except Exception as error:
            if self.log:
                write_log_line(self.log, f"FAILED with {type(error).__name__}: {error} | {self.describe()}")
            raise

    def rest_motors(self) -> None:
        here = self.read()
        for _ in range(round(REST_MOTORS_SECONDS * CONTROL_HZ)):
            self.send_once(here)

    def wait_until_arrived(self, pose: list[int]) -> None:
        for _ in range(round(MAX_ARRIVAL_SECONDS * CONTROL_HZ)):
            if farthest(self.measured, pose) <= SETTLE_TICKS:
                return
            self.send_once(pose)


def at_rest(pose: list[int], calibration: dict) -> bool:
    lift, elbow = JOINTS.index("shoulder_lift"), JOINTS.index("elbow_flex")
    return (
        pose[lift] - reference_ends("shoulder_lift", calibration)[0] <= REST_TOLERANCE_TICKS
        and reference_ends("elbow_flex", calibration)[1] - pose[elbow] <= REST_TOLERANCE_TICKS
    )


def rest_pose(calibration: dict) -> list[int]:
    return convert_ticks(to_ticks(REST, MEASURED_WITH), MEASURED_WITH, calibration)


def made_with(path: pathlib.Path) -> dict:
    with path.open() as file:
        for line in file:
            if not line.startswith("#"):
                break
            if line.startswith("# calibration: "):
                try:
                    calibration = json.loads(line.removeprefix("# calibration: "))
                except ValueError:
                    sys.exit(f"The calibration in the first lines of {path} cannot be read, so its poses are not known. The arm was not moved.")
                return calibration if set(JOINTS) <= set(calibration) else MEASURED_WITH
    return MEASURED_WITH


def on_this_arm(samples: list[tuple[float, list[float]]], before: dict, now: dict) -> list[tuple[float, list[float]]]:
    if before == now:
        return samples
    return [(sample_time, to_angles(convert_ticks(to_ticks(values, before), before, now), now)) for sample_time, values in samples]


def glide_path(start: list[int], end: list[int], speed: float) -> list[list[int]]:
    seconds = farthest(start, end) / TICKS_PER_DEGREE * (math.pi / 2) / speed
    steps = max(1, math.ceil(seconds * CONTROL_HZ))
    return [
        [round(start_ticks + (end_ticks - start_ticks) * (1 - math.cos(math.pi * step / steps)) / 2) for start_ticks, end_ticks in zip(start, end)]
        for step in range(1, steps + 1)
    ]


def follow_patiently(driver: PatientDriver, path: list[list[int]], stop: StopRequests, move_name: str) -> tuple[int, Blocked | None]:
    sent = times_stuck = dropouts = 0
    while sent < len(path) - 1:
        if stop.presses >= 2:
            raise KeyboardInterrupt
        try:
            driver.send(path[sent + 1])
            sent += 1
        except ConnectionError:
            dropouts += 1
            if dropouts > 2:
                raise
            driver.wait_for_contact()
        except Blocked as error:
            times_stuck += 1
            if times_stuck >= RETURN_TRIES:
                return sent, error
            print(f"Slow {move_name}: {error}. Resting the motors, then trying again...", flush=True)
            driver.rest_motors()
    return sent, None


def fold_to_rest(driver: PatientDriver, start: list[int], calibration: dict, stop: StopRequests) -> list[int] | None:
    rest = rest_pose(calibration)
    path = [start] + glide_path(start, rest, FOLD_SPEED)
    was_patient, driver.patient = driver.patient, True
    try:
        sent, error = follow_patiently(driver, path, stop, "folding to rest")
        if error:
            print(f"Could not fold the arm to rest: {error}. Putting it back where it was...", file=sys.stderr, flush=True)
            retrace_home(driver, path, sent, stop)
            return None
        driver.wait_until_arrived(rest)
        return rest
    finally:
        driver.patient = was_patient


def go_straight_home(driver: PatientDriver, home: list[int], stop: StopRequests) -> bool:
    here = driver.read()
    driver.steps_behind = 0
    path = [here] + glide_path(here, home, FOLD_SPEED)
    was_patient, driver.patient = driver.patient, True
    try:
        _, error = follow_patiently(driver, path, stop, "going back to rest")
        if error:
            print(f"Could not go straight back to rest: {error}. Going back the way it came instead...", file=sys.stderr, flush=True)
            return False
        driver.wait_until_arrived(home)
        return True
    finally:
        driver.patient = was_patient


def side(value: int, reference: int) -> int:
    return (value > reference) - (value < reference)


def retrace_home(driver: Driver, track: list[list[int]], index: int, stop: StopRequests) -> None:
    home = track[0]
    start = pose = driver.read()
    driver.steps_behind = 0
    already_passed = [place for place in range(index + 1) if farthest(track[place], start) <= SHORTCUT_TICKS]
    if already_passed:
        index = already_passed[0]
    pushed_side = [side(goal, position) for goal, position in zip(track[index], start)]

    def pose_without_pushing(place: int) -> list[int]:
        if place == 0:
            return home
        return [position if pushed and side(goal, position) == pushed else goal for goal, position, pushed in zip(track[place], start, pushed_side)]

    steps = 0
    while index > 0 or pose != home:
        if stop.presses >= 2:
            raise KeyboardInterrupt
        steps += 1
        degrees_left = farthest(pose, home) / TICKS_PER_DEGREE
        ease_in = min(1, steps / (CONTROL_HZ / 2))
        max_step = step_for(min(RETURN_SPEED, ARRIVE_SPEED + 2 * degrees_left) * ease_in)
        while index > 0 and (pose == pose_without_pushing(index) or farthest(pose_without_pushing(index - 1), pose) <= max_step):
            index -= 1
            pushed_side = [pushed if side(goal, position) == pushed else 0 for goal, position, pushed in zip(track[index], start, pushed_side)]
        pose = step_toward(pose, pose_without_pushing(index), max_step)
        driver.send(pose)
    for _ in range(CONTROL_HZ // 3):
        driver.send(home)


def release(bus) -> None:
    unconfirmed = list(JOINTS)
    deadline = time.perf_counter() + RELEASE_SECONDS
    while True:
        for joint in list(unconfirmed):
            try:
                bus.disable_torque(joint, num_retry=PACKET_RETRIES)
                unconfirmed.remove(joint)
            except Exception:
                pass
        if not unconfirmed or time.perf_counter() >= deadline:
            break
        time.sleep(0.2)
    try:
        bus.disconnect(disable_torque=False)
    except Exception:
        pass
    if unconfirmed:
        print(
            f"Could not confirm that torque is off on: {', '.join(unconfirmed)}.\n"
            "If the arm is stiff, unplug its power supply.",
            file=sys.stderr,
        )
    else:
        print("Torque is off; the arm is free to move by hand.")


def play(
    bus,
    calibration: dict,
    samples: list[tuple[float, list[float]]],
    speed: float,
    udp_port: int = PORT,
    from_anywhere: bool = False,
) -> int:
    stop = StopRequests()
    old_handler = signal.getsignal(signal.SIGINT)
    torque_on = False
    driver = None
    try:
        modes = bus.sync_read("Operating_Mode", normalize=False, num_retry=PACKET_RETRIES)
        if any(mode != POSITION_MODE for mode in modes.values()):
            print("The servos are not in position mode. Run streamer/calibrate_leader.py first.", file=sys.stderr)
            return 1

        print("Fold the arm into its rest position, clear the space around it, and keep your hands off.")
        input("Press Enter to start (Ctrl-C sends it back to rest; Ctrl-C twice lets go at once)... ")

        driver = PatientDriver(bus, calibration, udp_port, patient=False)
        home = driver.read()
        driver.volts_before_start = driver.read_volts()
        if not at_rest(home, calibration):
            if not from_anywhere:
                print(
                    "The arm is not in its rest position, so there is nowhere safe to let go of it afterwards.\n"
                    "Fold it all the way down (shoulder back, elbow closed) and run this again.",
                    file=sys.stderr,
                )
                return 1
            print("The arm is not folded at rest. Folding it there first, slowly...", flush=True)
            for joint, position in zip(JOINTS, home):
                bus.write("Goal_Position", joint, position, normalize=False, num_retry=PACKET_RETRIES)
            signal.signal(signal.SIGINT, stop)
            torque_on = True
            bus.enable_torque(num_retry=PACKET_RETRIES)
            home = fold_to_rest(driver, home, calibration, stop)
            if home is None:
                return 1

        started = samples[0][0]
        offsets = [sample_time - started for sample_time, _ in samples]
        targets = [to_ticks(values, calibration) for _, values in samples]
        track = build_track(home, targets, offsets, speed)
        degrees_to_turn = {
            joint: (target - position) / TICKS_PER_DEGREE
            for joint, position, target in zip(JOINTS, home, targets[0])
            if abs(target - position) > FAR_START_TICKS
        }
        if degrees_to_turn:
            print("The recording starts with the arm in a different pose from the one it is in now:")
            for joint, degrees in degrees_to_turn.items():
                print(f"  {joint} has to turn {abs(degrees):.0f} degrees")
            print("The arm will move there slowly first. To avoid that, cancel and set those joints by hand.")
            input("Press Enter to go ahead, or Ctrl-C to cancel... ")
        print(f"Playing {offsets[-1] / speed:.1f} s of recording.")

        if not torque_on:
            for joint, position in zip(JOINTS, home):
                bus.write("Goal_Position", joint, position, normalize=False, num_retry=PACKET_RETRIES)
            signal.signal(signal.SIGINT, stop)
            torque_on = True
            bus.enable_torque(num_retry=PACKET_RETRIES)

        sent = 0
        asked_to_stop = False
        glide_steps = len(track) - 1 - math.ceil(offsets[-1] / speed * CONTROL_HZ)
        try:
            for index in range(1, len(track)):
                if stop.presses:
                    print("\nStopping early.")
                    asked_to_stop = True
                    break
                driver.playback_place = (min(max(index - glide_steps, 0) / CONTROL_HZ * speed, offsets[-1]), offsets[-1])
                driver.send(track[index])
                sent = index
        except Blocked as error:
            print(f"\nStopped: {error}. Something may be in its way.", file=sys.stderr)
        except ConnectionError:
            print(f"\nStopped: the servos stopped answering {sent / CONTROL_HZ:.1f} s in.", file=sys.stderr)
            driver.wait_for_contact()
            print("They are answering again and still holding the arm.")
        finished = sent == len(track) - 1
        driver.playback_place = None

        print("Going back to rest...")
        straight = asked_to_stop
        for tries_left in (2, 1, 0):
            try:
                if straight and go_straight_home(driver, home, stop):
                    break
                straight = False
                retrace_home(driver, track, sent, stop)
                break
            except ConnectionError:
                if not tries_left:
                    raise
                driver.wait_for_contact()
        print("Back at rest.")
        return 0 if finished else 1
    except KeyboardInterrupt:
        print("\nLetting go of the arm now." if torque_on else "\nCancelled; the arm was not moved.")
        return 1
    except EOFError:
        print("\nCancelled; letting go of the arm at rest." if torque_on else "\nCancelled; the arm was not moved.")
        return 1
    except ServosRestarted:
        print(
            "\nThe servos restarted in the middle of the move, which makes them let go of the arm.\n"
            "That is what a dip in their supply voltage does: the power supply could not deliver\n"
            "what the motors were drawing.",
            file=sys.stderr,
        )
        return 1
    except Blocked as error:
        print(f"\nCould not get back to rest: {error}. Letting go of the arm now.", file=sys.stderr)
        return 1
    except (ConnectionError, OSError):
        print("\nThe servos are not answering, so the arm cannot be driven back to rest.", file=sys.stderr)
        return 1
    finally:
        if driver and driver.lowest_volts is not None:
            print(
                f"Supply voltage: {driver.volts_before_start:.1f} V before starting, {driver.lowest_volts:.1f} V at its"
                f" lowest reading (the servos cut out below {CUTOFF_VOLTS:.1f} V)."
            )
        release(bus)
        signal.signal(signal.SIGINT, old_handler)


def recording_file(session: str | None) -> pathlib.Path:
    if session is None:
        recordings = sorted(RECORDINGS.glob("*.txt"), key=lambda path: path.stat().st_mtime)
        if not recordings:
            sys.exit(f"No recordings in {RECORDINGS}. Make one with streamer/record.py first.")
        return recordings[-1]
    path = pathlib.Path(session)
    return path if path.is_file() else RECORDINGS / f"{session.removesuffix('.txt')}.txt"


def main() -> int:
    parser = argparse.ArgumentParser(description="Play a recording back on the real SO-101 leader arm.")
    parser.add_argument("session", nargs="?", help="recording name or file (default: the newest one)")
    parser.add_argument("--speed", type=float, default=1, help="playback speed, at most 1 (default: 1)")
    parser.add_argument("--port", help="serial port of the arm (default: auto-detect)")
    parser.add_argument("--udp-port", type=int, default=PORT, help=f"UDP port on {HOST} the simulator listens on (default: {PORT})")
    parser.add_argument(
        "--from-anywhere",
        action="store_true",
        help="if the arm is not folded at rest, fold it there first instead of refusing to start",
    )
    args = parser.parse_args()
    if not 0 < args.speed <= 1:
        parser.error("--speed must be above 0 and at most 1")
    if not sys.stdout.isatty():
        global LIVE
        sys.stdout, sys.stderr = Quiet(sys.stdout), Quiet(sys.stderr)
        LIVE = True

    path = recording_file(args.session)
    if not may_move_arm(path):
        sys.exit(f"{path.stem} stays on the screen: it was not made on this arm by hand or with the sliders.")
    samples, before = load_session(path), made_with(path)
    print(f"Recording: {path}")

    try:
        bus, calibration = open_bus(args.port or find_port(), handshake=True)
    except (ConnectionError, RuntimeError) as error:
        sys.exit(f"Could not reach all six servos: {error}\nCheck power and cables, and that nothing else is using the arm.")
    samples = on_this_arm(samples, before, calibration)
    return play(bus, calibration, samples, args.speed, args.udp_port, args.from_anywhere)


if __name__ == "__main__":
    sys.exit(main())
