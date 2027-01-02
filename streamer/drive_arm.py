#!/usr/bin/env python3
import argparse
import pathlib
import signal
import sys
import time

import play_on_arm
from play_on_arm import (
    JAW,
    SETTLE_TICKS,
    SHORTCUT_TICKS,
    TICKS_PER_DEGREE,
    Blocked,
    MotorLetGo,
    PatientDriver,
    NeverFailingOutput,
    ServosRestarted,
    StopRequests,
    WayHome,
    at_rest,
    farthest,
    fold_to_rest,
    hold_then_go_home,
    in_position_mode,
    limits,
    release,
    rest_pose,
    step_for,
    step_toward,
    supply_summary,
    switch_motors_on,
    tell_the_sliders,
    to_angles,
    to_ticks,
    write_log_line,
)
from stream_angles import HOST, JOINTS, PORT, Commands, find_port, open_bus

EDIT_DEGREES_PER_SECOND = 40
LOG = pathlib.Path(__file__).resolve().parent / "drive_arm.log"
TRACK_SPACING_TICKS = round(2 * TICKS_PER_DEGREE)


class LoggedOutput:
    def __init__(self, stream, log) -> None:
        self.stream, self.log = stream, log

    def write(self, text: str) -> int:
        for line in text.splitlines():
            if line.strip() and not line.startswith("SUPPLY "):
                write_log_line(self.log, line)
        return self.stream.write(text)

    def flush(self) -> None:
        self.stream.flush()


class Goals:
    def __init__(self, stream=None) -> None:
        self.commands = Commands(stream)
        self.latest = None
        self.done = False

    def poll(self) -> list[float] | None:
        if self.done:
            return self.latest
        for line in self.commands.waiting_lines():
            words = line.split()
            if words[:1] == [b"q"]:
                self.done = True
            elif len(words) == len(JOINTS):
                try:
                    self.latest = [float(word) for word in words]
                except ValueError:
                    pass
        if self.commands.closed:
            self.done = True
        return self.latest


class SliderDriver(PatientDriver):
    def return_speed(self) -> float:
        return EDIT_DEGREES_PER_SECOND


def update_track(track: list[list[int]], pose: list[int]) -> None:
    if farthest(pose, track[-1]) < TRACK_SPACING_TICKS and abs(pose[JAW] - track[-1][JAW]) <= SETTLE_TICKS:
        return
    shortcut = None
    for index in range(len(track) - 2, -1, -1):
        if abs(track[index + 1][JAW] - pose[JAW]) > SETTLE_TICKS:
            break
        if farthest(pose, track[index]) <= SHORTCUT_TICKS:
            shortcut = index
    if shortcut is None:
        track.append(pose)
    else:
        del track[shortcut + 1 :]


def follow_goals(driver: PatientDriver, goals: Goals, home: list[int], stop: StopRequests) -> tuple[list[list[int]], bool]:
    track = [home]
    pose = home
    had_trouble = False
    try:
        while not stop.presses:
            wanted = goals.poll()
            if goals.done:
                break
            if wanted is not None:
                pose = step_toward(pose, to_ticks(wanted, driver.calibration), step_for(EDIT_DEGREES_PER_SECOND))
            update_track(track, pose)
            driver.way = track, len(track) - 1
            driver.send(pose, may_hold=True)
    except Blocked as error:
        had_trouble = True
        print(f"Stopped: {error}. Something may be in its way.", file=sys.stderr, flush=True)
    except ConnectionError:
        had_trouble = True
        print("Stopped: the servos stopped answering.", file=sys.stderr, flush=True)
        driver.wait_for_contact()
        print("They are answering again and still holding the arm.", flush=True)
    if track[-1] != pose:
        track.append(pose)
    return track, had_trouble


def drive(bus, calibration: dict, goals: Goals, udp_port: int = PORT, log=None) -> int:
    stop = StopRequests()
    old_handler = signal.getsignal(signal.SIGINT)
    motors_on = False
    driver = None
    try:
        if not in_position_mode(bus):
            return 1
        driver = SliderDriver(bus, calibration, udp_port, log)
        driver.stop = stop
        home = driver.read()
        driver.volts_before_start = driver.read_volts()
        is_folded = at_rest(home, calibration)
        driver.way = [home if is_folded else rest_pose(calibration)], 0
        try:
            if not is_folded:
                print("The arm is not folded at rest. Folding it there first, slowly...", flush=True)
                switch_motors_on(bus, home, stop)
                motors_on = True
                home = fold_to_rest(driver, home, calibration, stop)
                if home is None:
                    return 1

            tell_the_sliders(*limits(calibration), to_angles(home, calibration))
            if not motors_on:
                switch_motors_on(bus, home, stop)
                motors_on = True
            print("Motors on. The arm follows the sliders.", flush=True)

            track, had_trouble = follow_goals(driver, goals, home, stop)
            print("Going back to rest...", flush=True)
            WayHome(driver, track, len(track) - 1, stop).go()
            driver.wait_for_arrival(home)
            print("Back at rest.", flush=True)
            return 1 if had_trouble else 0
        except MotorLetGo:
            hold_then_go_home(driver, lambda: WayHome(driver, *driver.way, stop, straight=True).go())
            print("Back at rest.", flush=True)
            return 1
    except KeyboardInterrupt:
        print("Letting go of the arm now." if motors_on else "Cancelled; the arm was not moved.", flush=True)
        return 1
    except ServosRestarted:
        print(
            "The servos restarted in the middle of a move, which makes them let go of the arm."
            " That is what a dip in their supply voltage does.",
            file=sys.stderr,
        )
        return 1
    except Blocked as error:
        print(f"Could not get back to rest: {error}. Letting go of the arm now.", file=sys.stderr)
        return 1
    except (ConnectionError, OSError):
        print("The servos are not answering, so the arm cannot be driven back to rest.", file=sys.stderr)
        return 1
    finally:
        if driver and driver.lowest_volts is not None:
            print(supply_summary(driver), flush=True)
        release(bus)
        signal.signal(signal.SIGINT, old_handler)


def main() -> int:
    parser = argparse.ArgumentParser(description="Move the real arm to poses sent by the simulator's sliders.")
    parser.add_argument("--port", help="serial port of the arm (default: auto-detect)")
    parser.add_argument("--udp-port", type=int, default=PORT, help=f"UDP port on {HOST} the simulator listens on (default: {PORT})")
    args = parser.parse_args()
    if sys.stdin.isatty():
        sys.exit("This is started by the simulator, whose sliders send it the poses to move to.")
    try:
        log = LOG.open("a")
        write_log_line(log, f"---- session started {time.strftime('%Y-%m-%d')} ----")
    except OSError:
        log = None
    sys.stdout, sys.stderr = NeverFailingOutput(sys.stdout), NeverFailingOutput(sys.stderr)
    play_on_arm.REPORT_PROGRESS = True
    if log:
        sys.stdout, sys.stderr = LoggedOutput(sys.stdout, log), LoggedOutput(sys.stderr, log)
    try:
        bus, calibration = open_bus(args.port or find_port(), handshake=True)
    except (ConnectionError, RuntimeError) as error:
        sys.exit(f"Could not reach all six servos: {error}. Check power and cables, and that nothing else is using the arm.")
    return drive(bus, calibration, Goals(), args.udp_port, log)


if __name__ == "__main__":
    sys.exit(main())
