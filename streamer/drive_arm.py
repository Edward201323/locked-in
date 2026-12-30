#!/usr/bin/env python3
import argparse
import os
import pathlib
import select
import signal
import sys
import time

import play_on_arm as P
from stream_angles import HOST, JOINTS, PORT, find_port, open_bus

EDIT_SPEED = 40
LOG = pathlib.Path(__file__).resolve().parent / "drive_arm.log"
RETURN_TRIES, SETTLE_TICKS = P.RETURN_TRIES, P.SETTLE_TICKS
TRACK_SPACING_TICKS = round(2 * P.TICKS_PER_DEGREE)


Quiet = P.Quiet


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


write_log_line = P.write_log_line
PatientDriver = P.PatientDriver


class Goals:
    def __init__(self, stream=None) -> None:
        self.stream = stream or sys.stdin
        self.descriptor = self.stream.fileno()
        self.unfinished_line = b""
        self.latest = None
        self.done = False

    def poll(self) -> list[float] | None:
        while not self.done and select.select([self.descriptor], [], [], 0)[0]:
            data = os.read(self.descriptor, 4096)
            if not data:
                self.done = True
                break
            self.unfinished_line += data
        *lines, self.unfinished_line = self.unfinished_line.split(b"\n")
        for line in lines:
            fields = line.split()
            if fields[:1] == [b"q"]:
                self.done = True
            elif len(fields) == len(JOINTS):
                try:
                    self.latest = [float(field) for field in fields]
                except ValueError:
                    pass
        return self.latest


def extend_track(track: list[list[int]], pose: list[int]) -> None:
    if P.farthest(pose, track[-1]) < TRACK_SPACING_TICKS:
        return
    for index, earlier in enumerate(track[:-1]):
        if P.farthest(pose, earlier) <= P.SHORTCUT_TICKS:
            del track[index + 1 :]
            return
    track.append(pose)


def drive(bus, calibration: dict, goals, udp_port: int = PORT, log=None) -> int:
    stop = P.StopRequests()
    old_handler = signal.getsignal(signal.SIGINT)
    usual_return_speed = P.RETURN_SPEED
    torque_on = False
    driver = None
    try:
        modes = bus.sync_read("Operating_Mode", normalize=False, num_retry=P.PACKET_RETRIES)
        if any(mode != P.POSITION_MODE for mode in modes.values()):
            print("The servos are not in position mode. Run streamer/calibrate_leader.py first.", file=sys.stderr)
            return 1

        driver = PatientDriver(bus, calibration, udp_port, log)
        P.RETURN_SPEED = EDIT_SPEED
        home = driver.read()
        driver.volts_before_start = driver.read_volts()
        if not P.at_rest(home, calibration):
            print("The arm is not folded at rest. Folding it there first, slowly...", flush=True)
            for joint, position in zip(JOINTS, home):
                bus.write("Goal_Position", joint, position, normalize=False, num_retry=P.PACKET_RETRIES)
            signal.signal(signal.SIGINT, stop)
            torque_on = True
            bus.enable_torque(num_retry=P.PACKET_RETRIES)
            home = P.fold_to_rest(driver, home, calibration, stop)
            if home is None:
                return 1

        lows = P.to_angles([calibration[joint]["range_min"] + P.MARGIN_TICKS for joint in JOINTS], calibration)
        highs = P.to_angles([calibration[joint]["range_max"] - P.MARGIN_TICKS for joint in JOINTS], calibration)
        print("RANGES " + " ".join(f"{low:.5f} {high:.5f}" for low, high in zip(lows, highs)), flush=True)
        print("POSE " + " ".join(f"{value:.5f}" for value in P.to_angles(home, calibration)), flush=True)

        if not torque_on:
            for joint, position in zip(JOINTS, home):
                bus.write("Goal_Position", joint, position, normalize=False, num_retry=P.PACKET_RETRIES)
            signal.signal(signal.SIGINT, stop)
            torque_on = True
            bus.enable_torque(num_retry=P.PACKET_RETRIES)
        print("Motors on. The arm follows the sliders.", flush=True)

        track = [home]
        pose = home
        had_trouble = False
        try:
            while not stop.presses:
                wanted = goals.poll()
                if goals.done:
                    break
                if wanted is not None:
                    pose = P.step_toward(pose, P.to_ticks(wanted, calibration), P.step_for(EDIT_SPEED))
                extend_track(track, pose)
                driver.send(pose)
        except P.Blocked as error:
            had_trouble = True
            print(f"Stopped: {error}. Something may be in its way.", file=sys.stderr, flush=True)
        except ConnectionError:
            had_trouble = True
            print("Stopped: the servos stopped answering.", file=sys.stderr, flush=True)
            driver.wait_for_contact()
            print("They are answering again and still holding the arm.", flush=True)

        print("Going back to rest...", flush=True)
        if track[-1] != pose:
            track.append(pose)
        dropouts = times_stuck = 0
        while True:
            try:
                P.retrace_home(driver, track, len(track) - 1, stop)
                break
            except ConnectionError:
                dropouts += 1
                if dropouts > 2:
                    raise
                driver.wait_for_contact()
            except P.Blocked as error:
                times_stuck += 1
                if times_stuck >= RETURN_TRIES:
                    raise
                print(f"Slow getting back: {error}. Resting the motors, then trying again...", flush=True)
                driver.rest_motors()
        driver.wait_until_arrived(home)
        print("Back at rest.", flush=True)
        return 1 if had_trouble else 0
    except KeyboardInterrupt:
        print("Letting go of the arm now." if torque_on else "Cancelled; the arm was not moved.", flush=True)
        return 1
    except P.ServosRestarted:
        print(
            "The servos restarted in the middle of a move, which makes them let go of the arm."
            " That is what a dip in their supply voltage does.",
            file=sys.stderr,
        )
        return 1
    except P.Blocked as error:
        print(f"Could not get back to rest: {error}. Letting go of the arm now.", file=sys.stderr)
        return 1
    except (ConnectionError, OSError):
        print("The servos are not answering, so the arm cannot be driven back to rest.", file=sys.stderr)
        return 1
    finally:
        if driver and driver.lowest_volts is not None:
            print(
                f"Supply voltage: {driver.volts_before_start:.1f} V before starting, {driver.lowest_volts:.1f} V at its"
                f" lowest reading (the servos cut out below {P.CUTOFF_VOLTS:.1f} V).",
                flush=True,
            )
        P.release(bus)
        P.RETURN_SPEED = usual_return_speed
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
    sys.stdout, sys.stderr = Quiet(sys.stdout), Quiet(sys.stderr)
    P.LIVE = True
    if log:
        sys.stdout, sys.stderr = LoggedOutput(sys.stdout, log), LoggedOutput(sys.stderr, log)
    try:
        bus, calibration = open_bus(args.port or find_port(), handshake=True)
    except (ConnectionError, RuntimeError) as error:
        sys.exit(f"Could not reach all six servos: {error}. Check power and cables, and that nothing else is using the arm.")
    return drive(bus, calibration, Goals(), args.udp_port, log)


if __name__ == "__main__":
    sys.exit(main())
