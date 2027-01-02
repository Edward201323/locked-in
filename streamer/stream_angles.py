#!/usr/bin/env python3
import argparse
import bisect
import glob
import json
import math
import os
import pathlib
import select
import socket
import statistics
import sys
import time

from joint_zeros import HowItWasMade, line_of_zeros, with_zeros_of_now
from motor_log import watched

HOST, PORT = "127.0.0.1", 18400
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
CALIBRATION_FILE = pathlib.Path(
    os.environ.get("SO101_CALIBRATION")
    or pathlib.Path.home() / ".cache/huggingface/lerobot/calibration/teleoperators/so_leader/my_leader_arm.json"
)
REFERENCE_CALIBRATION = {
    joint: {"id": int(servo_id), "drive_mode": 0, "homing_offset": int(offset), "range_min": int(range_min), "range_max": int(range_max)}
    for joint, servo_id, offset, range_min, range_max in (
        line.split()
        for line in (pathlib.Path(__file__).resolve().parent / "reference_calibration.txt").read_text().splitlines()
        if line and not line.startswith("#")
    )
}
TICKS_PER_TURN = 4096
LAST_TICK = TICKS_PER_TURN - 1
LEROBOT_TICKS_PER_TURN = LAST_TICK
RECORDINGS = pathlib.Path(__file__).resolve().parent / "recordings"
READ_RETRIES = 1
STATUS_SECONDS = 0.5
REPLAY_REPORT_SECONDS = 0.1
REPLAY_POLL_SECONDS = 0.02

REST = [math.radians(a) for a in (1.6, -94.2, 96.7, 78.7, 86.4)] + [0.13]
REST_TOLERANCE_DEGREES = 6
RETURN_DEGREES_PER_SECOND = 60
GRIPPER_DEGREES = 122


def format_sample(seq: int, t: float, values: list[float]) -> str:
    return f"{seq} {t:.6f} " + " ".join(f"{v:.5f}" for v in values)


def for_simulator(sample: str) -> bytes:
    return f"{sample} {os.environ.get('SO101_SESSION', '')}".strip().encode()


def parse_sample(text: str) -> tuple[int, float, list[float]]:
    fields = text.split()
    if len(fields) < 2 + len(JOINTS):
        raise ValueError(f"expected {2 + len(JOINTS)} fields, got {len(fields)}")
    return int(fields[0]), float(fields[1]), [float(f) for f in fields[2 : 2 + len(JOINTS)]]


def describe(values: list[float]) -> str:
    short = ("pan", "lift", "elbow", "wrist", "roll")
    joints = "  ".join(f"{name} {math.degrees(v):+6.1f}" for name, v in zip(short, values))
    return f"{joints}  grip {values[5] * 100:3.0f}%"


def pace(hz: float):
    period = 1 / hz
    deadline = time.perf_counter()
    while True:
        yield
        deadline += period
        delay = deadline - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
        else:
            deadline = time.perf_counter()


def find_port() -> str:
    ports = sorted(glob.glob("/dev/tty.usbmodem*") + glob.glob("/dev/ttyACM*"))
    if len(ports) == 1:
        return ports[0]
    if not ports:
        sys.exit("No USB serial port found. Is the arm's controller board plugged in?")
    sys.exit("Several arms are plugged in. Unplug all but one, or pick one with --port:\n  " + "\n  ".join(ports))


def tick_shift(before: dict, now: dict) -> int:
    offset_shift = before["homing_offset"] - now["homing_offset"]
    middle_shift = (now["range_min"] + now["range_max"] - before["range_min"] - before["range_max"]) / 2
    return offset_shift + TICKS_PER_TURN * round((middle_shift - offset_shift) / TICKS_PER_TURN)


def reference_ends(joint: str, calibration: dict) -> tuple[int, int]:
    calibrated = calibration[joint]
    if joint == "wrist_roll":
        return calibrated["range_min"], calibrated["range_max"]
    reference = REFERENCE_CALIBRATION[joint]
    shift = tick_shift(reference, calibrated)
    return reference["range_min"] + shift, reference["range_max"] + shift


def connect(port: str, handshake: bool, calibration: dict | None = None):
    from lerobot.motors import Motor, MotorCalibration, MotorNormMode
    from lerobot.motors.feetech import FeetechMotorsBus

    motors = {
        joint: Motor(
            REFERENCE_CALIBRATION[joint]["id"],
            "sts3215",
            MotorNormMode.RANGE_0_100 if joint == "gripper" else MotorNormMode.DEGREES,
        )
        for joint in JOINTS
    }
    calibration_for_reading = {}
    for joint in JOINTS if calibration else ():
        lowest, highest = reference_ends(joint, calibration)
        calibration_for_reading[joint] = MotorCalibration(**{**calibration[joint], "range_min": lowest, "range_max": highest})
    bus = FeetechMotorsBus(port=port, motors=motors, calibration=calibration_for_reading)
    bus.connect(handshake=handshake)
    return bus


def read_stored_calibration(bus) -> dict:
    offsets, lows, highs = (
        bus.sync_read(register, normalize=False, num_retry=3)
        for register in ("Homing_Offset", "Min_Position_Limit", "Max_Position_Limit")
    )
    return {
        joint: {
            "id": REFERENCE_CALIBRATION[joint]["id"],
            "drive_mode": 0,
            "homing_offset": int(offsets[joint]),
            "range_min": int(lows[joint]),
            "range_max": int(highs[joint]),
        }
        for joint in JOINTS
    }


def was_calibrated(calibration: dict) -> bool:
    return all((calibration[joint]["range_min"], calibration[joint]["range_max"]) != (0, LAST_TICK) for joint in JOINTS if joint != "wrist_roll")


def open_bus(port: str, handshake: bool = False):
    if not CALIBRATION_FILE.exists():
        sys.exit(f"No calibration at {CALIBRATION_FILE}. Run streamer/calibrate_leader.py first.")
    saved = json.loads(CALIBRATION_FILE.read_text())
    if handshake and not was_calibrated(saved):
        sys.exit("The arm was not moved, because it was never calibrated. Run streamer/calibrate_leader.py first.")
    bus = connect(port, handshake, saved)
    if handshake and read_stored_calibration(bus) != {joint: saved[joint] for joint in JOINTS}:
        bus.disconnect(disable_torque=False)
        sys.exit(
            "The arm was not moved, because its motors don't hold the saved calibration of the leader arm:"
            " plug in the leader arm, or calibrate it with streamer/calibrate_leader.py."
        )
    return watched(bus, saved), saved


def recording_header(how_it_was_made: str, calibration: dict) -> str:
    return (
        "# so101-angles v1\n"
        f"# columns: seq t_unix_s {' '.join(joint + '_rad' for joint in JOINTS[:5])} gripper_0to1 read_ms\n"
        f"{how_it_was_made}"
        f"# calibration: {json.dumps(calibration)}\n"
    )


def recorded_now(hz: float) -> str:
    return f"# recorded {time.strftime('%Y-%m-%dT%H:%M:%S%z')} at {hz:g} Hz\n{line_of_zeros()}"


def new_recording_path(name: str) -> pathlib.Path:
    path = pathlib.Path(name or RECORDINGS / time.strftime("%Y%m%d-%H%M%S.txt"))
    if path.exists():
        sys.exit(f"{path} already exists; pick another name.")
    path.parent.mkdir(parents=True, exist_ok=True)
    return path


def count_samples(path: pathlib.Path) -> int:
    with path.open() as file:
        return sum(not line.startswith("#") for line in file)


def live(args: argparse.Namespace) -> int:
    port = args.port or find_port()
    record_path = None if args.record is None else new_recording_path(args.record)

    bus, calibration = open_bus(port)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (HOST, args.udp_port)
    header = recording_header(recorded_now(args.hz), calibration)
    recording = record_path.open("x", buffering=1) if record_path else None
    if recording:
        recording.write(header)

    print(f"Reading {port} at {args.hz:g} Hz, sending to {HOST}:{args.udp_port}. Ctrl-C to stop.")
    if recording:
        print(f"Recording to {record_path}")
    waiting_for_go = Commands() if recording and getattr(args, "armed", False) else None
    show_status = sys.stdout.isatty()
    sent = failed_reads = saved_samples = 0
    read_times = []
    started = status_at = time.perf_counter()
    sent_at_status = 0
    exit_code = 0
    try:
        for _ in pace(args.hz):
            if waiting_for_go and (waiting_for_go.poll() or waiting_for_go.closed):
                if waiting_for_go.closed:
                    break
                waiting_for_go = None
                print("Recording started.", flush=True)
            sample_time = time.time()
            read_started = time.perf_counter()
            try:
                reading = bus.sync_read("Present_Position", num_retry=READ_RETRIES)
            except ConnectionError:
                failed_reads += 1
                continue
            now = time.perf_counter()
            read_ms = (now - read_started) * 1000
            values = [math.radians(reading[joint]) for joint in JOINTS[:5]] + [reading["gripper"] / 100]

            sock.sendto(for_simulator(format_sample(sent, sample_time, values)), target)
            if recording and not waiting_for_go:
                recording.write(f"{format_sample(saved_samples, sample_time, values)} {read_ms:.3f}\n")
                saved_samples += 1
            sent += 1
            read_times.append(read_ms)

            if show_status and now - status_at >= STATUS_SECONDS:
                rate = (sent - sent_at_status) / (now - status_at)
                sys.stdout.write(f"\r{rate:4.0f} Hz  {describe(values)}\033[K")
                sys.stdout.flush()
                status_at, sent_at_status = now, sent
    except KeyboardInterrupt:
        pass
    except OSError as error:
        print(f"\nLost the serial port ({error}). Was the arm unplugged?", file=sys.stderr)
        exit_code = 1
    finally:
        elapsed = time.perf_counter() - started
        if recording:
            recording.close()
            if not saved_samples:
                record_path.unlink(missing_ok=True)
        try:
            # The default would also switch the motors off, and an arm that holds itself up would drop.
            bus.disconnect(disable_torque=False)
        except Exception:
            pass

    print(f"\nSent {sent} samples in {elapsed:.1f} s ({sent / elapsed:.1f} Hz), {failed_reads} failed reads.")
    if read_times:
        print(f"Motor read time: median {statistics.median(read_times):.2f} ms, worst {max(read_times):.2f} ms.")
    if recording:
        print(f"Saved {record_path} ({count_samples(record_path)} samples)" if saved_samples else "Nothing was recorded.")
    return exit_code


def load_session(path: pathlib.Path) -> list[tuple[float, list[float]]]:
    if not path.is_file():
        sys.exit(f"No session file at {path}.")
    samples = []
    with path.open() as file:
        for line_number, line in enumerate(file, 1):
            if not line.strip() or line.startswith("#"):
                continue
            try:
                _, sample_time, values = parse_sample(line)
            except ValueError as error:
                sys.exit(f"{path}:{line_number}: {error}")
            samples.append((sample_time, values))
    if not samples:
        sys.exit(f"{path} has no samples.")
    with path.open("rb") as file:
        how = HowItWasMade(file)
    if not how.is_readable:
        sys.exit(f"The joint zeros or the angles in {path} cannot be read, so its poses are not known.")
    return with_zeros_of_now(samples, how)


def way_back(poses: list[list[float]], hz: float) -> list[list[float]]:
    last, home = poses[-1], poses[0]
    lift, elbow = JOINTS.index("shoulder_lift"), JOINTS.index("elbow_flex")
    if max(abs(math.degrees(home[joint] - REST[joint])) for joint in (lift, elbow)) > REST_TOLERANCE_DEGREES:
        home = REST
    degrees_per_unit = [math.degrees(1)] * 5 + [GRIPPER_DEGREES]
    farthest_degrees = max(abs(a - b) * degrees for a, b, degrees in zip(last, home, degrees_per_unit))
    steps = math.ceil(farthest_degrees / RETURN_DEGREES_PER_SECOND * (math.pi / 2) * hz)
    way = []
    for step in range(1, steps):
        eased = (1 - math.cos(math.pi * step / steps)) / 2
        way.append([a + (b - a) * eased for a, b in zip(last, home)])
    return way + [list(home)] if steps else []


class Commands:
    def __init__(self, stream=None) -> None:
        self.stream = stream or sys.stdin
        self.descriptor = self.stream.fileno()
        self.unfinished_line = b""
        self.closed = False

    def waiting_lines(self) -> list[bytes]:
        while not self.closed and select.select([self.descriptor], [], [], 0)[0]:
            data = os.read(self.descriptor, 4096)
            if not data:
                self.closed = True
                break
            self.unfinished_line += data
        *lines, self.unfinished_line = self.unfinished_line.split(b"\n")
        return lines

    def poll(self) -> list[list[str]]:
        return [words for words in (line.decode(errors="replace").split() for line in self.waiting_lines()) if words]


class Playback:
    def __init__(self, samples: list[tuple[float, list[float]]], args: argparse.Namespace) -> None:
        started = samples[0][0]
        recorded_poses = [values for _, values in samples]
        self.recorded = len(samples)
        self.recorded_times = [sample_time - started for sample_time, _ in samples]
        self.duration = self.recorded_times[-1]
        gaps = [later - earlier for earlier, later in zip(self.recorded_times, self.recorded_times[1:])]
        self.sample_seconds = statistics.median(gaps) if gaps else 1 / 120

        way_home = [] if args.no_return else way_back(recorded_poses, 1 / self.sample_seconds)
        self.way_home_seconds = len(way_home) * self.sample_seconds
        self.poses = recorded_poses + way_home
        self.times = self.recorded_times + [self.duration + step * self.sample_seconds for step in range(1, len(way_home) + 1)]

        self.speed, self.loop, self.paused = args.speed, args.loop, False
        self.index = 0
        self.due = self.reported_at = 0.0
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.simulator_address = (HOST, args.udp_port)
        self.sent = 0

    def play(self, commands: Commands | None) -> None:
        self.due = time.perf_counter()
        playing = True
        while playing:
            self.wait_until_due(commands)
            self.send_pose()
            playing = self.advance()

    def wait_until_due(self, commands: Commands | None) -> None:
        while True:
            now = time.perf_counter()
            if commands:
                self.obey_waiting(commands, now)
            if self.paused:
                time.sleep(REPLAY_POLL_SECONDS)
            elif now >= self.due:
                return
            else:
                time.sleep(min(self.due - now, REPLAY_POLL_SECONDS) if commands else self.due - now)

    def obey_waiting(self, commands: Commands, now: float) -> None:
        waiting = commands.poll()
        for words in waiting:
            try:
                self.obey(words, now)
            except ValueError:
                pass
        if commands.closed:
            raise KeyboardInterrupt
        if waiting or now - self.reported_at >= REPLAY_REPORT_SECONDS:
            self.report()
            self.reported_at = now

    def obey(self, words: list[str], now: float) -> None:
        match words:
            case ["pause", *_]:
                self.paused = True
            case ["resume", *_]:
                self.paused = False
                self.due = now
            case ["speed", speed, *_] if float(speed) > 0:
                self.speed = float(speed)
            case ["loop", loop, *_]:
                self.loop = loop == "1"
            case ["seek", seconds, *_]:
                self.index = min(bisect.bisect_left(self.recorded_times, float(seconds)), self.recorded - 1)
                self.due = now
                if self.paused:
                    self.send_pose()

    def report(self) -> None:
        state = "paused" if self.paused else "playing" if self.index < self.recorded else "returning"
        print(f"AT {min(self.times[self.index], self.duration):.2f} {self.duration:.2f} {state}", flush=True)

    def send_pose(self) -> None:
        self.socket.sendto(for_simulator(format_sample(self.sent, time.time(), self.poses[self.index])), self.simulator_address)
        self.sent += 1

    def advance(self) -> bool:
        self.index += 1
        if self.index < len(self.poses):
            speed = self.speed if self.index < self.recorded else 1
            self.due += (self.times[self.index] - self.times[self.index - 1]) / speed
            return True
        if self.loop:
            self.index = 0
            self.due += self.sample_seconds / self.speed
        return self.loop


def replay(args: argparse.Namespace) -> int:
    samples = load_session(pathlib.Path(args.session))
    playback = Playback(samples, args)
    commands = Commands() if args.controls else None
    then_home = f", then {playback.way_home_seconds:.1f} s back to rest" if playback.way_home_seconds else ""
    print(
        f"Replaying {len(samples)} samples ({playback.duration:.1f} s) to {HOST}:{args.udp_port} at {args.speed:g}x"
        f"{then_home}{', looping' if args.loop else ''}. Ctrl-C to stop.",
        flush=True,
    )
    try:
        playback.play(commands)
    except KeyboardInterrupt:
        print()
    print(f"Sent {playback.sent} samples.")
    return 0


def listen(args: argparse.Namespace) -> int:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind((HOST, args.udp_port))
    except OSError as error:
        sys.exit(f"Cannot listen on {HOST}:{args.udp_port} ({error}). Is the simulator or another listener running?")
    sock.settimeout(1)
    print(f"Listening on {HOST}:{args.udp_port}. Ctrl-C to stop.")

    expected_seq = None
    window_start = time.perf_counter()
    received = lost = 0
    latencies = []
    values = None
    try:
        while True:
            try:
                data = sock.recv(1024)
            except TimeoutError:
                data = None
            if data:
                try:
                    seq, t, values = parse_sample(data.decode())
                except ValueError as error:
                    print(f"Bad datagram ({error}): {data!r}")
                    continue
                latencies.append((time.time() - t) * 1000)
                if expected_seq is not None and seq > expected_seq:
                    lost += seq - expected_seq
                expected_seq = seq + 1
                received += 1

            now = time.perf_counter()
            if now - window_start >= 1:
                if received:
                    print(
                        f"{received / (now - window_start):4.0f} Hz  lost {lost}  "
                        f"latency {statistics.median(latencies):.2f} ms (worst {max(latencies):.2f})  "
                        f"{describe(values)}"
                    )
                else:
                    print("   0 Hz  (nothing arriving)")
                window_start, received, lost, latencies = now, 0, 0, []
    except KeyboardInterrupt:
        print()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Stream, record and replay SO-101 leader arm joint angles.")
    parser.add_argument("--udp-port", type=int, default=PORT, help=f"UDP port on {HOST} (default: {PORT})")
    modes = parser.add_subparsers(dest="mode", required=True)

    live_parser = modes.add_parser("live", help="read the arm and send its angles")
    live_parser.add_argument("--port", help="serial port of the arm (default: auto-detect)")
    live_parser.add_argument("--hz", type=float, default=120, help="samples per second (default: 120)")
    live_parser.add_argument(
        "--record",
        nargs="?",
        const="",
        metavar="FILE",
        help="also save the session (default name: streamer/recordings/<date>-<time>.txt)",
    )
    live_parser.set_defaults(run=live)

    replay_parser = modes.add_parser("replay", help="send a saved session with its original timing")
    replay_parser.add_argument("session", help="file written by live --record")
    replay_parser.add_argument("--loop", action="store_true", help="start again after the last sample")
    replay_parser.add_argument("--speed", type=float, default=1, help="playback speed (default: 1)")
    replay_parser.add_argument(
        "--no-return", action="store_true", help="stop at the recording's last pose instead of going back to rest"
    )
    replay_parser.add_argument(
        "--controls",
        action="store_true",
        help="take pause, resume, speed, loop and seek commands on standard input (the simulator's menu uses this)",
    )
    replay_parser.set_defaults(run=replay)

    listen_parser = modes.add_parser("listen", help="print what arrives on the socket")
    listen_parser.set_defaults(run=listen)

    args = parser.parse_args()
    if getattr(args, "hz", 1) <= 0 or getattr(args, "speed", 1) <= 0:
        parser.error("--hz and --speed must be positive")
    return args.run(args)


if __name__ == "__main__":
    sys.exit(main())
