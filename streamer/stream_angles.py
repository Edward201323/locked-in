#!/usr/bin/env python3
"""Stream the SO-101 leader arm's joint angles over UDP, record them, replay them.

    python stream_angles.py live                  # arm -> socket
    python stream_angles.py live --record         # ... and save the session
    python stream_angles.py replay recordings/X.txt  # saved session -> socket, original timing, then back to rest
    python stream_angles.py listen                # print what arrives on the socket

One sample is one UDP datagram of plain text, eight space-separated fields:

    seq  t  shoulder_pan  shoulder_lift  elbow_flex  wrist_flex  wrist_roll  gripper

seq counts up from 0, t is Unix time in seconds, the five joint angles are in
radians and gripper is 0-1 (0 = closed). A recording holds the same lines plus
a ninth field, the motor read time in milliseconds, under a few '#' comment lines.

An angle of 0 is the middle that MEASURED_WITH, the calibration of 5 December
2026, gave the joint, and the gripper's 0 and 1 are its ends. REST and
simulator/joint_map.txt were measured with it. A later calibration may find
other ends and so another middle, but the same pose of the arm keeps the same
numbers: a motor counts the same place on the arm alike, less the homing offset
it stores. Only the turning wrist has no ends, so its 0 is what the last
calibration made it.

`replay --controls` is how the simulator's menu runs a replay: it then takes
commands on standard input, one to a line, and says where it has got to on
standard output about ten times a second.

    pause, resume     stop sending where it is; carry on from there
    speed N           play N times as fast from here on
    loop 1, loop 0    start again after the last sample, or do not
    seek SECONDS      jump to that many seconds into the recording

    AT 7.25 24.80 playing     7.25 s into a 24.80 s recording; the last word is
                              playing, paused or returning (on the way back to rest)

`live` is read-only: it never enables torque or writes to a servo.
"""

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

HOST, PORT = "127.0.0.1", 18400
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
CALIBRATION = pathlib.Path(
    os.environ.get("SO101_CALIBRATION")
    or pathlib.Path.home() / ".cache/huggingface/lerobot/calibration/teleoperators/so_leader/my_leader_arm.json"
)
MEASURED_WITH = {
    joint: {"id": number, "drive_mode": 0, "homing_offset": offset, "range_min": least, "range_max": most}
    for number, (joint, offset, least, most) in enumerate(
        (
            ("shoulder_pan", -917, 789, 3333),
            ("shoulder_lift", 1830, 861, 3023),
            ("elbow_flex", -612, 826, 3041),
            ("wrist_flex", -1268, 790, 3133),
            ("wrist_roll", -1106, 0, 4095),
            ("gripper", -1528, 2040, 3430),
        ),
        1,
    )
}
TURN = 4096
RECORDINGS = pathlib.Path(__file__).resolve().parent / "recordings"
READ_RETRIES = 1
STATUS_PERIOD = 0.5

REST = [math.radians(a) for a in (1.6, -94.2, 96.7, 78.7, 86.4)] + [0.13]
REST_WITHIN = 6
RETURN_SPEED = 60
GRIPPER_DEGREES = 122


def format_sample(seq: int, t: float, values: list[float]) -> str:
    return f"{seq} {t:.6f} " + " ".join(f"{v:.5f}" for v in values)


def parse_sample(text: str) -> tuple[int, float, list[float]]:
    """Read a datagram or a recording line; fields after the eighth are ignored."""
    fields = text.split()
    if len(fields) < 2 + len(JOINTS):
        raise ValueError(f"expected {2 + len(JOINTS)} fields, got {len(fields)}")
    return int(fields[0]), float(fields[1]), [float(f) for f in fields[2 : 2 + len(JOINTS)]]


def describe(values: list[float]) -> str:
    """Latest pose for the status line: joints in degrees, gripper in percent."""
    short = ("pan", "lift", "elbow", "wrist", "roll")
    joints = "  ".join(f"{name} {math.degrees(v):+6.1f}" for name, v in zip(short, values))
    return f"{joints}  grip {values[5] * 100:3.0f}%"


def pace(hz: float):
    """Yield `hz` times a second, without bursting to catch up after a stall."""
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


def moved_by(before: dict, now: dict) -> int:
    """How much more a motor counts at the same place on the arm when its joint is calibrated as `now` instead of `before`."""
    more = before["homing_offset"] - now["homing_offset"]
    apart = (now["range_min"] + now["range_max"] - before["range_min"] - before["range_max"]) / 2
    return more + TURN * round((apart - more) / TURN)


def scale(name: str, calibration: dict) -> tuple[int, int]:
    """The two counts of a motor between which the streamed value of its joint is worked out.

    They are the ends that MEASURED_WITH gave the joint, wherever `calibration` found them.
    """
    joint = calibration[name]
    if name == "wrist_roll":
        return joint["range_min"], joint["range_max"]
    first = MEASURED_WITH[name]
    more = moved_by(first, joint)
    return first["range_min"] + more, first["range_max"] + more


def connect(port: str, handshake: bool, calibration: dict | None = None):
    """Connect to an arm without the configure step, so nothing is written to it.

    The handshake pings every servo and raises if one is missing; reading does
    not need it, driving the arm does. With a calibration the servos' normalized
    readings are the streamed values, in degrees and percent.
    """
    from lerobot.motors import Motor, MotorCalibration, MotorNormMode
    from lerobot.motors.feetech import FeetechMotorsBus

    motors = {
        name: Motor(
            MEASURED_WITH[name]["id"],
            "sts3215",
            MotorNormMode.RANGE_0_100 if name == "gripper" else MotorNormMode.DEGREES,
        )
        for name in JOINTS
    }
    read_as = {}
    for name in JOINTS if calibration else ():
        low, high = scale(name, calibration)
        read_as[name] = MotorCalibration(**{**calibration[name], "range_min": low, "range_max": high})
    bus = FeetechMotorsBus(port=port, motors=motors, calibration=read_as)
    bus.connect(handshake=handshake)
    return bus


def stored_in_motors(bus) -> dict:
    """The calibration that the motors themselves hold, as LeRobot's file has it."""
    offsets, lows, highs = (
        bus.sync_read(register, normalize=False, num_retry=3)
        for register in ("Homing_Offset", "Min_Position_Limit", "Max_Position_Limit")
    )
    return {
        name: {
            "id": MEASURED_WITH[name]["id"],
            "drive_mode": 0,
            "homing_offset": int(offsets[name]),
            "range_min": int(lows[name]),
            "range_max": int(highs[name]),
        }
        for name in JOINTS
    }


def was_calibrated(calibration: dict) -> bool:
    return all((calibration[name]["range_min"], calibration[name]["range_max"]) != (0, TURN - 1) for name in JOINTS if name != "wrist_roll")


def open_bus(port: str, handshake: bool = False):
    """Connect to the calibrated arm, to read it or, with the handshake, to drive it.

    An arm is only driven if its motors hold the saved calibration: with that
    of another arm it would go to other poses than it is told.
    """
    if not CALIBRATION.exists():
        sys.exit(f"No calibration at {CALIBRATION}. Run streamer/calibrate_leader.py first.")
    saved = json.loads(CALIBRATION.read_text())
    if handshake and not was_calibrated(saved):
        sys.exit("The arm was not moved, because it was never calibrated. Run streamer/calibrate_leader.py first.")
    bus = connect(port, handshake, saved)
    if handshake and stored_in_motors(bus) != {name: saved[name] for name in JOINTS}:
        bus.disconnect(disable_torque=False)
        sys.exit(
            "The arm was not moved, because its motors don't hold the saved calibration of the leader arm:"
            " plug in the leader arm, or calibrate it with streamer/calibrate_leader.py."
        )
    return bus, saved


def live(args: argparse.Namespace) -> int:
    port = args.port or find_port()
    record_path = None
    if args.record is not None:
        record_path = pathlib.Path(args.record or RECORDINGS / time.strftime("%Y%m%d-%H%M%S.txt"))
        if record_path.exists():
            sys.exit(f"{record_path} already exists; pick another name.")
        record_path.parent.mkdir(parents=True, exist_ok=True)

    bus, saved_calibration = open_bus(port)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (HOST, args.udp_port)
    recording = record_path.open("x") if record_path else None
    if recording:
        recording.write(
            "# so101-angles v1\n"
            f"# columns: seq t_unix_s {' '.join(j + '_rad' for j in JOINTS[:5])} gripper_0to1 read_ms\n"
            f"# recorded {time.strftime('%Y-%m-%dT%H:%M:%S%z')} at {args.hz:g} Hz\n"
            f"# calibration: {json.dumps(saved_calibration)}\n"
        )

    print(f"Reading {port} at {args.hz:g} Hz, sending to {HOST}:{args.udp_port}. Ctrl-C to stop.")
    if recording:
        print(f"Recording to {record_path}")
    go = Commands() if recording and getattr(args, "armed", False) else None
    show_status = sys.stdout.isatty()
    seq = failed = saved = 0
    read_times = []
    started = status_at = time.perf_counter()
    status_seq = 0
    code = 0
    try:
        for _ in pace(args.hz):
            t = time.time()
            read_started = time.perf_counter()
            try:
                reading = bus.sync_read("Present_Position", num_retry=READ_RETRIES)
            except ConnectionError:
                failed += 1
                continue
            now = time.perf_counter()
            read_ms = (now - read_started) * 1000
            values = [math.radians(reading[name]) for name in JOINTS[:5]] + [reading["gripper"] / 100]

            sock.sendto(format_sample(seq, t, values).encode(), target)
            if go and (go.poll() or go.closed):
                if go.closed:
                    break
                go = None
                print("Recording started.", flush=True)
            if recording and not go:
                recording.write(f"{format_sample(saved, t, values)} {read_ms:.3f}\n")
                saved += 1
            seq += 1
            read_times.append(read_ms)

            if show_status and now - status_at >= STATUS_PERIOD:
                rate = (seq - status_seq) / (now - status_at)
                sys.stdout.write(f"\r{rate:4.0f} Hz  {describe(values)}\033[K")
                sys.stdout.flush()
                status_at, status_seq = now, seq
    except KeyboardInterrupt:
        pass
    except OSError as error:
        print(f"\nLost the serial port ({error}). Was the arm unplugged?", file=sys.stderr)
        code = 1
    finally:
        elapsed = time.perf_counter() - started
        if recording:
            recording.close()
            if not saved:
                record_path.unlink(missing_ok=True)
        try:
            bus.disconnect(disable_torque=False)
        except Exception:
            pass

    print(f"\nSent {seq} samples in {elapsed:.1f} s ({seq / elapsed:.1f} Hz), {failed} failed reads.")
    if read_times:
        print(f"Motor read time: median {statistics.median(read_times):.2f} ms, worst {max(read_times):.2f} ms.")
    if recording:
        # Counted in the file: Ctrl-C can come after a sample is written and before `saved` counts it.
        if saved:
            with record_path.open() as file:
                saved = sum(not line.startswith("#") for line in file)
        print(f"Saved {record_path} ({saved} samples)" if saved else "Nothing was recorded.")
    return code


def load_session(path: pathlib.Path) -> list[tuple[float, list[float]]]:
    if not path.is_file():
        sys.exit(f"No session file at {path}.")
    samples = []
    with path.open() as file:
        for number, line in enumerate(file, 1):
            if not line.strip() or line.startswith("#"):
                continue
            try:
                _, t, values = parse_sample(line)
            except ValueError as error:
                sys.exit(f"{path}:{number}: {error}")
            samples.append((t, values))
    if not samples:
        sys.exit(f"{path} has no samples.")
    return samples


def way_back(poses: list[list[float]], hz: float) -> list[list[float]]:
    """Poses that take the arm from where a recording ends back to rest, `hz` of them a second.

    Every joint goes straight there, starting and stopping gently, the one
    with furthest to go peaking at RETURN_SPEED. A recording that started at
    rest goes back to its own first pose; any other goes to REST. These poses
    are worked out here, not measured. Empty if the recording ends at rest.
    """
    last, home = poses[-1], poses[0]
    lift, elbow = JOINTS.index("shoulder_lift"), JOINTS.index("elbow_flex")
    if max(abs(math.degrees(home[joint] - REST[joint])) for joint in (lift, elbow)) > REST_WITHIN:
        home = REST
    scale = [math.degrees(1)] * 5 + [GRIPPER_DEGREES]
    apart = max(abs(a - b) * to_degrees for a, b, to_degrees in zip(last, home, scale))
    steps = math.ceil(apart / RETURN_SPEED * (math.pi / 2) * hz)
    track = []
    for step in range(1, steps):
        eased = (1 - math.cos(math.pi * step / steps)) / 2
        track.append([a + (b - a) * eased for a, b in zip(last, home)])
    return track + [list(home)] if steps else []


class Commands:
    """Lines arriving on standard input, taken without ever waiting for one."""

    def __init__(self, stream=None) -> None:
        self.stream = stream or sys.stdin
        self.fd = self.stream.fileno()
        self.unfinished = b""
        self.closed = False

    def poll(self) -> list[list[str]]:
        while not self.closed and select.select([self.fd], [], [], 0)[0]:
            data = os.read(self.fd, 4096)
            if not data:
                self.closed = True
                break
            self.unfinished += data
        *lines, self.unfinished = self.unfinished.split(b"\n")
        return [words for words in (line.decode(errors="replace").split() for line in lines) if words]


def replay(args: argparse.Namespace, commands: Commands | None = None) -> int:
    samples = load_session(pathlib.Path(args.session))
    first_t = samples[0][0]
    offsets = [t - first_t for t, _ in samples]
    duration = offsets[-1]
    step = statistics.median(b - a for a, b in zip(offsets, offsets[1:])) if len(offsets) > 1 else 1 / 120
    home = [] if args.no_return else way_back([values for _, values in samples], 1 / step)
    recorded = len(samples)
    times = offsets + [duration + number * step for number in range(1, len(home) + 1)]
    poses = [values for _, values in samples] + home
    speed, loop, paused = args.speed, args.loop, False
    if commands is None and args.controls:
        commands = Commands()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (HOST, args.udp_port)
    print(
        f"Replaying {len(samples)} samples ({duration:.1f} s) to {HOST}:{args.udp_port} at {args.speed:g}x"
        f"{f', then {len(home) * step:.1f} s back to rest' if home else ''}{', looping' if args.loop else ''}."
        " Ctrl-C to stop.",
        flush=True,
    )
    seq = 0

    def send(values: list[float]) -> None:
        nonlocal seq
        sock.sendto(format_sample(seq, time.time(), values).encode(), target)
        seq += 1

    def report(index: int) -> None:
        state = "paused" if paused else "playing" if index < recorded else "returning"
        print(f"AT {min(times[index], duration):.2f} {duration:.2f} {state}", flush=True)

    index = 0
    due = time.perf_counter()
    reported = 0.0
    try:
        while True:
            while True:
                now = time.perf_counter()
                if commands:
                    changed = False
                    for words in commands.poll():
                        changed = True
                        try:
                            if words[0] == "pause":
                                paused = True
                            elif words[0] == "resume":
                                paused, due = False, now
                            elif words[0] == "speed" and float(words[1]) > 0:
                                speed = float(words[1])
                            elif words[0] == "loop":
                                loop = words[1] == "1"
                            elif words[0] == "seek":
                                index = min(bisect.bisect_left(offsets, float(words[1])), recorded - 1)
                                due = now
                                if paused:
                                    send(poses[index])
                        except (IndexError, ValueError):
                            pass
                    if commands.closed:
                        raise KeyboardInterrupt
                    if changed or now - reported >= 0.1:
                        report(index)
                        reported = now
                if not paused and now >= due:
                    break
                if paused:
                    time.sleep(0.02)
                else:
                    time.sleep(min(due - now, 0.02) if commands else due - now)
            send(poses[index])
            index += 1
            if index == len(poses):
                if not loop:
                    break
                index = 0
                due += step / speed
            else:
                due += (times[index] - times[index - 1]) / (speed if index < recorded else 1)
    except KeyboardInterrupt:
        print()
    print(f"Sent {seq} samples.")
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
