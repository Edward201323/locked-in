#!/usr/bin/env python3

import argparse
import contextlib
import math
import pathlib
import signal
import socket
import subprocess
import sys
import tempfile
import time

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import record  # noqa: E402
import stream_angles  # noqa: E402

HZ = 100


class PretendBus:
    def __init__(self, seconds_to_read=0):
        self.seconds_to_read = seconds_to_read

    def sync_read(self, name, num_retry=0):
        time.sleep(self.seconds_to_read)
        reading = dict.fromkeys(stream_angles.JOINTS, 0.0)
        reading["elbow_flex"] = 40 * math.sin(time.time())
        reading["gripper"] = 50.0
        return reading

    def disconnect(self, disable_torque=True):
        pass


def recorder(path: str, udp_port: int, armed: bool, seconds_to_read: float = 0) -> int:
    stream_angles.open_bus = lambda port, handshake=False: (PretendBus(seconds_to_read), {"pretend": True})
    stream_angles.find_port = lambda: "pretend arm"
    return stream_angles.live(argparse.Namespace(port=None, hz=HZ, record=path, udp_port=udp_port, armed=armed))


def saved(path: pathlib.Path) -> list[tuple[int, float]]:
    if not path.exists():
        return []
    lines = [line.split() for line in path.read_text().splitlines() if line and not line.startswith("#")]
    return [(int(fields[0]), float(fields[1])) for fields in lines if len(fields) >= 9]


def check(what: str, ok: bool, detail: str) -> None:
    print(f"{'ok  ' if ok else 'FAIL'}  {what}: {detail}")
    if not ok:
        sys.exit(1)


def check_armed(folder, start, arriving, until_it_sends):
    path = pathlib.Path(folder) / "take.txt"
    recorder_ = start(path)
    until_it_sends(recorder_)
    watched = arriving(0.7)
    check("armed: the arm is sent to the socket before go", watched > 50, f"{watched} samples in 0.7 s")
    check("armed: nothing is saved before go", not saved(path), f"{len(saved(path))} samples in the file")
    went = time.time()
    recorder_.stdin.write(b"go\n")
    recorder_.stdin.flush()
    arriving(1.0)
    recorder_.send_signal(signal.SIGINT)
    recorder_.wait(timeout=3)
    samples = saved(path)
    check("go: saving begins", 70 < len(samples) < 130, f"{len(samples)} samples saved in 1 s at {HZ} Hz")
    check("go: the first sample saved is the first after go", 0 <= samples[0][1] - went < 0.05,
          f"{(samples[0][1] - went) * 1000:.0f} ms after go")
    check("the file numbers its samples from 0", [seq for seq, _ in samples] == list(range(len(samples))),
          f"first {samples[0][0]}, last {samples[-1][0]}")


def check_go_while_the_arm_is_read(folder, start, arriving, until_it_sends):
    path = pathlib.Path(folder) / "slow-arm.txt"
    seconds_to_read = 0.3
    recorder_ = start(path, seconds_to_read=seconds_to_read)
    until_it_sends(recorder_)
    arriving(seconds_to_read / 3)
    went = time.time()
    recorder_.stdin.write(b"go\n")
    recorder_.stdin.flush()
    arriving(4 * seconds_to_read)
    recorder_.send_signal(signal.SIGINT)
    recorder_.wait(timeout=3)
    samples = saved(path)
    check("go while the arm is being read: what was measured before go is not saved", samples and samples[0][1] >= went,
          f"{(samples[0][1] - went) * 1000:.0f} ms after go" if samples else "nothing was saved")


def check_stopped_before_go(folder, start, arriving, until_it_sends):
    path = pathlib.Path(folder) / "called-off.txt"
    recorder_ = start(path)
    until_it_sends(recorder_)
    recorder_.send_signal(signal.SIGINT)
    recorder_.wait(timeout=3)
    check("stopped before go: no file is left", recorder_.returncode == 0 and not path.exists(),
          f"exit {recorder_.returncode}, file {'exists' if path.exists() else 'absent'}")


def check_whoever_was_to_say_go_is_gone(folder, start, arriving, until_it_sends):
    path = pathlib.Path(folder) / "abandoned.txt"
    recorder_ = start(path)
    until_it_sends(recorder_)
    recorder_.stdin.close()
    recorder_.wait(timeout=3)
    check(
        "whoever was to say go has gone: it stops, and no file is left",
        not path.exists(),
        f"exit {recorder_.returncode}",
    )


def check_not_armed(folder, start, arriving, until_it_sends):
    path = pathlib.Path(folder) / "plain.txt"
    recorder_ = start(path, armed=False)
    until_it_sends(recorder_)
    arriving(1.0)
    recorder_.send_signal(signal.SIGINT)
    recorder_.wait(timeout=3)
    check("not armed: it saves from the start", len(saved(path)) > 30, f"{len(saved(path))} samples")


def check_ended_by_force(folder, start, arriving):
    path = pathlib.Path(folder) / "cut-short.txt"
    arriving(0.1)
    recorder_ = start(path, armed=False)
    watched, until = 0, time.perf_counter() + 30
    while watched < 20 and time.perf_counter() < until:
        watched += arriving(0.05)
    recorder_.kill()
    recorder_.wait(timeout=3)
    samples = saved(path)
    check("ended by force: what the arm did until then is saved", watched >= 20 and len(samples) >= watched - 1,
          f"{len(samples)} samples saved, {watched} seen")


def check_which_file_is_recorded():
    asked = []
    record.live = lambda args: asked.append(args.record) or 0
    for name in ("wave", "wave.txt", "/a world/recordings/wave.txt"):
        sys.argv = ["record.py", name]
        record.main()
    loose = str(stream_angles.RECORDINGS / "wave.txt")
    check(
        "record.py: a name is one in streamer/recordings, a whole path that file",
        asked == [loose, loose, "/a world/recordings/wave.txt"],
        str(asked),
    )


def main() -> int:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((stream_angles.HOST, 0))
    sock.settimeout(0.05)
    port = sock.getsockname()[1]

    def start(path: pathlib.Path, armed: bool = True, seconds_to_read: float = 0) -> subprocess.Popen:
        command = [sys.executable, __file__, "--recorder", str(path), str(port), f"--read-takes={seconds_to_read}"] + (["--armed"] if armed else [])
        return subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL)

    def arriving(seconds: float) -> int:
        count, until = 0, time.perf_counter() + seconds
        while time.perf_counter() < until:
            try:
                sock.recv(1024)
                count += 1
            except TimeoutError:
                pass
        return count

    def forget_the_recorder_before() -> None:
        sock.setblocking(False)
        with contextlib.suppress(BlockingIOError):
            while sock.recv(1024): pass
        sock.settimeout(0.05)

    def until_it_sends(recorder_: subprocess.Popen) -> None:
        until = time.perf_counter() + 30
        while recorder_.poll() is None and time.perf_counter() < until:
            if arriving(0.01): return
        check("the recorder sends the arm", False, f"nothing came, and it ended with {recorder_.poll()}")

    with tempfile.TemporaryDirectory() as folder:
        for check_one in (
            check_armed, check_go_while_the_arm_is_read, check_stopped_before_go, check_whoever_was_to_say_go_is_gone, check_not_armed,
        ):
            forget_the_recorder_before()
            check_one(folder, start, arriving, until_it_sends)

    check_which_file_is_recorded()
    with tempfile.TemporaryDirectory() as folder:
        check_ended_by_force(folder, start, arriving)
    print("\nAll armed-recording checks passed.")
    return 0


if __name__ == "__main__":
    if sys.argv[1:2] == ["--recorder"]:
        read_takes = [float(word.partition("=")[2]) for word in sys.argv if word.startswith("--read-takes=")]
        sys.exit(recorder(sys.argv[2], int(sys.argv[3]), "--armed" in sys.argv, *read_takes))
    sys.exit(main())
