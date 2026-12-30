#!/usr/bin/env python3

import os
import pathlib
import subprocess
import sys
import tempfile
import time

TURN = [str(pathlib.Path(__file__).resolve().parent / "turn.sh")]
OLD_LOCK = "locked-in-one-at-a-time.lock"
SECONDS_TO_START = 10
SECONDS_THAT_SHOW_IT_WAITS = 0.7


class Job:
    def __init__(self, folder: pathlib.Path, name: str, how: list[str]):
        self.name, self.begun, self.stop = name, folder / f"{name}.begun", folder / f"{name}.stop"
        self.env = {key: value for key, value in os.environ.items() if key != "SO101_HAS_TURN"}
        self.env["SO101_TURNS"] = str(folder)
        until_told_or_folder_is_gone = f"while [ -e '{self.begun}' -a ! -e '{self.stop}' ]; do sleep 0.05; done"
        script = f"touch '{self.begun}'; {until_told_or_folder_is_gone}; exit 7"
        self.process = subprocess.Popen([*how, "/bin/sh", "-c", script], env=self.env, stderr=subprocess.DEVNULL)

    def runs(self) -> None:
        until = time.time() + SECONDS_TO_START
        while not self.begun.exists():
            assert time.time() < until, f"{self.name} did not start"
            time.sleep(0.02)

    def waits(self) -> None:
        time.sleep(SECONDS_THAT_SHOW_IT_WAITS)
        assert not self.begun.exists(), f"{self.name} started, but it had to wait"

    def end(self) -> None:
        self.stop.touch()
        assert self.process.wait(timeout=SECONDS_TO_START) == 7, f"the exit code of {self.name} was lost"


def main() -> None:
    with tempfile.TemporaryDirectory() as path:
        folder = pathlib.Path(path)
        jobs = []

        def start(name: str, how: list[str]) -> Job:
            jobs.append(Job(folder, name, how))
            return jobs[-1]

        old_way = ["lockf", "-k", str(folder / OLD_LOCK)]
        try:
            one, two = start("one", TURN), start("two", TURN)
            one.runs()
            two.runs()
            three = start("three", TURN)
            three.waits()
            one.process.kill()
            three.runs()
            print("Two jobs run at once, a third waits, and one ended by kill -9 frees its place.")

            alone = start("alone", [*TURN, "--alone"])
            alone.waits()
            two.end()
            alone.waits()
            three.end()
            alone.runs()
            print("A measurement waits for both.")

            also_alone = start("also alone", [*TURN, "--alone"])
            also_alone.waits()
            later, old = start("later", TURN), start("old", old_way)
            later.waits()
            old.waits()
            also_alone.waits()
            print("Beside it nothing starts: no job, no other measurement, nobody who takes the old lock with lockf.")
            alone.end()
            for job in (also_alone, later, old):
                job.stop.touch()
            for job in (also_alone, later, old):
                job.runs()
                job.end()
            print("After it all three get their turn.")

            old = start("old again", old_way)
            old.runs()
            beside = start("beside", TURN)
            beside.runs()
            third = start("third", TURN)
            third.waits()
            old.end()
            third.runs()
            beside.end()
            third.end()
            print("Who holds the old lock counts as one of the two.")

            hears = "import signal, sys; sys.exit(signal.getsignal(signal.SIGINT) is not signal.default_int_handler)"
            as_with_ampersand = ["/bin/sh", "-c", "trap '' INT; exec \"$@\"", "sh"]
            env = jobs[0].env
            without_turn = subprocess.run([*as_with_ampersand, sys.executable, "-c", hears], env=env)
            assert without_turn.returncode == 1, "this no longer makes a program ignore Ctrl-C"
            command = [*as_with_ampersand, *TURN, sys.executable, "-c", hears]
            with_turn = subprocess.run(command, env=env, stderr=subprocess.DEVNULL)
            assert with_turn.returncode == 0, "a command started in the background ignores Ctrl-C"
            print("A command started in the background can still be ended with Ctrl-C.")
        finally:
            for job in jobs:
                job.process.kill()


if __name__ == "__main__":
    main()
