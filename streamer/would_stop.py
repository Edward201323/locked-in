#!/usr/bin/env python3
import argparse
import contextlib
import sys

import play_on_arm
from rehearse import (
    ArmThatObeysAtOnce,
    ClockThatNeverWaits,
    DoesNotPlay,
    TheWayHome,
    calibration_of_the_real_arm,
    obedient_jaw,
    play_without_the_real_arm,
    ticks_at,
)
from stream_angles import JOINTS


class StopsHere(Exception):
    pass


class ArmInPhysics(ArmThatObeysAtOnce):
    def __init__(self, clock: ClockThatNeverWaits, calibration: dict) -> None:
        super().__init__(clock, play_on_arm.rest_pose(calibration), obedient_jaw, lambda *_: None)
        self.calibration = calibration
        self.position = dict(self.goal)
        self.seconds_of_recording = 0.0
        self.goals_to_the_start = self.goals_played = 0
        self.is_on_its_way_home = False

    def sets_off_home(self) -> None:
        self.is_on_its_way_home = True
        print("way_home", file=sys.__stdout__, flush=True)

    def sync_read(self, register: str, **_) -> dict[str, int]:
        if register != "Present_Position":
            return super().sync_read(register)
        self.let_time_pass()
        return dict(self.position)

    def let_time_pass(self) -> None:
        goal = play_on_arm.to_angles([self.goal[joint] for joint in JOINTS], self.calibration)
        words = " ".join(f"{value:.9f}" for value in (self.clock.now, self.seconds_of_recording, *goal))
        print(f"until {words}", file=sys.__stdout__, flush=True)
        answer = sys.stdin.readline()
        if not answer:
            sys.exit("Nobody says where the arm is.")
        self.position = dict(zip(JOINTS, ticks_at([float(word) for word in answer.split()], self.calibration)))


class WatchedDriver(play_on_arm.PatientDriver):
    def send(self, *args, **kwargs) -> None:
        if self.playback_place:
            self.bus.goals_played += 1
            seconds = (self.bus.goals_played - 1 - self.bus.goals_to_the_start) / play_on_arm.CONTROL_HZ
            self.bus.seconds_of_recording = min(max(seconds, 0.0), self.playback_place[1])
        try:
            super().send(*args, **kwargs)
        except play_on_arm.Blocked as why:
            if self.bus.is_on_its_way_home:
                raise
            raise StopsHere(f"{self.bus.seconds_of_recording:.6f} {why}") from None


class WatchedWayHome(TheWayHome):
    def go(self) -> None:
        self.driver.bus.sets_off_home()
        with contextlib.suppress(play_on_arm.Blocked):
            super().go()


class StaysWhereTheRecordingEnds:
    def __init__(self, *_, **__) -> None:
        pass

    def go(self) -> None:
        pass


def verdict_on(recording: str, calibration: dict, way_home: type) -> str:
    arm = ArmInPhysics(ClockThatNeverWaits(), calibration)
    the_real_one = play_on_arm.glide_path

    def glide_path(*args) -> list[list[int]]:
        path = the_real_one(*args)
        if not arm.is_on_its_way_home:
            arm.goals_to_the_start = len(path)
        return path

    try:
        play_without_the_real_arm(
            recording, arm, calibration, PatientDriver=WatchedDriver, WayHome=way_home, glide_path=glide_path
        )
    except DoesNotPlay as why:
        sys.exit(str(why))
    except StopsHere as stop:
        return f"stops {stop}"
    return "plays_to_the_end"


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Let play_on_arm.py play a recording on an arm in physics, and say when it would stop. It prints each goal and the time until which it holds, and reads back where the arm is then. The goals after the line way_home bring the arm back to rest."
    )
    parser.add_argument("recording")
    parser.add_argument("--again", action="store_true", help="after the answer, play it again for each line that comes in. The arm then stays where the recording ends")
    args = parser.parse_args()
    calibration = calibration_of_the_real_arm()
    way_home = StaysWhereTheRecordingEnds if args.again else WatchedWayHome
    print(verdict_on(args.recording, calibration, way_home), flush=True)
    while args.again and sys.stdin.readline():
        print(verdict_on(args.recording, calibration, way_home), flush=True)


if __name__ == "__main__":
    main()
