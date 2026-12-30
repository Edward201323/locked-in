#!/usr/bin/env python3
"""Several SO-101s at once, each with a job of its own, in the real program. Needs no arm; about two minutes.

    python simulator/test_arms.py             # everything
    python simulator/test_arms.py wrist       # only the scenarios whose name contains this
    python simulator/test_arms.py -v          # list every check

Works like test_play.py. `arm_poses` in a state is where each arm is on screen, and `chosen_arm` the one that the sliders, the orange ball and the
wrist view are for. `only_one_reaches_the_real_arm` are the two that keep the real arm safe: they run the real scripts against pretend servos.
"""

import math
import pathlib
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np

import check_fk
import menu_steps
from menu_state import controls, is_tidy, number, numbers, says, texts, things
from menu_steps import BOX, NEW, PICK_ARM, SWITCH_ON, open_world, plays, plays_on_arm, save_as
from scene_files import TABLE_TOP, open_scene, part, write_scene
from simulator_run import REST, STREAMER, STUDIO, give_recordings_to, make_folder, named_in_the_command, run_in_turns, simulate, wave
from test_openables import MENU_TOP
from test_play_arm import PRETEND_SERVOS
from test_play_loose import FOLDED, base, is_noted, robot

ONE, TWO, THREE, FOUR = "SO-101", "SO-101-2", "SO-101-3", "SO-101-4"
PLACES = {ONE: (0.0, 0.0), TWO: (0.0, 0.45), THREE: (0.0, -0.45), FOUR: (0.0, 0.9)}
TABLE = part("table", "table", (1.2, 2.0, TABLE_TOP), (0.3, 0.2, 0.0), material="Wood", anchored=True)
UP = [0, -40, -60, 40, 0, 0.4]
LEFT, RIGHT, NOD = [45, -50, -20, 50, 30, 0.8], [-60, -30, -60, 20, -40, 0.1], [10, -60, 20, 70, 0, 0.6]
WAYS = {"left": [(1.5, UP), (1.5, LEFT)], "right": [(1, UP), (1.5, RIGHT), (1, UP), (1, RIGHT)], "nod": [(1, NOD), (1, UP), (1, NOD)]}
LASTS = {name: way[-1][1] for name, way in WAYS.items()}
PLAYS = {ONE: "left", TWO: "right", THREE: "nod"}


def rad(pose) -> list: return [*(math.radians(turn) for turn in pose[:5]), pose[5]]
def deg(pose) -> list: return [*(math.degrees(turn) for turn in pose[:5]), pose[5]]


def recording(way: list, start=None) -> list:
    """From rest through poses, each reached in so many seconds and with no jerk."""
    samples, before, began = [(1000.0, list(REST))], list(REST), 1000.0
    for seconds, to in way:
        goal = rad(to)
        for k in range(1, int(seconds * 120) + 1):
            share = (1 - math.cos(math.pi * k / (seconds * 120))) / 2
            samples.append((began + k / 120, [a + share * (b - a) for a, b in zip(before, goal)]))
        before, began = goal, began + seconds
    return samples


def with_job(arm: str, job: str = "", of: str = "") -> str:
    words = f' job="{job}"' + (f' recording="{of}"' if of else "") if job else ""
    return arm.replace("/>", words + "/>")


def arms(jobs: dict, anchored=True) -> list:
    return [with_job(robot(name, *PLACES[name], joints=None if name == ONE else FOLDED, anchored=anchored), *job) for name, job in jobs.items()]


def world(root, name: str, jobs: dict, recordings=None, anchored=True, things=()) -> pathlib.Path:
    folder = make_folder(root, name, recordings or {name: recording(way) for name, way in WAYS.items()})
    write_scene(folder, "arms", list(things), usual=(*arms(jobs, anchored), TABLE))
    give_recordings_to(folder, "arms")
    return folder


def poses(state: dict) -> dict:
    """In degrees, and the gripper from 0 to 1."""
    return {name: deg([float(word) for word in words.split()]) for name, words in (text.split(":") for text in state["arm_poses"].split("|"))}


def apart(a: list, b: list) -> float:
    return max(*(abs(x - y) for x, y in zip(a[:5], b[:5])), 100 * abs(a[5] - b[5]))


def jobs(state: dict) -> dict:
    return {name: (kind, of) for name, kind, of in (text.split(":") for text in state["jobs"].split("|"))}


AT_REST = deg(REST)
THERE = ["wait 0.3", "wait-for chosen_moving 0 20", "wait 0.2"]
PLAY_ARMS = ["untick Physics", "click-on Play physics"]


def three_play_three_recordings(check, root, port):
    """One press starts three recordings on three arms, with physics on or off, and one press puts all back."""
    playing = {name: ("recording", of) for name, of in PLAYS.items()}
    folder = world(root, "three", playing)
    run = simulate(folder, port, [*open_scene("arms"), "wait 0.2", "state before", *PLAY_ARMS, "wait 1", "state under_way", "wait 5.5", "state ended", "shot ended", "wait 0.2",
                                    "click-on Reset", "wait 0.2", "state after", "tick Physics", "click-on Play physics", "wait 1", "state physics_under_way", "wait 6", "state physics_ended", "click-on Reset", "wait 0.2", "state physics_after", "quit"], STUDIO)
    check.ran_clean(run)
    before, ended = run["before"], run["ended"]
    check("each arm has its own recording", jobs(before) == playing, before["jobs"])
    check("they begin at rest", all(apart(pose, AT_REST) < 0.1 for pose in poses(before).values()), poses(before))
    check("under way all three are somewhere else", min(apart(poses(run["under_way"])[a], poses(run["under_way"])[b]) for a, b in ((ONE, TWO), (TWO, THREE), (ONE, THREE))) > 3 and run["under_way"]["physics"] == "off", poses(run["under_way"]))
    for name, of in PLAYS.items():
        check.near(f"{of}, without physics: {name} ends in its last pose", apart(poses(ended)[name], LASTS[of]), 0, 1)
    for after, how in (("after", "without physics"), ("physics_after", "with physics")):
        check(f"{how}: one press ends all, and all stands where it stood", all(run[after][key] == before[key] for key in ("arm_poses", "places", "parts", "undo_steps")) and run[after]["jobs_on"] == "0" and run[after]["physics"] == "off", run[after]["arm_poses"])
    check("the arms are said to be at work", [run[state]["following"].startswith("Playing ") for state in ("before", "under_way", "after")] == [False, True, False], run["under_way"]["following"])
    check("... and nobody is told to pick a source then", "Pick a source" not in run["under_way"]["status"] + run["under_way"]["toast"], run["under_way"]["status"])
    check("with physics they play too", run["physics_under_way"]["physics"] == "playing" and all(apart(pose, AT_REST) > 5 for pose in poses(run["physics_under_way"]).values()), poses(run["physics_under_way"]))
    check("the real arm was never meant", all(run[state]["motors_on"] == "0" and run[state]["source"] == "None" for state in ("under_way", "ended", "physics_ended")), run["ended"]["source"])

    for name, of in PLAYS.items():
        folder = world(root, f"alone-{of}", {other: ("recording", PLAYS[other]) if other == name else ("",) for other in PLAYS})
        alone = simulate(folder, port, [*open_scene("arms"), "wait 0.2", "click-on Play physics", "wait 7", "state ended", "quit"], STUDIO)
        check.ran_clean(alone)
        check.near(f"{of}, with physics: {name} ends where it ends alone", apart(poses(run["physics_ended"])[name], poses(alone["ended"])[name]), 0, 0.1)
        check.near(f"{of}, with physics: ... and that is near its last pose", apart(poses(alone["ended"])[name][:5] + [0], LASTS[of][:5] + [0]), 0, 6)
        check("... while the others hold still", all(apart(poses(alone["ended"])[other], AT_REST) < 6 for other in PLAYS if other != name), poses(alone["ended"]))


def jobs_are_part_of_the_world(check, root, port):
    """A job is chosen in Properties, and is saved, copied and undone with the arm. Two arms can have the same recording."""
    folder = world(root, "jobs", {ONE: ("",), TWO: ("",)})
    run = simulate(folder, port, [
        *open_scene("arms"), "wait 0.2", "state old", f"click-on {TWO}", "wait 0.1", "state properties", "shot properties", "wait 0.2", "click-on Recording", "wait 0.1", "state some", "click-on nod", "wait 0.1", "state nod", "shot job", "wait 0.2",
        *MENU_TOP, f"click-on {ONE}", "click-on Recording", "wait 0.1", "click-on left", "wait 0.1", "click-on nod", "wait 0.1", "state both", "click-on Undo", "wait 0.1", "state undone", "click-on Sliders", "wait 0.1", "state sliders",
        *MENU_TOP, f"click-on {TWO}", "click-on Copy", "wait 0.1", "state copied", *MENU_TOP, *save_as("with jobs"), "wait 0.2", *NEW, "wait 0.1", "state new", *open_world("with jobs"), "wait 0.2", "state opened",
        "click-on Workspace", "click-on nod", "wait 0.1", "click-on Rename", "type ^nodding", "key enter", "wait 0.5", "state renamed", *MENU_TOP, "click-on Play physics", "wait 0.6", "state plays", "click-on Reset", "wait 0.1", "quit"], STUDIO)
    check.ran_clean(run)
    check("arms from before there were jobs hold still", jobs(run["old"]) == {ONE: ("hold_still", ""), TWO: ("hold_still", "")}, run["old"]["jobs"])
    is_tidy(check, "the Properties of an arm", run["nod"])
    check("the arm that is picked gets a recording", jobs(run["some"])[TWO][0] == "recording" and jobs(run["some"])[ONE] == ("hold_still", ""), run["some"]["jobs"])
    check("... the one that is clicked", jobs(run["nod"])[TWO] == ("recording", "nod"), run["nod"]["jobs"])
    check("two may have the same one", jobs(run["both"]) == {ONE: ("recording", "nod"), TWO: ("recording", "nod")}, run["both"]["jobs"])
    check("each choice is undone by itself", jobs(run["undone"]) == {ONE: ("recording", "left"), TWO: ("recording", "nod")}, run["undone"]["jobs"])
    check("the sliders are a job too", jobs(run["sliders"])[ONE] == ("sliders", ""), run["sliders"]["jobs"])
    check("a copy has the job of its original", jobs(run["copied"])[THREE] == ("recording", "nod"), run["copied"]["jobs"])
    check("a new world has none", jobs(run["new"]) == {ONE: ("hold_still", "")}, run["new"]["jobs"])
    check("saved and opened again all are there", jobs(run["opened"]) == jobs(run["copied"]) and run["opened"]["scene_unsaved"] == "0", run["opened"]["jobs"])
    check("a recording that gets another name stays the job of its arms", jobs(run["renamed"])[TWO] == jobs(run["renamed"])[THREE] == ("recording", "nodding"), run["renamed"]["jobs"])
    check("... and is played by both", all(apart(poses(run["plays"])[name], AT_REST) > 5 for name in (TWO, THREE)), poses(run["plays"]))

    folder = world(root, "gone", {ONE: ("recording", "left"), TWO: ("recording", "no such one")})
    run = simulate(folder, port, [*open_scene("arms"), "wait 0.2", f"click-on {TWO}", "wheel 1000 600 -400", "wait 0.2", "state picked", *MENU_TOP, "click-on Play physics", "wait 1", "state plays", "quit"], STUDIO)
    check.ran_clean(run)
    check("a recording that is gone is said to be", is_noted(run["picked"], "no such one is not among the recordings of this world. Pick another one."), texts(run["picked"]))
    check("... and when the world plays its arm holds still", apart(poses(run["plays"])[TWO], AT_REST) < 6 < apart(poses(run["plays"])[ONE], AT_REST) and TWO in run["plays"]["status"], (run["plays"]["status"], poses(run["plays"])))


def a_new_name_reaches_the_file(check, root, port):
    """The world that is saved asks for its recordings by name. One that gets another name is asked for by that one from then on, without saving, and nothing else in the file changes."""
    old = {ONE: ("recording", "nod"), TWO: ("recording", "nod"), THREE: ("recording", "left"), FOUR: ("recording", "nod/SO-101")}
    folder = world(root, "new-name", old)
    file = folder / "scenes" / "arms" / "scene.xml"
    file.write_text(file.read_text().replace("<part ", '<part of_a_newer_version="kept" ', 1))
    file.write_text(re.sub(r'<part ([^>]*name="table")', r'<part recording="nod" \1', file.read_text()))
    before = file.read_text()
    asked = lambda text, one="nodding": text.replace('recording="nod', f'recording="{one}').replace(f'<part recording="{one}"', '<part recording="nod"')
    rename = ["click-on Workspace", "click-on nod", "wait 0.1", "click-on Rename", "type ^nodding", "key enter", "wait 0.5"]
    everything = lambda text: [(element.tag, element.attrib) for element in ET.fromstring(text).iter()]
    run = simulate(folder, port, [*open_scene("arms"), "wait 0.2", *rename, "state renamed", "quit"], STUDIO)
    check.ran_clean(run)
    check("the recording has its new name, and the world still counts as saved", (run["renamed"]["status"], run["renamed"]["scene_unsaved"]) == ("Renamed nod to nodding.", "0"), (run["renamed"]["status"], run["renamed"]["scene_unsaved"]))
    check("the file asks for the new name, and all else in it is as it was", everything(file.read_text()) == everything(asked(before)) and '<part recording="nod"' in before, file.read_text())
    run = simulate(folder, port, [*open_scene("arms"), "wait 0.2", "state opened", *PLAY_ARMS, "wait 0.8", "state plays", "quit"], STUDIO)
    check.ran_clean(run)
    check("opened again its arms have the recording", jobs(run["opened"]) == {ONE: ("recording", "nodding"), TWO: ("recording", "nodding"), THREE: ("recording", "left"), FOUR: ("recording", "nodding/SO-101")}, run["opened"]["jobs"])
    check("... and play it", all(apart(poses(run["plays"])[name], AT_REST) > 5 for name in (ONE, TWO)), poses(run["plays"]))

    folder = world(root, "new-name-unsaved", old)
    file = folder / "scenes" / "arms" / "scene.xml"
    run = simulate(folder, port, [*open_scene("arms"), *BOX, "click-on Workspace", *rename, "state renamed", "quit"], STUDIO)
    check.ran_clean(run)
    check("what was not saved stays unsaved", run["renamed"]["scene_unsaved"] == "1" and "box" not in file.read_text() and 'recording="nodding"' in file.read_text(), file.read_text())

    folder = world(root, "new-name-undone", {ONE: ("recording", "left"), TWO: ("recording", "left")})
    steps = [*open_scene("arms"), *PICK_ARM, *plays("nod"), "state chosen", "key cmd-s", "wait-for scene_busy 0 20", "wait 0.2", *BOX, "click-on World", "wait 0.1", "click-on arms", "click-on Open", "wait 0.1", "click-on Do not save", "wait 0.5", "state again",
             "click-on Home", *rename, "key cmd-z", "wait 0.2", "state undone", "quit"]
    run = simulate(folder, port, steps, STUDIO)
    check.ran_clean(run)
    check("Undo back to before the world was opened again still asks for the new name", jobs(run["chosen"])[ONE] == ("recording", "nod") and "box-1" in things(run["undone"]) and "box-1" not in things(run["again"]) and jobs(run["undone"])[ONE] == ("recording", "nodding"), (run["chosen"]["jobs"], run["undone"]["jobs"]))

    folder = make_folder(root, "new-name-came-along", {"brings": recording(WAYS["nod"])})
    run = simulate(folder, port, ["wait 0.3", "click-on World", "wait 0.1", "click-on Two arms", "wait 0.4", "state other", "click-on New", "wait 0.4", "click-on Home", *(step.replace("nod", "brings", 1) if step == "click-on nod" else step for step in rename), "state renamed", "key cmd-z", "wait 0.3", "state undone", "quit"], STUDIO)
    check.ran_clean(run)
    check("... but not in a default world that brings one of the same name along", run["renamed"]["status"] == "Renamed brings to nodding." and jobs(run["undone"]) == jobs(run["other"]) and ("recording", "brings") in jobs(run["other"]).values(), (run["renamed"]["status"], run["other"]["jobs"], run["undone"]["jobs"]))

    folder = world(root, "new-name-refused", old)
    file = folder / "scenes" / "arms" / "scene.xml"
    before = file.read_bytes()
    (file.parent / "scene.xml.unfinished").mkdir()
    run = simulate(folder, port, [*open_scene("arms"), "wait 0.2", *rename, "state renamed", "quit"], STUDIO)
    check.ran_clean(run)
    check("a file that cannot be written is said, and the world counts as not saved", "the saved world still asks for nod" in run["renamed"]["status"] and (run["renamed"]["status_is_warning"], run["renamed"]["scene_unsaved"]) == ("1", "1") and file.read_bytes() == before,
      (run["renamed"]["status"], run["renamed"]["scene_unsaved"]))


def the_picked_arm_is_moved(check, root, port):
    """One set of sliders and one orange ball, for the arm that is picked. The others go on with what they do."""
    long = {"long": recording([(2, UP), (2, LEFT), (2, UP), (2, RIGHT), (2, UP), (2, LEFT), (2, UP), (2, RIGHT)])}
    folder = world(root, "sliders", {ONE: ("recording", "long"), TWO: ("sliders",), THREE: ("sliders",), FOUR: ("",)}, long)
    for physics in (False, True):
        how = "with physics" if physics else "without physics"
        play = ["click-on Play physics", "wait 0.2"] if physics else PLAY_ARMS
        run = simulate(folder, port, [
            *open_scene("arms"), "wait 0.2", f"click-on {TWO}", "wait 0.1", "state start", *play, "wait 0.2", "state on", "slide Shoulder lift 0.35", "slide Elbow 0.55", "wait 2.5", "state two_moved", "shot two", "wait 0.2",
            f"click-on {THREE}", "wait 0.1", "state three_picked", "slide Shoulder pan 0.7", "slide Shoulder lift 0.3", "wait 2.5", "state three_moved", f"click-on {FOUR}", "wait 0.1", "state four_picked", "slide Shoulder pan 0.7", "wait 2.5", "state four_moved", f"click-on {ONE}", "wait 0.1", "state one_picked",
            f"click-on {TWO}", "wait 0.1", "state two_again", "click-on Reset", "wait 0.2", "state after", "quit"], STUDIO)
        check.ran_clean(run)
        now = {name: poses(run[name]) for name in run.states}
        still = 3 if physics else 0.01
        check(f"{how}: the sliders are ready for the one that is picked", run["on"]["chosen_arm"] == TWO and run["on"]["chosen_usable"] == "1" and run["on"]["chosen_moved_by"] == "job", (run["on"]["chosen_arm"], run["on"]["chosen_moved_by"]))
        check(f"{how}: they move it", apart(now["on"][TWO], now["two_moved"][TWO]) > 20, now["two_moved"][TWO])
        check(f"{how}: ... and not the other one that has them too", apart(now["on"][THREE], now["two_moved"][THREE]) < still, now["two_moved"][THREE])
        check(f"{how}: then they move the next one that is picked", run["three_picked"]["chosen_arm"] == THREE and apart(now["three_picked"][THREE], now["three_moved"][THREE]) > 20, now["three_moved"][THREE])
        check(f"{how}: ... and the first one stays where it was left", apart(now["three_picked"][TWO], now["three_moved"][TWO]) < still, now["three_moved"][TWO])
        check(f"{how}: meanwhile the recording goes on", apart(now["on"][ONE], now["two_moved"][ONE]) > 5 and apart(now["two_moved"][ONE], now["three_moved"][ONE]) > 5, now["three_moved"][ONE])
        check(f"{how}: one that holds still is moved by them too, at once", apart(now["four_picked"][FOUR], now["four_moved"][FOUR]) > 20, now["four_moved"][FOUR])
        check(f"{how}: one that plays cannot be, and its recording stands there instead of them", run["one_picked"]["chosen_usable"] == "0" and "Shoulder pan" not in controls(run["one_picked"]) and {"long", "Loop"} <= set(controls(run["one_picked"])), controls(run["one_picked"]))
        check(f"{how}: with the first one picked again the sliders stand where it is", apart(deg(numbers(run["two_again"], "chosen_pose")), now["two_again"][TWO]) < 0.01, run["two_again"]["chosen_pose"])
        check(f"{how}: at the end all stand where they stood", run["after"]["arm_poses"] == run["start"]["arm_poses"] and run["after"]["parts"] == run["start"]["parts"], run["after"]["arm_poses"])
        is_tidy(check, f"the sliders, {how}", run["two_moved"])


def an_arm_is_posed(check, root, port):
    """While nothing plays the sliders and the ball change how the picked arm is placed: saved, undone, and never into the table."""
    folder = world(root, "posed", {ONE: ("",), TWO: ("",)})
    run = simulate(folder, port, [
        *open_scene("arms"), "wait 0.2", f"click-on {TWO}", "wait 0.1", "wait 0.1", "state start", "state page", "shot page", "wait 0.2", "slide Shoulder pan 0.7", *THERE, "state turned", "slide Elbow 0.4", *THERE, "state posed", "dragball 60 -40", *THERE, "state pulled",
        "slide Shoulder lift 1", *THERE, "state low", "click-on Undo", "wait 0.1", "state undone_1", "click-on Undo", "click-on Undo", "wait 0.1", "state undone_3", "click-on Undo", "wait 0.1", "state undone_4", "quit"], STUDIO)
    check.ran_clean(run)
    steps = lambda name: number(run[name], "undo_steps") - number(run["start"], "undo_steps")
    now = {name: poses(run[name]) for name in run.states}
    check("the page is that of the picked arm", says(run["page"], TWO) and "Shoulder pan" in controls(run["page"]) and "Real arm" not in controls(run["page"]), controls(run["page"]))
    check("a slider turns its joint", apart(now["start"][TWO], now["turned"][TWO]) > 10 and now["turned"][TWO][1:] == now["start"][TWO][1:], now["turned"][TWO])
    check("each is one step to undo", [steps(name) for name in ("turned", "posed", "pulled", "low")] == [1, 2, 3, 4], [steps(name) for name in ("turned", "posed", "pulled", "low")])
    check("the orange ball pulls it", run["page"]["ik_shown"] == "1" and apart(now["posed"][TWO], now["pulled"][TWO]) > 2, now["pulled"][TWO])
    check("the arm that follows never moved", all(run[name]["arm_pose"] == run["start"]["arm_pose"] for name in run.states), run["low"]["arm_pose"])
    links = check_fk.expected(now["low"][TWO])
    check("it does not go into the table", min(link[2, 3] for name, link in links.items() if name in ("gripper_frame_link", "gripper_link")) > -0.002, {name: round(float(link[2, 3]), 4) for name, link in links.items()})
    check("undo takes back one after the other", (run["undone_1"]["arm_poses"], run["undone_3"]["arm_poses"], run["undone_4"]["arm_poses"]) == (run["pulled"]["arm_poses"], run["turned"]["arm_poses"], run["start"]["arm_poses"]), run["undone_4"]["arm_poses"])


def the_wrist_view_goes_round(check, root, port):
    """Key 5 looks from the wrist of the arm that is picked, and again from the next one. The chip says whose it is."""
    folder = world(root, "wrist", {ONE: ("",), TWO: ("recording", "left"), THREE: ("recording", "nod")})
    run = simulate(folder, port, [
        *open_scene("arms"), "wait 0.2", f"click-on {TWO}", "key 5", "wait 0.2", "state two", "shot two", "wait 0.2", "key 5", "wait 0.2", "state three", "key 5", "wait 0.2", "state one", "key 5", "wait 0.2", "state two_again",
        "click-on Play physics", "wait 2", "state two_plays", "key 5", "wait 0.2", "state three_plays", "shot three-plays", "wait 0.2", "key 1", menu_steps.THERE, "state home", "key 5", "wait 0.2", "state back", "click-on View", "click-on Wrist (5)", "wait 0.2", "state by_button", "quit"], STUDIO)
    check.ran_clean(run)

    def off(state: dict, name: str) -> float:
        """How far the eye is from the camera on that arm's gripper, in millimetres."""
        gripper = base(state, name) @ check_fk.expected(poses(state)[name])["gripper_link"]
        return 1000 * float(np.linalg.norm(np.linalg.inv(gripper) @ np.array([*numbers(state, "eye"), 1]) - np.array([*EYE, 1])))
    EYE = [0, 0, 0]
    first = run["one"]
    gripper = base(first, ONE) @ check_fk.expected(poses(first)[ONE])["gripper_link"]
    EYE = list((np.linalg.inv(gripper) @ np.array([*numbers(first, "eye"), 1]))[:3])
    check("the eye is at the gripper", np.linalg.norm(EYE) < 0.12, EYE)
    for state, name in (("two", TWO), ("three", THREE), ("one", ONE), ("two_again", TWO), ("two_plays", TWO), ("three_plays", THREE), ("back", THREE), ("by_button", ONE)):
        check(f"{state}: one looks from {name}", run[state]["chosen_arm"] == name and off(run[state], name) < 1, (run[state]["chosen_arm"], off(run[state], name)))
        check(f"{state}: ... and it is said", f"Wrist of {name}" in run[state]["texts"], run[state]["chosen_arm"])
    check("another view is no wrist", "Wrist of" not in run["home"]["texts"].replace("Wrist of the", "") and run["home"]["from_wrist"] == "0", run["home"]["from_wrist"])


def the_arm_is_sent_the_same(check, root, port, name: str, begin: list, steps: list):
    """On pretend servos: while three other arms play, what the program sends to the scripts that move the real arm, and what those send to its motors, is
    byte for byte what they are sent when nothing else moves. The first of the steps switch its motors on: while something plays on screen that cannot be begun."""
    long = {"wave": wave(5), **{name: recording([(2, to) for _ in range(20) for to in (UP, last)]) for name, last in LASTS.items()}}
    aside = [f"click-on {FOUR}", "wait 0.1", "slide Shoulder pan 0.1", "slide Shoulder lift 0.3", "wait 1.5", "state aside", f"click-on {ONE}", "wait 0.1"]

    def told(name: str, how: str, steps: list) -> tuple:
        others = {TWO: ("recording", "right"), THREE: ("recording", "nod"), FOUR: ("sliders",)} if how != "alone" else {TWO: ("",), THREE: ("",), FOUR: ("",)}
        folder = world(root, f"{name}-{how}", {ONE: ("",), **others}, long)
        for script in ("drive_arm.py", "play_on_arm.py"):
            (folder / "streamer" / script).write_text(f"#!{sys.executable}\n" + PRETEND_SERVOS.format(streamer=str(STREAMER)))
        play = {"alone": [], "without physics": PLAY_ARMS, "with physics": ["click-on Play physics"]}[how]
        between = [step for each in steps for step in ([each, *aside] if how != "alone" and name == "sliders" and each == "state slid_1" else [each])]
        run = simulate(folder, port, [*open_scene("arms"), "wait 0.2", *begin, *play, *between, "quit"], STUDIO, timeout=200)
        check.ran_clean(run)
        return run, *((folder / "streamer" / log).read_bytes() for log in ("heard.log", "sent.log"))

    once = lambda log: b"\n".join(line for line, before in zip(log.split(b"\n"), [None, *log.split(b"\n")]) if line != before)
    _, heard, sent = told(name, "alone", steps)
    check(f"{name}: the motors were sent many goals", once(sent).count(b"Goal_Position") > 200, once(sent).count(b"Goal_Position"))
    for how in ("without physics", "with physics"):
        run, heard_so, sent_so = told(name, how, steps)
        check(f"{name}, {how}: the motors were on", run["end"]["motors_on"] == "1", run["end"]["source"])
        check(f"{name}, {how}: ... and the others moved", all(max(apart(poses(run["slid_0"])[other], poses(state)[other]) for state in run.states.values()) > 2 for other in (TWO, THREE)), [poses(state) for state in run.states.values()])
        check(f"{name}, {how}: the script heard the same, byte for byte", heard_so == heard, (heard, heard_so))
        check(f"{name}, {how}: ... and so did the motors", once(sent_so) == once(sent), (len(once(sent)), len(once(sent_so))))
        if "aside" in run.states: check(f"{name}, {how}: the sliders of another arm moved that one meanwhile", apart(poses(run["aside"])[FOUR], AT_REST) > 10 and run["aside"]["motors_on"] == "1", poses(run["aside"])[FOUR])


def only_one_reaches_the_real_arm_by_sliders(check, root, port):
    slides = [("Elbow", 0.3), ("Shoulder lift", 0.55), ("Shoulder pan", 0.2)]
    begin = [*SWITCH_ON, "wait-for have_ranges 1 5", "wait 0.5"]
    steps = [*(step for n, (name, to) in enumerate(slides) for step in (f"slide {name} {to}", "wait 6.5", f"state slid_{n}")), "state end", "click-on Stop: back to rest", "wait-for source None 30"]
    the_arm_is_sent_the_same(check, root, port, "sliders", begin, steps)


def only_one_reaches_the_real_arm_by_recording(check, root, port):
    steps = ["wait 3", "state slid_0", "wait 3", "state end", "wait-for source None 30"]
    the_arm_is_sent_the_same(check, root, port, "recording", plays_on_arm(), steps)


def each_goes_on(check, root, port):
    """An arm that is on its way, to rest or to where its sliders are, gets there also when another arm or thing is picked meanwhile, and two can be on their way at
    once. Without physics each way is one step to undo."""
    for mode in ("without physics", "with physics"):
        folder = world(root, f"goes-on-{mode.split()[0]}", {ONE: ("sliders",), TWO: ("sliders",)})
        plays = ["click-on Play physics", "wait 0.3"] if mode == "with physics" else []
        run = simulate(folder, port, [
            *open_scene("arms"), *plays, f"click-on {TWO}", "wait 0.1", "state start", "slide Shoulder pan 0.9", "slide Elbow 0.6", "wait 4", "state posed", "click-on Back to rest", "wait 0.3", f"click-on {ONE}", "wait 0.1", "state left",
            "slide Shoulder pan 0.2", "wait 0.3", "click-on table", "wait 0.1", "state both_go", "wait 5", "state arrived", f"click-on {TWO}", "wait 0.3", "state again", *([] if plays else ["click-on Undo", "wait 0.1", "state undone", "click-on Undo", "wait 0.1", "state undone_twice"]), "quit"], STUDIO)
        check.ran_clean(run)
        at = {name: poses(state) for name, state in run.states.items()}
        near = 3 if plays else 0.5
        check(f"{mode}: it was on its way to rest when the other one was picked", apart(at["left"][TWO], at["posed"][TWO]) > 2 and apart(at["left"][TWO], at["start"][TWO]) > 20, at["left"][TWO])
        check(f"{mode}: then both are on their way", apart(at["both_go"][TWO], at["left"][TWO]) > 5 and apart(at["both_go"][ONE], at["left"][ONE]) > 2, at["both_go"])
        check(f"{mode}: it gets to rest all the same", apart(at["arrived"][TWO], at["start"][TWO]) < near, (at["arrived"][TWO], at["start"][TWO]))
        check(f"{mode}: ... and the other one to where its sliders are", abs(at["arrived"][ONE][0] - math.degrees(-1.92 + 0.2 * 3.84)) < near, at["arrived"][ONE])
        check(f"{mode}: picked again it stays there", apart(at["again"][TWO], at["arrived"][TWO]) < near and run["again"]["chosen_moving"] == "0", at["again"][TWO])
        if plays: continue
        check("one step takes back the way of the last one", apart(at["undone"][ONE], at["start"][ONE]) < 0.1 and apart(at["undone"][TWO], at["arrived"][TWO]) < 0.1, at["undone"])
        check("... and the next one that to rest", apart(at["undone_twice"][TWO], at["posed"][TWO]) < 0.1, at["undone_twice"])


def played_on_the_way(check, root, port):
    """Play while arms are still on their way: they get to where their sliders are, in the physics. Reset puts them where they were at Play."""
    folder = world(root, "played-on-the-way", {ONE: ("sliders",), TWO: ("sliders",)})
    run = simulate(folder, port, [
        *open_scene("arms"), "state start", f"click-on {TWO}", "wait 0.1", "slide Shoulder pan 0.85", "wait 0.2", f"click-on {ONE}", "wait 0.1", "slide Shoulder pan 0.15", "wait 0.3", "state before", "click-on Play physics", "wait 0.1", "state played", "wait 5",
        "state arrived", "click-on Reset", "wait 0.3", "state reset", "wait 2", "state stands", "quit"], STUDIO)
    check.ran_clean(run)
    at = {name: poses(state) for name, state in run.states.items()}
    wanted = {ONE: math.degrees(-1.92 + 0.15 * 3.84), TWO: math.degrees(-1.92 + 0.85 * 3.84)}
    for name in (ONE, TWO):
        check(f"{name} was on its way at Play", 2 < apart(at["played"][name], at["start"][name]) and abs(at["played"][name][0] - wanted[name]) > 5, at["played"][name])
        check("... and gets there while physics is on", abs(at["arrived"][name][0] - wanted[name]) < 3 and run["arrived"]["physics"] == "playing", (at["arrived"][name], wanted[name]))
        check("Reset puts it where it was at Play, and there it stays", sorted((at["before"][name][0], at["reset"][name][0], at["played"][name][0]))[1] == at["reset"][name][0] and apart(at["stands"][name], at["reset"][name]) < 0.1, (at["before"][name], at["reset"][name], at["played"][name], at["stands"][name]))


SCENARIOS = [played_on_the_way, each_goes_on, three_play_three_recordings, jobs_are_part_of_the_world, a_new_name_reaches_the_file, the_picked_arm_is_moved, an_arm_is_posed, the_wrist_view_goes_round,
             only_one_reaches_the_real_arm_by_sliders, only_one_reaches_the_real_arm_by_recording]


if __name__ == "__main__":
    sys.exit(run_in_turns([named_in_the_command(SCENARIOS)], "arms"))
