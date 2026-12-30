#!/usr/bin/env python3
"""SO-101s that nobody anchored, in the real program: they stand by their own weight, tip over and are shown where they lie. Needs no arm; about two minutes.

    python simulator/test_play_loose.py              # everything
    python simulator/test_play_loose.py demo older   # only the scenarios whose name contains one of these
    python simulator/test_play_loose.py -v           # list every check

Works like test_play.py. That the real arm is sent the same whether the one on screen is loose, anchored or lies on the floor is in test_play_arm.py.
"""

import math
import shutil
import sys

import numpy as np

import check_fk
from menu_state import between, controls, is_tidy, materials, number, numbers, texts, things
from menu_steps import DELETE_ARM, NEW, OPEN_REAL_ARM, PICK_ARM, READ, from_toolbox, plays, save_as
from scene_files import TABLE, TABLE_TOP, moved_parts, open_scene, places, write_scene
from simulator_run import STREAMER, STUDIO, give_recordings_to, make_folder, named_in_the_command, run_in_turns, simulate
from test_play_arm import ON_SCREEN_ONLY, on_screen_only, pose

FOLDED = "0.02762 -1.7763029864195181 1.5569089278723629 1.4089265850398867 1.7692993877991494 0 0.10319929408849242"  # as saved by the program
AT_REST = [1.58, -93.28, 95.60, 78.73, 86.37, 0.13]  # in degrees, and how far the gripper is open
STRETCHED = "0 0 0 0 0 0 0.10319929408849242"  # so far ahead that it tips over
HELD = "While it shows the real arm, its base stays where you placed it, anchored or not."


def robot(name="SO-101", x=0.0, y=0.0, up=TABLE_TOP, turn=(0, 0, 0), joints=None, anchored=None) -> str:
    """The one without joints follows the arm. Worlds from before SO-101s could be loose say nothing of `anchored`."""
    how = 'follows_arm="true"' if joints is None else f'follows_arm="false" joints="{joints}"'
    held = "" if anchored is None else f' anchored="{"true" if anchored else "false"}"'
    return f'<part name="{name}" shape="so101" x="{x!r}" y="{y!r}" up="{up!r}" turn_x="{turn[0]!r}" turn_y="{turn[1]!r}" turn_z="{turn[2]!r}" {how}{held}/>'


def is_noted(state: dict, words: str) -> bool:
    """Whether the menu says so, over as many lines as it takes."""
    return words in " ".join(" ".join(text.words for text in texts(state)).split())


def tipped(name: str) -> str: return f"{name} tipped over. Anchor it to hold it down."


def base(state: dict, name="SO-101") -> np.ndarray:
    """From the axes of that robot to the room."""
    place, matrix = places(state)[name], np.eye(4)
    matrix[:3, :3], matrix[:3, 3] = place.rows, (place.x, place.y, place.z)
    return matrix


def leaning(state: dict, name="SO-101") -> float: return places(state)[name].upright()


def in_room(state: dict, link: str, key="arm_pose") -> np.ndarray:
    """Where a link of the arm has to be, worked out without the simulator from where its base is and how its joints stand."""
    return base(state) @ check_fk.expected(pose(state, key))[link]


def is_anchored(state: dict, name="SO-101") -> bool: return materials(state)[name].is_anchored


def anchor_decides(check, root, port):
    """Whether an SO-101 is held is up to Anchor, as for every other part. It is off for the one at the start and for each new one, and it is saved."""
    folder = make_folder(root, "anchor", {})
    pick = ["click-on Workspace", "click-on SO-101", "wait 0.1"]
    run = simulate(folder, port, [
        "wait 0.3", "state start", *pick, "state picked", "click-on Anchor", "wait 0.1", "state anchored", "click-on Copy", "wait 0.1", "state copied", "click-on Undo", "click-on Undo", "wait 0.1", "state undone",
        *pick, "click-on Anchored", "wait 0.1", "state toggled", *from_toolbox("SO-101"), "wait 0.1", "state new_one", "wheel 1000 300 400", *save_as("held"), "click-on World", "click-on held", "click-on Copy", "wait 0.1", READ, "click-on Home", *NEW, "wait 0.1", "state new_scene",
        *open_scene("held"), "state opened", *pick, "click-on Unanchor", "wait 0.1", "state let_go", "click-on Play physics", "wait 0.2", "state played", "click-on Anchored", "wait 0.1", "state held_again", "click-on Undo", "click-on Undo", "wait 0.1", "state let_go_undone",
        *open_scene("held copy"), "state world_copied", "quit"], STUDIO)
    check.ran_clean(run)
    check("the SO-101 at the start is not anchored, and the table is", not is_anchored(run["start"]) and is_anchored(run["start"], "table"), run["start"]["materials"])
    check("with it picked there are the button and the toggle", {"Anchor", "Anchored"} <= set(controls(run["picked"])), run["picked"]["controls"])
    check("the button anchors it", is_anchored(run["anchored"]) and "Unanchor" in controls(run["anchored"]) and run["anchored"]["scene_unsaved"] == "1", run["anchored"]["materials"])
    check("a copy is as its original", is_anchored(run["copied"], "SO-101-2"), run["copied"]["materials"])
    check("Undo lets go of it", not is_anchored(run["undone"]) and len(things(run["undone"])) == 2, run["undone"]["materials"])
    check("the toggle anchors it too", is_anchored(run["toggled"]), run["toggled"]["materials"])
    check("a new one from the Toolbox is loose beside it", is_anchored(run["new_one"]) and not is_anchored(run["new_one"], "SO-101-2"), run["new_one"]["materials"])
    check("New begins with a loose one", not is_anchored(run["new_scene"]), run["new_scene"]["materials"])
    check("what was saved comes back", run["opened"]["materials"] == run["new_one"]["materials"], run["opened"]["materials"])
    check("... also in a copy of that world", run["world_copied"]["scene"] == "held copy" and run["world_copied"]["materials"] == run["new_one"]["materials"], (run["world_copied"]["scene"], run["world_copied"]["materials"]))
    check("Unanchor lets go of it", not is_anchored(run["let_go"]), run["let_go"]["materials"])
    check("... and that is something to save, until Undo holds it again", [run[name]["scene_unsaved"] for name in ("opened", "let_go", "let_go_undone")] == ["0", "1", "0"] and is_anchored(run["let_go_undone"]), run["let_go_undone"]["materials"])
    check("while physics is on, Anchor resets it and holds the arm where it was placed", run["played"]["physics"] == "playing" and run["held_again"]["physics"] == "off" and is_anchored(run["held_again"]) and places(run["held_again"]) == places(run["let_go"]), (run["held_again"]["physics"], run["held_again"]["materials"]))
    for name in ("picked", "anchored"): is_tidy(check, name, run[name])


def begins_folded(check, root, port):
    """Until the sliders, a recording or the real arm lead it, the arm stands folded, as the real one rests. So does the one of each world that is opened and
    one that is added again. A loose one stands like that by its own weight, on the table and on the floor."""
    folder = make_folder(root, "folded", {})
    write_scene(folder, "on the floor", [], usual=(robot(up=0.0, anchored=False),))
    write_scene(folder, "older", [], usual=(robot(), TABLE))
    elsewhere = lambda name: ["pose 40 10 -20 30 0 0.5", "wait 0.1", f"state {name}_elsewhere"]
    play = lambda name: ["click-on Play physics", "wait 4", f"state {name}_stood", "click-on Reset", "wait 0.1"]
    looks = {"first": [], "new": NEW, "opened": open_scene("on the floor"), "older": open_scene("older"), "added again": [*DELETE_ARM, *from_toolbox("SO-101")]}
    run = simulate(folder, port, [step for name, steps in looks.items() for step in (*steps, "wait 0.3", f"state {name}", *play(name), *elsewhere(name))] +
                     [*NEW, "click-on Do not save", "wait 0.1", *ON_SCREEN_ONLY, *PICK_ARM, "wait-for have_ranges 1 5", "wait 0.5", "state sliders", "quit"], STUDIO)
    check.ran_clean(run)
    for name in looks:
        state, stood = run[name], run[f"{name}_stood"]
        check(f"{name}: it stands folded", max(abs(a - b) for a, b in zip(pose(state), AT_REST)) < 0.01, pose(state))
        check(f"{name}: it is in nothing, and nobody is warned", not state["inside_each_other"] and number(state, "arm_depth") <= 0 and state["status_is_warning"] == "0", (state["inside_each_other"], state["arm_depth"], state["status"]))
        check(f"{name}: played, it stays where it stands", places(stood)["SO-101"].from_(places(state)["SO-101"]) < 1e-4 and leaning(stood) < 0.05 and "tipped" not in stood["toast"], (stood["places"], stood["toast"]))
        check(f"{name}: ... and keeps its pose, but for what it sags", max(abs(a - b) for a, b in zip(pose(stood), AT_REST)) < 1, pose(stood))
        check(f"{name}: then it was led elsewhere", max(abs(a - b) for a, b in zip(pose(run[f"{name}_elsewhere"]), AT_REST)) > 50, pose(run[f"{name}_elsewhere"]))
    check("the sliders take it over where it stands", run["sliders"]["ik_shown"] == "1" and max(abs(a - b) for a, b in zip(pose(run["sliders"]), pose(run["first"]))) < 0.1, pose(run["sliders"]))
    check("... and it counts as clear of itself", number(run["sliders"], "self_depth") < 0, run["sliders"]["self_depth"])
    check("all but the one of the older world are loose", [is_anchored(run[name]) for name in looks] == [name == "older" for name in looks], [run[name]["materials"] for name in looks])


def stands_and_comes_back(check, root, port):
    """A loose SO-101 that nothing pushes stands as an anchored one does, and Reset puts all back to the last digit."""
    folder = make_folder(root, "stands", {})
    write_scene(folder, "two", [robot("SO-101-2", 0.0, -0.45, 0.0, joints=FOLDED, anchored=False)], usual=(robot(anchored=False), TABLE))
    run = simulate(folder, port, [*open_scene("two"), "state start", "click-on Play physics", "wait 4", "state stood", "wait 0.5", "state stood_later", "click-on Reset", "wait 0.1", "state reset", "quit"], STUDIO)
    check.ran_clean(run)
    start, stood = places(run["start"]), places(run["stood"])
    for name in ("SO-101", "SO-101-2"): check(f"{name} stands where it was placed", stood[name].from_(start[name]) < 1e-4 and leaning(run["stood"], name) < 0.05, (start[name], stood[name]))
    check("they are at rest, to the last digit", not moved_parts(run["stood"], run["stood_later"]) and run["stood"]["arm_pose"] == run["stood_later"]["arm_pose"], run["stood_later"]["places"])
    check("nothing is said of tipping over", "tipped" not in run["stood"]["toast"], run["stood"]["toast"])
    check("Reset puts all back", run["reset"]["places"] == run["start"]["places"], run["reset"]["places"])


def the_demo_tips_it_over(check, root, port):
    """The recording that comes with the program moves so quickly that a loose arm falls over. That is said once, and how to help it. Anchored it plays to its end."""
    for anchored in (False, True):
        folder = make_folder(root, f"demo-{anchored}", {})
        shutil.copy(STREAMER / "recordings" / "demo.txt", folder / "streamer" / "recordings" / "demo.txt")
        run = simulate(folder, port, ["wait 0.3", *(["click-on SO-101", "click-on Anchor"] if anchored else []), *on_screen_only("demo"), "state start", "click-on Play physics", *(step for n in range(24) for step in ("wait 0.5", f"state at_{n}")),
                                        "key 5", "wait 0.8", "state from_wrist", "click-on Reset", "wait 0.1", "state reset", "quit"], STUDIO)
        check.ran_clean(run)
        states = [run[f"at_{n}"] for n in range(24)]
        said = [state["toast"] for state in states]
        end = states[-1]
        if anchored:
            check("anchored: it stays where it was placed", all(places(state)["SO-101"] == places(run["start"])["SO-101"] for state in states), end["places"])
            check("anchored: nothing is said of tipping over", not any("tipped" in words for words in said), said)
            continue
        check("loose: it falls over", leaning(end) > 45, leaning(end))
        times = [n for n, words in enumerate(said) if words == tipped("SO-101")]
        check("loose: that is said, and what to do", times and max(leaning(state) for state in states[:times[0] + 1]) > 9, said)
        check("loose: ... once, for as long as other messages stay", times == list(range(times[0], times[-1] + 1)) and times[-1] < 20 and between(states[times[0]], states[times[-1]]) < 4.2, times)
        gripper, eye = in_room(run["from_wrist"], "gripper_link"), np.array(numbers(run["from_wrist"], "eye"))
        check("loose: the camera on its wrist went with it", np.linalg.norm(eye - gripper[:3, 3]) < 0.1 and run["from_wrist"]["from_wrist"] == "1", (eye, gripper[:3, 3]))
        check("loose: Reset puts it back", places(run["reset"])["SO-101"] == places(run["start"])["SO-101"], run["reset"]["places"])


def shown_where_it_lies(check, root, port):
    """An arm that has fallen over is shown there, with all that goes with it: its parts, the camera on its wrist and the ball at its gripper."""
    folder = make_folder(root, "lies", {})
    write_scene(folder, "leans", [], usual=(robot(up=0.1, turn=(50.0, 0.0, 20.0), anchored=False), TABLE))
    run = simulate(folder, port, [
        *open_scene("leans"), *ON_SCREEN_ONLY, "click-on SO-101", "state start", "shot start", "key 5", "wait 0.8", "state wrist_placed", "key 1", "wait 0.8", "click-on Play physics", "wait 3", "state lies", "shot lies",
        "dragpart SO-101 0 0", "wait 1.2", "state clicked", "slide Elbow 0.4", "slide Shoulder lift 0.5", "wait 4", "state posed", "shot posed",
        "dragball 30 -30", "wait 1.5", "state dragged", "wait 3", "state dragged_there", "key 5", "wait 0.8", "state wrist", "key 1", "wait 0.8", "click-on Reset", "wait 0.2",
        "state reset", "quit"], STUDIO)
    check.ran_clean(run)
    check("it has fallen on its side", places(run["lies"])["SO-101"].z < places(run["start"])["SO-101"].z - 0.03, (run["start"]["places"], run["lies"]["places"]))
    check("a click where it lies picks it", run["clicked"]["picked"] == "SO-101", run["clicked"]["picked"])
    for name in ("posed", "dragged_there"):
        ball, tip = np.array(numbers(run[name], "ik_target")), in_room(run[name], "gripper_frame_link", "slider_goal")[:3, 3]
        check(f"{name}: the ball is at the gripper of the arm that lies there", run[name]["ik_shown"] == "1" and np.linalg.norm(ball - tip) < 1e-4, (ball, tip))
    before, after = (pose(run[name], "slider_goal") for name in ("posed", "dragged"))
    check("the ball can be dragged there, and the arm goes with it", max(abs(a - b) for a, b in zip(before, after)) > 3, (before, after))
    check("... up to the mouse", number(run["dragged"], "ik_miss") < 0.01, run["dragged"]["ik_miss"])

    def eye_on_gripper(state):
        gripper = in_room(state, "gripper_link")
        return gripper[:3, :3].T @ (np.array(numbers(state, "eye")) - gripper[:3, 3])
    check("the camera on its wrist sits on the gripper where the arm lies", np.abs(eye_on_gripper(run["wrist"]) - eye_on_gripper(run["wrist_placed"])).max() < 1e-4, (eye_on_gripper(run["wrist"]), eye_on_gripper(run["wrist_placed"])))
    check("Reset puts it back", places(run["reset"])["SO-101"] == places(run["start"])["SO-101"], run["reset"]["places"])


def held_while_it_shows_the_real_arm(check, root, port):
    """The real arm, here on pretend servos, tells its angles and not where it went. So the base of the one on screen stays where it was placed, and that is said."""
    folder = make_folder(root, "follows", {})
    write_scene(folder, "in the air", [], usual=(robot(up=0.08, anchored=False), TABLE))
    pick = ["click-on SO-101", "wait 0.1"]
    follow = [*OPEN_REAL_ARM, "click-on Follow live arm", "wait-for source Live 3"]
    run = simulate(folder, port, [
        *open_scene("in the air"), *ON_SCREEN_ONLY, *pick, "state start", "click-on Play physics", "wait 1.5", "state fell", *follow, "wait 1", "wheel 1000 600 -400", "wait 0.1", "state live", "shot live",
        "click-on Pause physics", "wait 0.2", "state paused", "click-on Play physics", "wait 0.5", "state live_again", "click-on Stop following", "wait-for source None 5", "wait 1.5", "state let_go", "quit"], STUDIO)
    check.ran_clean(run)
    start = places(run["start"])["SO-101"]
    check("loose it falls onto the table", start.z - places(run["fell"])["SO-101"].z > 0.045, run["fell"]["places"])
    for name in ("live", "paused", "live_again"):
        check(f"{name}: its base is back where it was placed, to the last digit", places(run[name])["SO-101"] == start, run[name]["places"])
        check(f"{name}: that is said where Anchored is", is_noted(run[name], HELD) and "Anchored" in controls(run[name]), texts(run[name]))
    check("it is still loose", not is_anchored(run["live"]), run["live"]["materials"])
    # Stretched out as the pretend arm is, it tips over. How far its base gets by that is no measure: it may turn about a point near its middle.
    check("once it follows no more it falls again", leaning(run["live_again"]) == 0 and leaning(run["let_go"]) > 10, run["let_go"]["places"])
    check("... and the note is gone", not is_noted(run["let_go"], HELD), texts(run["let_go"]))
    is_tidy(check, "live", run["live"])


def every_robot_has_weight(check, root, port):
    """Not only the one that follows the arm: each has its weight, its motors and its own Anchor. Whichever tips over is named."""
    folder = make_folder(root, "several", {})
    write_scene(folder, "four", [robot("left", 0.0, 0.5, 0.0, joints=STRETCHED, anchored=False), robot("right", 0.0, -0.5, 0.0, joints=STRETCHED, anchored=False),
                                   robot("held", 0.0, 1.0, 0.0, joints=STRETCHED, anchored=True)], usual=(robot(anchored=False), TABLE))
    run = simulate(folder, port, [*open_scene("four"), "state start", "shot start", "click-on Play physics", *(step for n in range(20) for step in ("wait 0.5", f"state at_{n}")), "shot end", "click-on Reset", "wait 0.1", "state reset", "quit"], STUDIO)
    check.ran_clean(run)
    said = [run[f"at_{n}"]["toast"] for n in range(20)]
    heard = [words for n, words in enumerate(said) if words and words != ([""] + said)[n]]
    check("the two that tip over are named, one after the other", sorted(heard) == [tipped("left"), tipped("right")], said)
    end, start = places(run["at_19"]), places(run["start"])
    check("the anchored one and the one that is folded stand", end["held"] == start["held"] and end["SO-101"].from_(start["SO-101"]) < 1e-4, run["at_19"]["places"])
    check("the others lie", min(leaning(run["at_19"], name) for name in ("left", "right")) > 10, run["at_19"]["places"])
    check("Reset puts all back", run["reset"]["places"] == run["start"]["places"], run["reset"]["places"])


# A world that was saved before SO-101s could be loose: gravity as on Jupiter, no table, and an arm that hangs over another.
OLDER = """<scene version="3" floor="-0.032400259705825822" gravity="24.800000000000001">
    <view x="0.3494934059861482" y="-1.70496309981557" z="1.1649860053018779" heading="109.35312499999975" pitch="-26.695312499999904" table_grid="false"/>
    {arms}
</scene>
"""


def older_worlds_open_anchored(check, root, port):
    """What was saved before says nothing of it. There every SO-101 was held, and so it is still."""
    folder = make_folder(root, "older", {})
    shutil.copy(STREAMER / "recordings" / "demo.txt", folder / "streamer" / "recordings" / "show.txt")
    file = write_scene(folder, "older", [])
    file.write_text(OLDER.format(arms="\n    ".join([robot(x=-0.21755525582005153, y=-0.04949468257063698, up=0.23533943700376864), robot("SO-101-3", -0.25, -0.37, 0.0, joints=FOLDED), robot("SO-101-5", -0.23, -0.07, 0.0, joints=FOLDED)])))
    give_recordings_to(folder, "older")
    run = simulate(folder, port, [*open_scene("older"), *ON_SCREEN_ONLY, "state start", "click-on Play physics", "wait 2", "state stood", "click-on Reset", *PICK_ARM, *plays("show"), "click-on Play physics", *(step for n in range(10) for step in ("wait 1", f"state at_{n}")), "quit"], STUDIO)
    check.ran_clean(run)
    names = ("SO-101", "SO-101-3", "SO-101-5")
    check("all three are anchored", all(is_anchored(run["start"], name) for name in names), run["start"]["materials"])
    states = [run["stood"], *(run[f"at_{n}"] for n in range(10))]
    check("they stay where they were placed, whatever the one above plays", all(state["places"] == run["start"]["places"] for state in states), states[-1]["places"])
    check("... which moves", max(math.dist(pose(a)[:5], pose(b)[:5]) for a, b in zip(states, states[1:])) > 20, states[-1]["arm_pose"])
    check("nothing is said of tipping over", not any("tipped" in state["toast"] for state in states), states[-1]["toast"])


SCENARIOS = [anchor_decides, begins_folded, stands_and_comes_back, the_demo_tips_it_over, shown_where_it_lies, held_while_it_shows_the_real_arm, every_robot_has_weight, older_worlds_open_anchored]


if __name__ == "__main__":
    sys.exit(run_in_turns([named_in_the_command(SCENARIOS)], "loose arms"))
