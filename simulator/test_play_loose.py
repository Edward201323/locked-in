#!/usr/bin/env python3
"""SO-101s that nobody anchored, in the real program: they stand by their own weight, tip over and are shown where they lie. Needs no arm; about two minutes.

    python simulator/test_play_loose.py              # everything
    python simulator/test_play_loose.py demo older   # only the scenarios whose name contains one of these
    python simulator/test_play_loose.py -v           # list every check

Works like test_play.py. That the real arm is sent the same whether the one on screen is loose, anchored or lies on the floor is in test_play_arm.py.
"""
import math
import pathlib
import shutil
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import check_fk  # noqa: E402
import test_menu as M  # noqa: E402
import test_play as Y  # noqa: E402
import test_play_arm as R  # noqa: E402

FOLDED = "0.02762 -1.7763029864195181 1.5569089278723629 1.4089265850398867 1.7692993877991494 0 0.10319929408849242"  # as saved by the program
AT_REST = [1.58, -93.28, 95.60, 78.73, 86.37, 0.13]  # in degrees, and how far the gripper is open
STRETCHED = "0 0 0 0 0 0 0.10319929408849242"  # so far ahead that it tips over
HELD = "While it shows the real arm, its base stays where you placed it, anchored or not."


def robot(name="SO-101", x=0.0, y=0.0, up=Y.TABLE_TOP, turn=(0, 0, 0), joints=None, anchored=None) -> str:
    """The one without joints follows the arm. Worlds from before SO-101s could be loose say nothing of `anchored`."""
    how = 'follows_arm="true"' if joints is None else f'follows_arm="false" joints="{joints}"'
    held = "" if anchored is None else f' anchored="{"true" if anchored else "false"}"'
    return f'<part name="{name}" shape="so101" x="{x!r}" y="{y!r}" up="{up!r}" turn_x="{turn[0]!r}" turn_y="{turn[1]!r}" turn_z="{turn[2]!r}" {how}{held}/>'


def is_noted(state: dict, words: str) -> bool:
    """Whether the menu says so, over as many lines as it takes."""
    return words in " ".join(" ".join(text.words for text in M.texts(state)).split())


def tipped(name: str) -> str: return f"{name} tipped over. Anchor it to hold it down."


def base(state: dict, name="SO-101") -> np.ndarray:
    """From the axes of that robot to the room."""
    place, matrix = Y.places(state)[name], np.eye(4)
    matrix[:3, :3], matrix[:3, 3] = place.rows, (place.x, place.y, place.z)
    return matrix


def leaning(state: dict, name="SO-101") -> float: return Y.places(state)[name].upright()


def in_room(state: dict, link: str, key="arm_pose") -> np.ndarray:
    """Where a link of the arm has to be, worked out without the simulator from where its base is and how its joints stand."""
    return base(state) @ check_fk.expected(R.pose(state, key))[link]


def is_anchored(state: dict, name="SO-101") -> bool: return M.materials(state)[name].is_anchored


def anchor_decides(c, root, port):
    """Whether an SO-101 is held is up to Anchor, as for every other part. It is off for the one at the start and for each new one, and it is saved."""
    folder = M.make_folder(root, "anchor", {})
    pick = ["click-on Workspace", "click-on SO-101", "wait 0.1"]
    run = M.simulate(folder, port, [
        "wait 0.3", "state start", *pick, "state picked", "click-on Anchor", "wait 0.1", "state anchored", "click-on Copy", "wait 0.1", "state copied", "click-on Undo", "click-on Undo", "wait 0.1", "state undone",
        *pick, "click-on Anchored", "wait 0.1", "state toggled", *M.from_toolbox("SO-101"), "wait 0.1", "state new_one", "wheel 1000 300 400", *M.save_as("held"), "click-on World", "click-on held", "click-on Copy", "wait 0.1", M.READ, "click-on Home", *M.NEW, "wait 0.1", "state new_scene",
        *Y.open_scene("held"), "state opened", *pick, "click-on Unanchor", "wait 0.1", "state let_go", "click-on Play physics", "wait 0.2", "state locked", "click-on Stop physics", "wait 0.1", "click-on Undo", "wait 0.1", "state let_go_undone",
        *Y.open_scene("held copy"), "state world_copied", "quit"], M.STUDIO)
    c.ran_clean(run)
    c("the SO-101 at the start is not anchored, and the table is", not is_anchored(run["start"]) and is_anchored(run["start"], "table"), run["start"]["materials"])
    c("with it picked there are the button and the toggle", {"Anchor", "Anchored"} <= set(M.controls(run["picked"])), run["picked"]["controls"])
    c("the button anchors it", is_anchored(run["anchored"]) and "Unanchor" in M.controls(run["anchored"]) and run["anchored"]["scene_unsaved"] == "1", run["anchored"]["materials"])
    c("a copy is as its original", is_anchored(run["copied"], "SO-101-2"), run["copied"]["materials"])
    c("Undo lets go of it", not is_anchored(run["undone"]) and len(M.things(run["undone"])) == 2, run["undone"]["materials"])
    c("the toggle anchors it too", is_anchored(run["toggled"]), run["toggled"]["materials"])
    c("a new one from the Toolbox is loose beside it", is_anchored(run["new_one"]) and not is_anchored(run["new_one"], "SO-101-2"), run["new_one"]["materials"])
    c("New begins with a loose one", not is_anchored(run["new_scene"]), run["new_scene"]["materials"])
    c("what was saved comes back", run["opened"]["materials"] == run["new_one"]["materials"], run["opened"]["materials"])
    c("... also in a copy of that world", run["world_copied"]["scene"] == "held copy" and run["world_copied"]["materials"] == run["new_one"]["materials"], (run["world_copied"]["scene"], run["world_copied"]["materials"]))
    c("Unanchor lets go of it", not is_anchored(run["let_go"]), run["let_go"]["materials"])
    c("... and that is something to save, until Undo holds it again", [run[name]["scene_unsaved"] for name in ("opened", "let_go", "let_go_undone")] == ["0", "1", "0"] and is_anchored(run["let_go_undone"]), run["let_go_undone"]["materials"])
    c("while physics is on it cannot be changed", run["locked"]["physics"] == "playing" and is_anchored(run["locked"]) == is_anchored(run["let_go"]), run["locked"]["materials"])
    for name in ("picked", "anchored"): M.is_tidy(c, name, run[name])


def begins_folded(c, root, port):
    """Until the sliders, a recording or the real arm lead it, the arm stands folded, as the real one rests. So does the one of each world that is opened and
    one that is added again. A loose one stands like that by its own weight, on the table and on the floor."""
    folder = M.make_folder(root, "folded", {})
    Y.write_scene(folder, "on the floor", [], usual=(robot(up=0.0, anchored=False),))
    Y.write_scene(folder, "older", [], usual=(robot(), Y.TABLE))
    elsewhere = lambda name: ["pose 40 10 -20 30 0 0.5", "wait 0.1", f"state {name}_elsewhere"]
    play = lambda name: ["click-on Play physics", "wait 4", f"state {name}_stood", "click-on Stop physics", "wait 0.1"]
    looks = {"first": [], "new": M.NEW, "opened": Y.open_scene("on the floor"), "older": Y.open_scene("older"), "added again": [*M.DELETE_ARM, *M.from_toolbox("SO-101")]}
    run = M.simulate(folder, port, [step for name, steps in looks.items() for step in (*steps, "wait 0.3", f"state {name}", *play(name), *elsewhere(name))] +
                     [*M.NEW, "click-on Do not save", "wait 0.1", *R.ON_SCREEN_ONLY, "click-on Arm", "click-on Edit servos / move gripper", "wait-for have_ranges 1 5", "wait 0.5", "state sliders", "quit"], M.STUDIO)
    c.ran_clean(run)
    for name in looks:
        state, stood = run[name], run[f"{name}_stood"]
        c(f"{name}: it stands folded", max(abs(a - b) for a, b in zip(R.pose(state), AT_REST)) < 0.01, R.pose(state))
        c(f"{name}: it is in nothing, and nobody is warned", not state["inside_each_other"] and M.number(state, "arm_depth") <= 0 and state["status_is_warning"] == "0", (state["inside_each_other"], state["arm_depth"], state["status"]))
        c(f"{name}: played, it stays where it stands", Y.places(stood)["SO-101"].from_(Y.places(state)["SO-101"]) < 1e-4 and leaning(stood) < 0.05 and "tipped" not in stood["toast"], (stood["places"], stood["toast"]))
        c(f"{name}: ... and keeps its pose, but for what it sags", max(abs(a - b) for a, b in zip(R.pose(stood), AT_REST)) < 1, R.pose(stood))
        c(f"{name}: then it was led elsewhere", max(abs(a - b) for a, b in zip(R.pose(run[f"{name}_elsewhere"]), AT_REST)) > 50, R.pose(run[f"{name}_elsewhere"]))
    c("the sliders take it over where it stands", run["sliders"]["ik_shown"] == "1" and max(abs(a - b) for a, b in zip(R.pose(run["sliders"]), R.pose(run["first"]))) < 0.1, R.pose(run["sliders"]))
    c("... and it counts as clear of itself", M.number(run["sliders"], "self_depth") < 0, run["sliders"]["self_depth"])
    c("all but the one of the older world are loose", [is_anchored(run[name]) for name in looks] == [name == "older" for name in looks], [run[name]["materials"] for name in looks])


def stands_and_comes_back(c, root, port):
    """A loose SO-101 that nothing pushes stands as an anchored one does, and Stop puts all back to the last digit."""
    folder = M.make_folder(root, "stands", {})
    Y.write_scene(folder, "two", [robot("SO-101-2", 0.0, -0.45, 0.0, joints=FOLDED, anchored=False)], usual=(robot(anchored=False), Y.TABLE))
    run = M.simulate(folder, port, [*Y.open_scene("two"), "state start", "click-on Play physics", "wait 4", "state stood", "wait 0.5", "state stood_later", "click-on Stop physics", "wait 0.1", "state stopped", "quit"], M.STUDIO)
    c.ran_clean(run)
    start, stood = Y.places(run["start"]), Y.places(run["stood"])
    for name in ("SO-101", "SO-101-2"): c(f"{name} stands where it was placed", stood[name].from_(start[name]) < 1e-4 and leaning(run["stood"], name) < 0.05, (start[name], stood[name]))
    c("they are at rest, to the last digit", not Y.moved_parts(run["stood"], run["stood_later"]) and run["stood"]["arm_pose"] == run["stood_later"]["arm_pose"], run["stood_later"]["places"])
    c("nothing is said of tipping over", "tipped" not in run["stood"]["toast"], run["stood"]["toast"])
    c("Stop puts all back", run["stopped"]["places"] == run["start"]["places"], run["stopped"]["places"])


def the_demo_tips_it_over(c, root, port):
    """The recording that comes with the program moves so quickly that a loose arm falls over. That is said once, and how to help it. Anchored it plays to its end."""
    for anchored in (False, True):
        folder = M.make_folder(root, f"demo-{anchored}", {})
        shutil.copy(M.STREAMER / "recordings" / "demo.txt", folder / "streamer" / "recordings" / "demo.txt")
        run = M.simulate(folder, port, ["wait 0.3", *(["click-on SO-101", "click-on Anchor"] if anchored else []), *R.on_screen_only("demo"), "state start", "click-on Play physics", *R.PLAY, *(step for n in range(24) for step in ("wait 0.5", f"state at_{n}")),
                                        "key 5", "wait 0.8", "state from_wrist", "click-on Home", "click-on Stop physics", "wait 0.1", "state stopped", "quit"], M.STUDIO)
        c.ran_clean(run)
        states = [run[f"at_{n}"] for n in range(24)]
        said = [state["toast"] for state in states]
        end = states[-1]
        if anchored:
            c("anchored: it stays where it was placed", all(Y.places(state)["SO-101"] == Y.places(run["start"])["SO-101"] for state in states), end["places"])
            c("anchored: nothing is said of tipping over", not any("tipped" in words for words in said), said)
            continue
        c("loose: it falls over", leaning(end) > 45, leaning(end))
        times = [n for n, words in enumerate(said) if words == tipped("SO-101")]
        c("loose: that is said, and what to do", times and max(leaning(state) for state in states[:times[0] + 1]) > 9, said)
        c("loose: ... once, for as long as other messages stay", times == list(range(times[0], times[-1] + 1)) and times[-1] < 20 and M.between(states[times[0]], states[times[-1]]) < 4.2, times)
        gripper, eye = in_room(run["from_wrist"], "gripper_link"), np.array(M.numbers(run["from_wrist"], "eye"))
        c("loose: the camera on its wrist went with it", np.linalg.norm(eye - gripper[:3, 3]) < 0.1 and run["from_wrist"]["from_wrist"] == "1", (eye, gripper[:3, 3]))
        c("loose: Stop puts it back", Y.places(run["stopped"])["SO-101"] == Y.places(run["start"])["SO-101"], run["stopped"]["places"])


def shown_where_it_lies(c, root, port):
    """An arm that has fallen over is shown there, with all that goes with it: its parts, the camera on its wrist and the ball at its gripper."""
    folder = M.make_folder(root, "lies", {})
    Y.write_scene(folder, "leans", [], usual=(robot(up=0.1, turn=(50.0, 0.0, 20.0), anchored=False), Y.TABLE))
    run = M.simulate(folder, port, [
        *Y.open_scene("leans"), *R.ON_SCREEN_ONLY, "click-on SO-101", "state start", "shot start", "key 5", "wait 0.8", "state wrist_placed", "key 1", "wait 0.8", "click-on Play physics", "wait 3", "state lies", "shot lies",
        "dragpart SO-101 0 0", "wait 1.2", "state clicked", "click-on Arm", "click-on Edit servos / move gripper", "wait-for have_ranges 1 5", "slide Elbow 0.4", "slide Shoulder lift 0.5", "wait 4", "state posed", "shot posed",
        "dragball 30 -30", "wait 1.5", "state dragged", "wait 3", "state dragged_there", "key 5", "wait 0.8", "state wrist", "key 1", "wait 0.8", "click-on Done", "wait-for source None 10", "click-on Home", "click-on Stop physics", "wait 0.2",
        "state stopped", "quit"], M.STUDIO)
    c.ran_clean(run)
    c("it has fallen on its side", Y.places(run["lies"])["SO-101"].z < Y.places(run["start"])["SO-101"].z - 0.03, (run["start"]["places"], run["lies"]["places"]))
    c("a click where it lies picks it", run["clicked"]["picked"] == "SO-101", run["clicked"]["picked"])
    for name in ("posed", "dragged_there"):
        ball, tip = np.array(M.numbers(run[name], "ik_target")), in_room(run[name], "gripper_frame_link", "slider_goal")[:3, 3]
        c(f"{name}: the ball is at the gripper of the arm that lies there", run[name]["ik_shown"] == "1" and np.linalg.norm(ball - tip) < 1e-4, (ball, tip))
    before, after = (R.pose(run[name], "slider_goal") for name in ("posed", "dragged"))
    c("the ball can be dragged there, and the arm goes with it", max(abs(a - b) for a, b in zip(before, after)) > 3, (before, after))
    c("... up to the mouse", M.number(run["dragged"], "ik_miss") < 0.01, run["dragged"]["ik_miss"])

    def eye_on_gripper(state):
        gripper = in_room(state, "gripper_link")
        return gripper[:3, :3].T @ (np.array(M.numbers(state, "eye")) - gripper[:3, 3])
    c("the camera on its wrist sits on the gripper where the arm lies", np.abs(eye_on_gripper(run["wrist"]) - eye_on_gripper(run["wrist_placed"])).max() < 1e-4, (eye_on_gripper(run["wrist"]), eye_on_gripper(run["wrist_placed"])))
    c("Stop puts it back", Y.places(run["stopped"])["SO-101"] == Y.places(run["start"])["SO-101"], run["stopped"]["places"])


def held_while_it_shows_the_real_arm(c, root, port):
    """The real arm, here on pretend servos, tells its angles and not where it went. So the base of the one on screen stays where it was placed, and that is said."""
    folder = M.make_folder(root, "follows", {})
    Y.write_scene(folder, "in the air", [], usual=(robot(up=0.08, anchored=False), Y.TABLE))
    pick = ["click-on SO-101", "wait 0.1"]
    home = ["click-on Home", *pick]
    run = M.simulate(folder, port, [
        *Y.open_scene("in the air"), *R.ON_SCREEN_ONLY, *pick, "click-on Transform", "state start", "click-on Play physics", "wait 1.5", "state fell", "click-on Arm", "click-on Follow live arm", "wait-for source Live 3", "wait 1", *home, "state live", "shot live",
        "click-on Pause physics", "wait 0.2", "state paused", "click-on Play physics", "wait 0.5", "state live_again", "click-on Arm", "click-on Stop following", "wait-for source None 5", "wait 1.5", *home, "state let_go", "quit"], M.STUDIO)
    c.ran_clean(run)
    start = Y.places(run["start"])["SO-101"]
    c("loose it falls onto the table", start.z - Y.places(run["fell"])["SO-101"].z > 0.045, run["fell"]["places"])
    for name in ("live", "paused", "live_again"):
        c(f"{name}: its base is back where it was placed, to the last digit", Y.places(run[name])["SO-101"] == start, run[name]["places"])
        c(f"{name}: that is said where Anchored is", is_noted(run[name], HELD) and "Anchored" in M.controls(run[name]), M.texts(run[name]))
    c("it is still loose", not is_anchored(run["live"]), run["live"]["materials"])
    # Stretched out as the pretend arm is, it tips over. How far its base gets by that is no measure: it may turn about a point near its middle.
    c("once it follows no more it falls again", leaning(run["live_again"]) == 0 and leaning(run["let_go"]) > 10, run["let_go"]["places"])
    c("... and the note is gone", not is_noted(run["let_go"], HELD), M.texts(run["let_go"]))
    M.is_tidy(c, "live", run["live"])


def every_robot_has_weight(c, root, port):
    """Not only the one that follows the arm: each has its weight, its motors and its own Anchor. Whichever tips over is named."""
    folder = M.make_folder(root, "several", {})
    Y.write_scene(folder, "four", [robot("left", 0.0, 0.5, 0.0, joints=STRETCHED, anchored=False), robot("right", 0.0, -0.5, 0.0, joints=STRETCHED, anchored=False),
                                   robot("held", 0.0, 1.0, 0.0, joints=STRETCHED, anchored=True)], usual=(robot(anchored=False), Y.TABLE))
    run = M.simulate(folder, port, [*Y.open_scene("four"), "state start", "shot start", "click-on Play physics", *(step for n in range(20) for step in ("wait 0.5", f"state at_{n}")), "shot end", "click-on Stop physics", "wait 0.1", "state stopped", "quit"], M.STUDIO)
    c.ran_clean(run)
    said = [run[f"at_{n}"]["toast"] for n in range(20)]
    heard = [words for n, words in enumerate(said) if words and words != ([""] + said)[n]]
    c("the two that tip over are named, one after the other", sorted(heard) == [tipped("left"), tipped("right")], said)
    end, start = Y.places(run["at_19"]), Y.places(run["start"])
    c("the anchored one and the one that is folded stand", end["held"] == start["held"] and end["SO-101"].from_(start["SO-101"]) < 1e-4, run["at_19"]["places"])
    c("the others lie", min(leaning(run["at_19"], name) for name in ("left", "right")) > 10, run["at_19"]["places"])
    c("Stop puts all back", run["stopped"]["places"] == run["start"]["places"], run["stopped"]["places"])


# A world that was saved before SO-101s could be loose: gravity as on Jupiter, no table, and an arm that hangs over another.
OLDER = """<scene version="3" floor="-0.032400259705825822" gravity="24.800000000000001">
    <view x="0.3494934059861482" y="-1.70496309981557" z="1.1649860053018779" heading="109.35312499999975" pitch="-26.695312499999904" table_grid="false"/>
    {arms}
</scene>
"""


def older_worlds_open_anchored(c, root, port):
    """What was saved before says nothing of it. There every SO-101 was held, and so it is still."""
    folder = M.make_folder(root, "older", {})
    shutil.copy(M.STREAMER / "recordings" / "demo.txt", folder / "streamer" / "recordings" / "show.txt")
    file = Y.write_scene(folder, "older", [])
    file.write_text(OLDER.format(arms="\n    ".join([robot(x=-0.21755525582005153, y=-0.04949468257063698, up=0.23533943700376864), robot("SO-101-3", -0.25, -0.37, 0.0, joints=FOLDED), robot("SO-101-5", -0.23, -0.07, 0.0, joints=FOLDED)])))
    M.give_recordings_to(folder, "older")
    run = M.simulate(folder, port, [*Y.open_scene("older"), *R.on_screen_only("show"), "state start", "click-on Play physics", "wait 2", "state stood", *R.PLAY, *(step for n in range(10) for step in ("wait 1", f"state at_{n}")), "quit"], M.STUDIO)
    c.ran_clean(run)
    names = ("SO-101", "SO-101-3", "SO-101-5")
    c("all three are anchored", all(is_anchored(run["start"], name) for name in names), run["start"]["materials"])
    states = [run["stood"], *(run[f"at_{n}"] for n in range(10))]
    c("they stay where they were placed, whatever the one above plays", all(state["places"] == run["start"]["places"] for state in states), states[-1]["places"])
    c("... which moves", max(math.dist(R.pose(a)[:5], R.pose(b)[:5]) for a, b in zip(states, states[1:])) > 20, states[-1]["arm_pose"])
    c("nothing is said of tipping over", not any("tipped" in state["toast"] for state in states), states[-1]["toast"])


SCENARIOS = [anchor_decides, begins_folded, stands_and_comes_back, the_demo_tips_it_over, shown_where_it_lies, held_while_it_shows_the_real_arm, every_robot_has_weight, older_worlds_open_anchored]


if __name__ == "__main__":
    sys.exit(M.run_in_turns([M.named_in_the_command(SCENARIOS)], "loose arms"))
