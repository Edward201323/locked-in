#!/usr/bin/env python3
"""The worlds that come with the program, in the real program: opened, played, stopped, handled by the arm and saved as one's own. Needs no arm; about two minutes.

    python simulator/test_default_worlds.py             # everything
    python simulator/test_default_worlds.py page reach  # only the scenarios whose name contains one of these
    python simulator/test_default_worlds.py -v          # list every check

Works like test_play_arm.py. What the things do after Play, in numbers, is in tests/default_world_tests.cpp.
"""
import math
import pathlib
import sys
import xml.etree.ElementTree as ET

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arm_opens as A  # noqa: E402
import test_menu as M  # noqa: E402
import test_openables as O  # noqa: E402
import test_play as Y  # noqa: E402
import test_play_arm as R  # noqa: E402

FOLDER = HERE / "default_worlds"
NAMES = ["Pick and place", "Stacking", "Open things", "Lifting test", "Slide test", "Sorting", "Big heap"]
TABLE_TOP = 73.0  # centimetres above the floor
MOVES = {"Slide test", "Big heap"}  # All is at rest after Play in the others.
WORLD_PAGE = ["click-on World", "wait 0.1"]


def files() -> dict:
    return {str(path.relative_to(FOLDER)): (path.read_bytes(), path.stat().st_mtime_ns) for path in FOLDER.rglob("*") if path.is_file()}


def open_default(name: str) -> list[str]:
    return [*WORLD_PAGE, f"click-on {name}", "wait 0.1", M.READ, "click-on Home", M.THERE]


def parts_of(name: str) -> dict:
    """What the file has of each part but the arm and the table."""
    found = {part.get("name"): part for part in ET.parse(FOLDER / name / "scene.xml").getroot().iter("part")}
    return {part: values for part, values in found.items() if part not in ("SO-101", "table")}


def page(c, root, port):
    """The World page lists the seven under a heading of their own. A click opens a copy without a name, and what is not saved is asked about first."""
    folder, before = M.make_folder(root, "defaults-page", {}), files()
    run = M.simulate(folder, port, [
        "wait 0.3", *WORLD_PAGE, "state empty", "click-on Stacking", "wait 0.1", M.READ, "state opened", "click-on Sorting", "wait 0.1", M.READ, "state other", "click-on Moon", "wait 0.1", "state changed",
        "click-on Pick and place", "wait 0.1", "state asked", "click-on Cancel", "state called_off", "click-on Pick and place", "click-on Do not save", "wait 0.1", M.READ, "state left", "click-on Home", "click-on Undo", "wait 0.1", "state undone",
        "click-on World", "click-on Save", "wait 0.1", M.READ, "state saved", "click-on Pick and place", "wait 0.1", M.READ, "state third", "click-on New", "wait 0.1", "state new",
        "click-on world-01", "click-on Delete", "wait 0.1", "state asks_to_delete", "click-on Cancel", "click-on Open things", "wait 0.1", M.READ, "click-on Home", "click-on Play physics", "wait 0.2", *WORLD_PAGE, "click-on Stacking", "wait 0.2", "state while_playing", "quit"], M.STUDIO)
    c.ran_clean(run)
    words = M.controls(run["empty"])
    at = words.index("Default worlds") if "Default worlds" in words else 0
    c("they are under a heading of their own, in this order", words[at + 1:at + 8] == NAMES, words)
    c("... below one's own", words.index("Your worlds") < at < words.index("Gravity like on") and M.says(run["empty"], "None yet"), words)
    c("a click opens one", len(M.parts(run["opened"])) == 6 and run["opened"]["status"] == "This is a copy of Stacking.", (run["opened"]["status"], run["opened"]["parts"]))
    c("... which has no name yet, and offers one to save under", run["opened"]["scene"] == "" and M.says(run["opened"], "world-01"), run["opened"]["scene"])
    c("... and is not among one's own", M.says(run["opened"], "None yet"), M.controls(run["opened"]))
    c("nothing is asked as long as nothing was changed", set(M.parts(run["other"])) == set(parts_of("Sorting")) and run["other"]["scene_unsaved"] == "0", run["other"]["parts"])
    c("what was changed is not saved", run["changed"]["scene_unsaved"] == "1" and M.says(run["changed"], "Not saved"), run["changed"]["scene_unsaved"])
    c("... and is asked about", run["asked"]["status"].startswith("The world is not saved. Save it before you open Pick and place?") and run["asked"]["parts"] == run["other"]["parts"], run["asked"]["status"])
    c("Cancel stays", run["called_off"]["parts"] == run["other"]["parts"] and M.number(run["called_off"], "gravity") == 1.6, run["called_off"]["gravity"])
    c("Do not save goes on", set(M.parts(run["left"])) == set(parts_of("Pick and place")) and M.number(run["left"], "gravity") == 9.8, run["left"]["parts"])
    c("... and Undo brings back what there was, still not saved", run["undone"]["parts"] == run["other"]["parts"] and M.number(run["undone"], "gravity") == 1.6 and run["undone"]["scene_unsaved"] == "1", (run["undone"]["gravity"], run["undone"]["scene_unsaved"]))
    c("Save makes it one's own", (run["saved"]["scene"], run["saved"]["scene_unsaved"], run["saved"]["status"]) == ("world-01", "0", "Saved world-01."), run["saved"]["status"])
    c("... and the next one is opened without a question", run["third"]["scene"] == "" and set(M.parts(run["third"])) == set(parts_of("Pick and place")), run["third"]["status"])
    c("New is an empty one", M.parts(run["new"]) == {} and run["new"]["scene_unsaved"] == "0", run["new"]["parts"])
    c("Delete is about one's own", run["asks_to_delete"]["status"].startswith("Delete the world world-01?"), run["asks_to_delete"]["status"])
    c("while physics is on no other is opened", set(M.parts(run["while_playing"])) == set(parts_of("Open things")) and run["while_playing"]["physics"] == "playing", run["while_playing"]["status"])
    c("the files that come with the program are as they were", files() == before, "")
    for name, state in run.states.items(): M.is_tidy(c, name, state)


def played_and_saved(c, root, port):
    """Each is as its file says. Play, a wait and Stop: all is back to the last digit. A copy that is saved has the same in it."""
    before = files()
    for name in NAMES:
        folder = M.make_folder(root, f"defaults-{NAMES.index(name)}", {})
        run = M.simulate(folder, port, [
            "wait 0.3", *open_default(name), "state opened", "click-on Play physics", "wait 5", "state played", "click-on Stop physics", "wait 0.1", "state stopped", *M.save_as("mine"), "state saved",
            "click-on Workspace", *M.NEW, "wait 0.1", *M.open_world("mine"), "state again", "quit"], M.STUDIO)
        c.ran_clean(run)
        opened, wanted, table = run["opened"], parts_of(name), M.things(run["opened"])["table"]
        c(f"{name}: all that is in its file is there", set(M.parts(opened)) == set(wanted) and len(wanted) >= 1, sorted(M.parts(opened)))
        c(f"{name}: ... each in its place and of its size", all(M.close_to([*part.size, *part.place], [100 * float(wanted[which].get(key)) for key in ("width", "depth", "height", "x", "y", "up")], 1e-3) for which, part in M.parts(opened).items()), opened["parts"])
        c(f"{name}: the table is 60 by 140 cm and 73 cm high", table.size == [60, 140, 73], table.size)
        c(f"{name}: the arm is anchored on it, and nothing is in anything else", M.materials(opened)["SO-101"].is_anchored and M.things(opened)["SO-101"].place[2] == TABLE_TOP and opened["inside_each_other"] == "", opened["inside_each_other"])
        c(f"{name}: its gravity is that of Earth", M.number(opened, "gravity") == 9.8, opened["gravity"])
        start, played = Y.places(opened), Y.places(run["played"])
        moved = {which: played[which].from_(start[which]) for which in wanted}
        if name in MOVES:
            c(f"{name}: things move after Play", max(moved.values()) > 0.1, moved)
        elif name != "Lifting test":
            c(f"{name}: all stays where it is after Play", max(moved.values()) < 0.001, moved)
        c(f"{name}: Stop puts all back to the last digit", not Y.moved_parts(opened, run["stopped"]) and run["stopped"]["parts"] == opened["parts"], "")
        c(f"{name}: a copy is saved, and opened again it has the same in it", run["saved"]["status"] == "Saved mine." and (run["again"]["scene"], run["again"]["parts"], run["again"]["materials"]) == ("mine", opened["parts"], opened["materials"]), (run["saved"]["status"], run["again"]["scene"]))
    c("the files that come with the program are as they were", files() == before, "")


WIDEST_GRIP = 0.05  # metres. The fingers open further.


def in_reach(c, root, port):
    """By the kinematics of check_fk.py, which shares no code with the program: the gripper gets from above to each thing that is to be handled, and into each bin."""
    for name in ("Pick and place", "Stacking", "Sorting"):
        parts = parts_of(name)
        for which, part in parts.items():
            x, y = (float(part.get(key)) for key in ("x", "y"))
            wide, deep, high = (float(part.get(key)) for key in ("width", "depth", "height"))
            into_bin = part.get("shape") == "bin"
            for up in ((0.08,) if into_bin else (0.012, high + 0.05)):
                try:
                    R.reaching(x, y, up, 0 if up < 0.02 else 10)
                    reached = True
                except AssertionError as refused:
                    reached, why = False, f"degrees of the joints, and how far off: {refused.args[0][4].x} {refused.args[0][4].cost}"
                c(f"{name}: the arm gets to the {which}, {100 * up:.0f} cm over the table", reached, "" if reached else why)
            if into_bin: continue
            c(f"{name}: ... which is narrow enough for the gripper", min(wide, deep) <= WIDEST_GRIP, (wide, deep))
            others = [(math.hypot(float(other.get("x")) - x, float(other.get("y")) - y) - max(float(other.get("width")), float(other.get("depth"))) / 2 - max(wide, deep) / 2, what) for what, other in parts.items() if what != which]
            c(f"{name}: ... with room for the fingers beside it", min(others)[0] > 0.025, min(others))


def a_block_goes_into_the_bin(c, root, port):
    """The arm picks up a block of the first world and lets go of it over the bin."""
    parts = parts_of("Pick and place")
    where = lambda part: (float(part.get("x")), float(part.get("y")))
    block, bin_ = where(parts["green block"]), where(parts["bin"])
    side = float(parts["green block"].get("width"))
    low, high, over = R.beside(*block, side, 0.012), R.beside(*block, side, 0.10, 10), R.beside(*bin_, side, 0.10, 10)
    turned = lambda pose, more: [*pose[:4], pose[4] + more, pose[5]]
    pan = lambda at: math.degrees(math.atan2(at[1], at[0] - A.SHOULDER))
    align = -(float(parts["green block"].get("turn_z")) - pan(block))  # So that the fingers are along two of its sides.
    align = (align + 45) % 90 - 45
    low, high, over = (turned(pose, align) for pose in (low, high, over))
    shut = lambda pose: R.with_gripper(pose, R.SHUT)
    lift = R.motion((2, high), (1.2, low), (0.3, low), (1, shut(low)), (0.4, shut(low)), (1.2, shut(high)), (1.5, shut(over)), (0.5, shut(over)), (0.5, over), (1.5, over))
    folder = M.make_folder(root, "defaults-pick", {"pick": lift})
    run = M.simulate(folder, port, ["wait 0.3", *open_default("Pick and place"), *R.on_screen_only("pick"), "state start", "click-on Play physics", *R.PLAY, "wait 5.9", "state lifted", f"wait {R.lasts(lift) - 5.9 + 1:.1f}", "state end", "shot end", "quit"], M.STUDIO)
    c.ran_clean(run)
    start, lifted, end = (Y.places(run[name]) for name in ("start", "lifted", "end"))
    c("the block is lifted", lifted["green block"].z - start["green block"].z > 0.04, (start["green block"], lifted["green block"]))
    at = end["green block"]
    c("... and lies in the bin", math.hypot(at.x - bin_[0], at.y - bin_[1]) < 0.055 and at.z - start["green block"].z < 0.03, (at, bin_))
    others = {name: end[name].from_(start[name]) for name in parts if name != "green block"}
    c("... and all else is where it was", max(others.values()) < 0.003, others)


def the_arm_opens_all_three(c, root, port):
    """The arm pulls the drawer, the door and the lid open by their handles, one after the other."""
    parts, shapes = parts_of("Open things"), {"drawer": "cabinet_with_drawer", "door": "cabinet_with_door", "lid": "box_with_lid"}
    names = {"drawer": "cabinet with drawer", "door": "cabinet with door", "lid": "box with lid"}
    how = {"drawer": dict(opens=0.07, tilts=(-25, -40), roll=3, pull=1.5), "door": dict(opens=70, tilts=(-25, -40), roll=93, pull=1.5), "lid": dict(opens=55, tilts=(-50, -40), roll=-34, pull=1.5)}
    things = [A.Thing(shape, [float(parts[names[which]].get(key)) for key in ("width", "depth", "height")], [float(parts[names[which]].get(key)) for key in ("x", "y")], float(parts[names[which]].get("turn_z")), **how[which]) for which, shape in shapes.items()]
    samples, _ = A.opening(things, R.REST)
    folder = M.make_folder(root, "defaults-open", {"open": samples})
    run = M.simulate(folder, port, ["wait 0.3", *open_default("Open things"), *R.on_screen_only("open"), "state start", "click-on Play physics", *R.PLAY, f"wait {R.lasts(samples) + 0.5:.1f}", "state end", "shot end", "quit"], M.STUDIO)
    c.ran_clean(run)
    now = O.openings(run["end"])
    for which, name in names.items():
        c(f"the {which} is shut at first", O.openings(run["start"])[name].now == 0, O.openings(run["start"])[name])
        c(f"... and the arm opens it", now[name].now > 0.4, now[name])


SCENARIOS = [page, played_and_saved, in_reach, a_block_goes_into_the_bin, the_arm_opens_all_three]


if __name__ == "__main__":
    sys.exit(M.run_in_turns([M.named_in_the_command(SCENARIOS)], "default worlds"))
