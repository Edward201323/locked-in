#!/usr/bin/env python3
"""The worlds that come with the program, in the real program: opened, played, stopped, handled by the arm and saved as one's own. Needs no arm; about three minutes.

    python simulator/test_default_worlds.py             # everything
    python simulator/test_default_worlds.py page reach  # only the scenarios whose name contains one of these
    python simulator/test_default_worlds.py -v          # list every check

Works like test_play_arm.py. What the things do after Play, in numbers, is in tests/default_world_tests.cpp.
"""

import math
import pathlib
import sys
import xml.etree.ElementTree as ET

import arm_opens
import menu_steps
import test_play_arm
from camera import close_to
from menu_state import controls, is_tidy, materials, menu_width, number, parts, says, texts, things
from menu_steps import NEW, OPEN_REAL_ARM, READ, THERE, open_world, save_as
from scene_files import moved_parts, places
from simulator_run import STREAMER, STUDIO, make_folder, named_in_the_command, run_in_turns, simulate
from test_arms import apart, poses
from test_openables import openings
from test_play_arm import PRETEND_SERVOS, REST, SHUT, check_fk, lasts, least_squares, motion, on_screen_only, reaching, with_gripper

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "tools"))
import make_two_arms  # noqa: E402

FOLDER = HERE / "default_worlds"
NAMES = ["Pick and place", "Stacking", "Open things", "Lifting test", "Slide test", "Sorting", "Big heap", "Clear the table", "Cup and balls", "Dominoes", "Over the wall", "Tight spots", "Two arms"]
TABLE_TOP = 73.0  # centimetres above the floor
MOVES = {"Slide test", "Big heap", "Two arms"}  # All is at rest after Play in the others.
TWO = "SO-101-2"
WORLD_PAGE = ["click-on World", "wait 0.1"]


def files() -> dict:
    return {str(path.relative_to(FOLDER)): (path.read_bytes(), path.stat().st_mtime_ns) for path in FOLDER.rglob("*") if path.is_file()}


def open_default(name: str) -> list[str]:
    return [*WORLD_PAGE, f"click-on {name}", "wait 0.1", READ, "click-on Home", THERE]


def all_of(name: str) -> dict:
    return {part.get("name"): part for part in ET.parse(FOLDER / name / "scene.xml").getroot().iter("part")}


def parts_of(name: str) -> dict:
    """What the file has of each part but the arms and the table."""
    return {part: values for part, values in all_of(name).items() if part not in ("SO-101", TWO, "table")}


def page(check, root, port):
    """The World page lists all of them under a heading of their own. A click opens a copy without a name, and what is not saved is asked about first."""
    folder, before = make_folder(root, "defaults-page", {}), files()
    run = simulate(folder, port, [
        "wait 0.3", *WORLD_PAGE, "state empty", "click-on Stacking", "wait 0.1", READ, "state opened", "click-on Sorting", "wait 0.1", READ, "state other", "click-on Gravity like on", "wait 0.1", "click-on Moon", "wait 0.1", "state changed",
        "click-on Pick and place", "wait 0.1", "state asked", "click-on Cancel", "state called_off", "click-on Pick and place", "click-on Do not save", "wait 0.1", READ, "state left", "click-on Home", "click-on Undo", "wait 0.1", "state undone",
        "click-on World", "click-on Save", "wait 0.1", READ, "state saved", "click-on Pick and place", "wait 0.1", READ, "state third", "click-on New", "wait 0.1", "state new",
        "click-on world-01", "click-on Delete", "wait 0.1", "state asks_to_delete", "click-on Cancel", "click-on Open things", "wait 0.1", READ, "click-on Home", "click-on Play physics", "wait 0.2", *WORLD_PAGE, "state while_playing", "click-on Stacking", "wait 0.1", READ, "state after_playing", "quit"], STUDIO)
    check.ran_clean(run)
    words = controls(run["empty"])
    at = words.index("Default worlds") if "Default worlds" in words else 0
    check("they are under a heading of their own, in this order", words[at + 1:at + 1 + len(NAMES)] == NAMES, words)
    check("... below one's own", words.index("Your worlds") < at and says(run["empty"], "None yet"), words)
    check("a click opens one", len(parts(run["opened"])) == 6 and run["opened"]["status"] == "This is a copy of Stacking.", (run["opened"]["status"], run["opened"]["parts"]))
    check("... which has no name yet, and offers one to save under", run["opened"]["scene"] == "" and says(run["opened"], "world-01"), run["opened"]["scene"])
    check("... and is not among one's own", says(run["opened"], "None yet"), controls(run["opened"]))
    check("nothing is asked as long as nothing was changed", set(parts(run["other"])) == set(parts_of("Sorting")) and run["other"]["scene_unsaved"] == "0", run["other"]["parts"])
    check("what was changed is not saved", run["changed"]["scene_unsaved"] == "1" and says(run["changed"], "Not saved"), run["changed"]["scene_unsaved"])
    check("... and is asked about", run["asked"]["status"].startswith("The world is not saved. Save it before you open Pick and place?") and run["asked"]["parts"] == run["other"]["parts"], run["asked"]["status"])
    check("Cancel stays", run["called_off"]["parts"] == run["other"]["parts"] and number(run["called_off"], "gravity") == 1.6, run["called_off"]["gravity"])
    check("Do not save goes on", set(parts(run["left"])) == set(parts_of("Pick and place")) and number(run["left"], "gravity") == 9.8, run["left"]["parts"])
    check("... and Undo brings back what there was, still not saved", run["undone"]["parts"] == run["other"]["parts"] and number(run["undone"], "gravity") == 1.6 and run["undone"]["scene_unsaved"] == "1", (run["undone"]["gravity"], run["undone"]["scene_unsaved"]))
    check("Save makes it one's own", (run["saved"]["scene"], run["saved"]["scene_unsaved"], run["saved"]["status"]) == ("world-01", "0", "Saved world-01."), run["saved"]["status"])
    check("... and the next one is opened without a question", run["third"]["scene"] == "" and set(parts(run["third"])) == set(parts_of("Pick and place")), run["third"]["status"])
    check("New is an empty one", parts(run["new"]) == {} and run["new"]["scene_unsaved"] == "0", run["new"]["parts"])
    check("Delete is about one's own", run["asks_to_delete"]["status"].startswith("Delete the world world-01?"), run["asks_to_delete"]["status"])
    check("while physics is on another can be opened too, which resets it", run["while_playing"]["physics"] == "playing" and run["after_playing"]["physics"] == "off" and set(parts(run["after_playing"])) == set(parts_of("Stacking")), (run["while_playing"]["physics"], run["after_playing"]["status"]))
    check("the files that come with the program are as they were", files() == before, "")
    for name, state in run.states.items(): is_tidy(check, name, state)


def played_and_saved(check, root, port, names=NAMES[:7]):
    """Each is as its file says. Play, a wait and Stop: all is back to the last digit. A copy that is saved has the same in it."""
    before = files()
    for name in names:
        folder = make_folder(root, f"defaults-{NAMES.index(name)}", {})
        run = simulate(folder, port, [
            "wait 0.3", *open_default(name), "state opened", "click-on Play physics", "wait 12" if name == "Two arms" else "wait 5", "state played", "click-on Reset", "wait 0.1", "state reset", *save_as("mine"), "state saved",
            "click-on Workspace", *NEW, "wait 0.1", *open_world("mine"), "state again", "quit"], STUDIO)
        check.ran_clean(run)
        opened, wanted, table = run["opened"], parts_of(name), things(run["opened"])["table"]
        shown, arms = {which: part for which, part in parts(opened).items() if which != TWO}, [which for which in all_of(name) if which in ("SO-101", TWO)]
        check(f"{name}: all that is in its file is there", set(things(opened)) == set(all_of(name)) and set(shown) == set(wanted) and len(wanted) >= 1, sorted(things(opened)))
        check(f"{name}: ... each in its place and of its size", all(close_to([*part.size, *part.place], [100 * float(wanted[which].get(key)) for key in ("width", "depth", "height", "x", "y", "up")], 1e-3) for which, part in shown.items()), opened["parts"])
        check(f"{name}: the table is 60 by 140 cm and 73 cm high", table.size == [60, 140, 73], table.size)
        check(f"{name}: each arm is anchored on it, and nothing is in anything else", all(materials(opened)[which].is_anchored and things(opened)[which].place[2] == TABLE_TOP for which in arms) and opened["inside_each_other"] == "", opened["inside_each_other"])
        check(f"{name}: its gravity is that of Earth", number(opened, "gravity") == 9.8, opened["gravity"])
        start, played = places(opened), places(run["played"])
        moved = {which: played[which].from_(start[which]) for which in wanted}
        if name in MOVES:
            check(f"{name}: things move after Play", max(moved.values()) > 0.1, moved)
        elif name != "Lifting test":
            check(f"{name}: all stays where it is after Play", max(moved.values()) < 0.001, moved)
        check(f"{name}: Reset puts all back to the last digit", not moved_parts(opened, run["reset"]) and run["reset"]["parts"] == opened["parts"], "")
        check(f"{name}: a copy is saved, and opened again it has the same in it", run["saved"]["status"] == "Saved mine." and (run["again"]["scene"], run["again"]["parts"], run["again"]["materials"]) == ("mine", opened["parts"], opened["materials"]), (run["saved"]["status"], run["again"]["scene"]))
    check("the files that come with the program are as they were", files() == before, "")


def played_and_saved_too(check, root, port): played_and_saved(check, root, port, NAMES[7:])


WIDEST_GRIP = 0.05  # metres. The fingers open further.


def in_reach(check, root, port):
    """By the kinematics of check_fk.py, which shares no code with the program: the gripper gets from above to each thing that is to be handled, and into each bin."""
    for name in ("Pick and place", "Stacking", "Sorting", "Clear the table", "Cup and balls"):
        parts = parts_of(name)
        for which, part in parts.items():
            x, y = (float(part.get(key)) for key in ("x", "y"))
            wide, deep, high = (float(part.get(key)) for key in ("width", "depth", "height"))
            into_bin = part.get("shape") == "bin" or which == "cup"
            for up in ((0.08,) if into_bin else (0.012, high + 0.05)):
                try:
                    reaching(x, y, up, 0 if up < 0.02 else 10)
                    reached = True
                except AssertionError as refused:
                    reached, why = False, f"degrees of the joints, and how far off: {refused.args[0][4].x} {refused.args[0][4].cost}"
                check(f"{name}: the arm gets to the {which}, {100 * up:.0f} cm over the table", reached, "" if reached else why)
            if into_bin: continue
            check(f"{name}: ... which is narrow enough for the gripper", min(wide, deep) <= WIDEST_GRIP, (wide, deep))
            others = [(math.hypot(float(other.get("x")) - x, float(other.get("y")) - y) - max(float(other.get("width")), float(other.get("depth"))) / 2 - max(wide, deep) / 2, what) for what, other in parts.items() if what != which]
            check(f"{name}: ... with room for the fingers beside it", min(others)[0] > 0.025, min(others))


def a_block_goes_into_the_bin(check, root, port):
    """The arm picks up a block of the first world and lets go of it over the bin."""
    parts = parts_of("Pick and place")
    where = lambda part: (float(part.get("x")), float(part.get("y")))
    block, bin_ = where(parts["green block"]), where(parts["bin"])
    side = float(parts["green block"].get("width"))
    low, high, over = test_play_arm.beside(*block, side, 0.012), test_play_arm.beside(*block, side, 0.10, 10), test_play_arm.beside(*bin_, side, 0.10, 10)
    turned = lambda pose, more: [*pose[:4], pose[4] + more, pose[5]]
    pan = lambda at: math.degrees(math.atan2(at[1], at[0] - arm_opens.SHOULDER))
    align = -(float(parts["green block"].get("turn_z")) - pan(block))  # So that the fingers are along two of its sides.
    align = (align + 45) % 90 - 45
    low, high, over = (turned(pose, align) for pose in (low, high, over))
    shut = lambda pose: with_gripper(pose, SHUT)
    lift = motion((2, high), (1.2, low), (0.3, low), (1, shut(low)), (0.4, shut(low)), (1.2, shut(high)), (1.5, shut(over)), (0.5, shut(over)), (0.5, over), (1.5, over))
    folder = make_folder(root, "defaults-pick", {"pick": lift})
    run = simulate(folder, port, ["wait 0.3", *open_default("Pick and place"), *on_screen_only("pick"), "state start", "click-on Play physics", "wait-for physics playing 30", "wait 5.9", "state lifted", f"wait {lasts(lift) - 5.9 + 1:.1f}", "state end", "shot end", "quit"], STUDIO)
    check.ran_clean(run)
    start, lifted, end = (places(run[name]) for name in ("start", "lifted", "end"))
    check("the block is lifted", lifted["green block"].z - start["green block"].z > 0.04, (start["green block"], lifted["green block"]))
    at = end["green block"]
    check("... and lies in the bin", math.hypot(at.x - bin_[0], at.y - bin_[1]) < 0.055 and at.z - start["green block"].z < 0.03, (at, bin_))
    others = {name: end[name].from_(start[name]) for name in parts if name != "green block"}
    check("... and all else is where it was", max(others.values()) < 0.003, others)


def the_arm_opens_all_three(check, root, port):
    """The arm pulls the drawer, the door and the lid open by their handles, one after the other."""
    parts, shapes = parts_of("Open things"), {"drawer": "cabinet_with_drawer", "door": "cabinet_with_door", "lid": "box_with_lid"}
    names = {"drawer": "cabinet with drawer", "door": "cabinet with door", "lid": "box with lid"}
    how = {"drawer": dict(opens=0.07, tilts=(-25, -40), roll=3, pull=1.5), "door": dict(opens=70, tilts=(-25, -40), roll=93, pull=1.5), "lid": dict(opens=55, tilts=(-50, -40), roll=-34, pull=1.5)}
    things = [arm_opens.Thing(shape, [float(parts[names[which]].get(key)) for key in ("width", "depth", "height")], [float(parts[names[which]].get(key)) for key in ("x", "y")], float(parts[names[which]].get("turn_z")), **how[which]) for which, shape in shapes.items()]
    samples, _ = arm_opens.opening(things, REST)
    folder = make_folder(root, "defaults-open", {"open": samples})
    run = simulate(folder, port, ["wait 0.3", *open_default("Open things"), *on_screen_only("open"), "state start", "click-on Play physics", "wait-for physics playing 30", f"wait {lasts(samples) + 0.5:.1f}", "state end", "shot end", "quit"], STUDIO)
    check.ran_clean(run)
    now = openings(run["end"])
    for which, name in names.items():
        check(f"the {which} is shut at first", openings(run["start"])[name].now == 0, openings(run["start"])[name])
        check(f"... and the arm opens it", now[name].now > 0.4, now[name])


def both_lists(check, root, port):
    """However many worlds there are, both headings are in sight at once, in the smallest window too. Each list folds, and one's own scrolls."""
    mine = [f"mine-{n:02d}" for n in range(1, 41)]
    for size in ((400, 300), (900, 600), (1280, 800)):
        folder, what = make_folder(root, f"defaults-lists-{size[0]}", {}), f"{size[0]} x {size[1]}"
        for name in mine:
            (folder / "scenes" / name).mkdir(parents=True)
            (folder / "scenes" / name / "scene.xml").write_bytes((FOLDER / "Stacking" / "scene.xml").read_bytes())
        across, beside, is_small = size[0] - 200, size[0] - menu_width(size[0]) + 6, size[1] < 500
        back = [f"wheel {beside} 200 90", "wait 0.2"]
        run = simulate(folder, port, [
            "wait 0.3", *WORLD_PAGE, "state start", *([f"wheel {beside} 200 -5", "wait 0.2"] if is_small else []), f"wheel {across} {200 if is_small else 340} -7", "wait 0.2", "state scrolled", f"wheel {across} {200 if is_small else 340} 7", *back,
            f"click {across} {size[1] - 16}" if is_small else "click-on Default worlds", "wait 0.2", "state pressed", f"wheel {beside} 200 -90", "wait 0.2", "state pressed_on", *back,
            "click-on Your worlds", "wait 0.2", "state mine_folded", "click-on Your worlds", "wait 0.2", "state open_again", "click-on Play physics", "wait 0.3", "state playing", "click-on Reset", "wait 0.1",
            "click-on Your worlds", "click-on Home", "wait 0.1", *menu_steps.OPEN, "wait 0.1", "state from_home", "click-on Your worlds", "wait 0.1", "state unfolded", "quit"], STUDIO + ["--size", *size])
        check.ran_clean(run)
        first_of = lambda state: [name for name in controls(run[state]) if name in mine]
        for state in ("start", "mine_folded", "open_again", "playing"):
            check(f"{what}, {state}: both headings are in sight", says(run[state], "Your worlds") and says(run[state], "Default worlds"), texts(run[state]))
        check(f"{what}: each says how many there are", says(run["start"], str(len(mine))) and says(run["start"], str(len(NAMES))), texts(run["start"]))
        check(f"{what}: one's own list shows some and scrolls to others", len(first_of("start")) == 6 and first_of("scrolled") and not set(first_of("start")) & set(first_of("scrolled")), (first_of("start"), first_of("scrolled")))
        if is_small:
            check(f"{what}: a press on the lower heading goes to its list", says(run["pressed"], "Default worlds") and says(run["pressed"], NAMES[0]) and says(run["pressed_on"], NAMES[-1]) and run["pressed"]["picked_world"] == "", (run["pressed"]["picked_world"], texts(run["pressed"])))
        else:
            check(f"{what}: a press on the lower heading folds its list", says(run["start"], NAMES[0]) and not set(NAMES) & set(controls(run["pressed"])), controls(run["pressed"]))
        check(f"{what}: one's own fold too, with what is done to them", not first_of("mine_folded") and "Rename" not in controls(run["mine_folded"]), controls(run["mine_folded"]))
        check(f"{what}: ... and open again", first_of("open_again") == first_of("start") and "Rename" in controls(run["open_again"]), controls(run["open_again"]))
        check(f"{what}: what is folded stays so after a look at Home", run["from_home"]["shown"] == "World" and not first_of("from_home") and first_of("unfolded") == first_of("start"), controls(run["from_home"]))


def corners(part, grown=(0, 0), aside=(0, 0)) -> list:
    """Of a box, seen from above, or of what lies so far aside from its middle, in its own axes."""
    turn = math.radians(float(part.get("turn_z")))
    wide, deep = (float(part.get(key)) / 2 for key in ("width", "depth")) if grown == (0, 0) else grown
    return [(float(part.get("x")) + x * math.cos(turn) - y * math.sin(turn), float(part.get("y")) + x * math.sin(turn) + y * math.cos(turn))
            for x, y in ((aside[0] + a * wide, aside[1] + b * deep) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1)))]


def overlap(one: list, other: list) -> bool:
    for shape in (one, other):
        for (ax, ay), (bx, by) in zip(shape, shape[1:] + shape[:1]):
            along = [[(by - ay) * x - (bx - ax) * y for x, y in corners_of] for corners_of in (one, other)]
            if max(along[0]) <= min(along[1]) or max(along[1]) <= min(along[0]): return False
    return True


def ways_to_grip(which: str, parts: dict) -> list[str]:
    """Along which of its two directions there is room for a finger on both sides: 25 mm deep and 20 mm wide."""
    part, deep, half_wide = parts[which], 0.025, 0.010
    others, ways = [corners(other) for name, other in parts.items() if name != which and other.get("shape") != "bin" and float(other.get("height")) > 0.01], []
    for axis, key in enumerate(("width", "depth")):
        away = float(part.get(key)) / 2 + deep / 2
        fingers = [corners(part, (deep / 2, half_wide) if axis == 0 else (half_wide, deep / 2), (side * away, 0) if axis == 0 else (0, side * away)) for side in (-1, 1)]
        if not any(overlap(finger, other) for finger in fingers for other in others): ways.append(key)
    return ways


def reached(x: float, y: float, up: float, lean: float) -> bool:
    try:
        reaching(x, y, up, lean)
        return True
    except AssertionError:
        return False


def in_reach_past_others(check, root, port):
    """In the worlds with walls and rows the arm gets to each thing that is to be handled, and there is room for the fingers. In Tight spots just one way is free."""
    for name in ("Over the wall", "Tight spots", "Dominoes"):
        parts = parts_of(name)
        for which, part in parts.items():
            x, y, high = (float(part.get(key)) for key in ("x", "y", "height"))
            if part.get("anchored") == "true" and which != "goal": continue
            check(f"{name}: the arm gets to the {which}, and over it", reached(x, y, high / 2, 0) and reached(x, y, high + 0.05, 10), (x, y))
            if which == "goal": continue
            ways = ways_to_grip(which, parts)
            check(f"{name}: ... which is narrow enough, with room for the fingers", ways and min(float(part.get(key)) for key in ways) <= WIDEST_GRIP, ways)
            if name == "Tight spots": check(f"{name}: ... in one way and not in the other", len(ways) == 1, ways)
    wall = parts_of("Over the wall")["wall"]
    top = float(wall.get("height"))
    check("Over the wall: the arm gets over the wall with a block", reached(float(wall.get("x")) - 0.03, float(wall.get("y")), top + 0.05, 20), top)


def place_of(part) -> tuple[float, float]: return float(part.get("x")), float(part.get("y"))


def around_sides(x: float, y: float, side: float, up: float, lean: float, turned: float) -> list[float]:
    """The pose with a thing of that size there between the open fingers, which open along the way outwards from the shoulder, turned by so many degrees."""
    begin = test_play_arm.beside(x, y, side, up, lean)
    way = math.radians(turned) + math.atan2(y, x - arm_opens.SHOULDER)

    def off(pose):
        links = check_fk.expected([*pose, test_play_arm.OPEN])
        tip, opens, ahead = links["gripper_frame_link"][:3, 3], links["gripper_link"][:3, 0], -links["gripper_link"][:3, 2]
        beside = side / 2 + 0.003
        leans = math.degrees(math.atan2(ahead[0] * x + ahead[1] * y, -ahead[2] * math.hypot(x, y)))
        return [100 * (tip[0] + beside * math.cos(way) - x), 100 * (tip[1] + beside * math.sin(way) - y), 100 * (tip[2] - up), 0.05 * (leans - lean), 3 * (opens[0] * math.sin(way) - opens[1] * math.cos(way))]
    found = least_squares(off, [*begin[:4], begin[4] - turned])
    assert found.cost < 0.02, (x, y, up, lean, turned, found.x, found.cost)
    return [*found.x, test_play_arm.OPEN]


def carrying(part, to, over: float, lean: float, down: float) -> list:
    """The keys of a motion that takes a thing by two of its sides, lifts it so high, and lets go of it so high over another place."""
    at, side = place_of(part), float(part.get("width"))
    pan = math.degrees(math.atan2(at[1], at[0] - arm_opens.SHOULDER))
    turned = 0 if part.get("shape") in ("ball", "cylinder", "cup") else (45 + float(part.get("turn_z")) - pan) % 90 - 45
    low, above, high, there, there_low = (around_sides(*where, side, up, leans, turned) for where, up, leans in ((at, 0.012, 0), (at, float(part.get("height")) + 0.02, 5), (at, over, lean), (to, over, lean), (to, down, 0 if down < 0.05 else lean)))
    shut = lambda pose: with_gripper(pose, SHUT)
    return [(1.8, high), (0.7, above), (0.7, low), (0.3, low), (1, shut(low)), (0.4, shut(low)), (1.2, shut(high)), (1.5, shut(there)), (0.8, shut(there_low)), (0.3, shut(there_low)), (0.5, there_low), (0.8, there)]


def on_screen(check, root, port, name: str, keys: list, looks_at: float = 0) -> tuple[dict, dict, dict]:
    """Plays a motion in one of the worlds with physics on, on the arm on screen only: where all is before it, at some second of it, and after it."""
    samples = motion(*keys, (1.5, keys[-1][1]))
    folder = make_folder(root, "defaults-" + name.replace(" ", "-"), {"shown": samples})
    run = simulate(folder, port, ["wait 0.3", *open_default(name), *on_screen_only("shown"), "state start", "click-on Play physics", "wait-for physics playing 30", f"wait {looks_at:.1f}", "state during", "shot during", f"wait {lasts(samples) - looks_at + 0.5:.1f}", "state end", "shot end", "quit"], STUDIO)
    check.ran_clean(run)
    check(f"{name}: the real arm is out of it", all(run[state][key] == "0" for state in ("start", "during", "end") for key in ("with_real_arm", "edit_real_arm", "motors_on")), [run["start"].get(key) for key in ("with_real_arm", "edit_real_arm", "motors_on")])
    return tuple(places(run[state]) for state in ("start", "during", "end"))


def others_stay(check, name: str, start: dict, end: dict, handled) -> None:
    moved = {which: end[which].from_(start[which]) for which in parts_of(name) if which not in handled}
    check(f"{name}: all else is where it was", max(moved.values()) < 0.003, moved)


def a_ball_goes_into_the_cup(check, root, port):
    name, which = "Cup and balls", "green ball"
    parts = parts_of(name)
    start, _, end = on_screen(check, root, port, name, carrying(parts[which], place_of(parts["cup"]), 0.115, 10, 0.10))
    ball, cup = end[which], end["cup"]
    check(f"{name}: the ball is in the cup", math.hypot(ball.x - cup.x, ball.y - cup.y) < 0.05 - 0.016 and abs(ball.z - start[which].z) < 0.01, (ball, cup))
    check(f"{name}: ... which stands", cup.upright() < 1 and cup.from_(start["cup"]) < 0.02, cup)
    others_stay(check, name, start, end, (which, "cup"))


def the_table_gets_cleared(check, root, port):
    name, which = "Clear the table", "wood block"
    parts = parts_of(name)
    start, _, end = on_screen(check, root, port, name, carrying(parts[which], place_of(parts["bin"]), 0.12, 20, 0.11))
    block, bin_ = end[which], place_of(parts["bin"])
    check(f"{name}: the block is in the bin", math.hypot(block.x - bin_[0], block.y - bin_[1]) < 0.08 and block.z - start[which].z < 0.03, (start[which], block))
    others_stay(check, name, start, end, (which,))


def a_block_goes_over_the_wall(check, root, port):
    name, which = "Over the wall", "blue block"
    parts = parts_of(name)
    start, during, end = on_screen(check, root, port, name, carrying(parts[which], place_of(parts["goal"]), 0.13, 20, 0.02), 6.8)
    block, goal = end[which], place_of(parts["goal"])
    check(f"{name}: the block is lifted higher than the wall", during[which].z - start[which].z > float(parts["wall"].get("height")), (start[which], during[which]))
    check(f"{name}: ... and stands on the goal behind it", math.hypot(block.x - goal[0], block.y - goal[1]) < 0.04 and abs(block.z - start[which].z - 0.004) < 0.002, (block, goal))
    others_stay(check, name, start, end, (which,))


def all_dominoes_fall(check, root, port):
    name, parts = "Dominoes", parts_of("Dominoes")
    x, y = place_of(parts["domino-1"])
    away, degrees = math.hypot(x - arm_opens.SHOULDER, y), math.degrees(math.atan2(y, x - arm_opens.SHOULDER))
    at = lambda more, up, lean=0: reaching(arm_opens.SHOULDER + away * math.cos(math.radians(degrees + more)), away * math.sin(math.radians(degrees + more)), up, lean, 0)
    start, _, end = on_screen(check, root, port, name, [(2, at(-18, 0.10, 10)), (1, at(-18, 0.035)), (0.3, at(-18, 0.035)), (1.2, at(1, 0.035)), (1, at(-18, 0.035))])
    leans = {which: round(end[which].upright()) for which in parts}
    check(f"{name}: all stand at first", max(start[which].upright() for which in parts) < 0.1, "")
    check(f"{name}: one push, and all of them fall", min(leans.values()) > 45, leans)


def out_of_tight_spots(check, root, port):
    name, parts = "Tight spots", parts_of("Tight spots")
    row, slot = (carrying(parts[which], place_of(parts[which]), 0.09, 10, 0.014) for which in ("orange block", "green block"))
    start, during, end = on_screen(check, root, port, name, [*row, *slot], 6.3)
    check(f"{name}: the block in the middle of the row is lifted", during["orange block"].z - start["orange block"].z > 0.04, (start["orange block"], during["orange block"]))
    check(f"{name}: ... and those beside it stay", max(during[which].from_(start[which]) for which in ("red block", "yellow block")) < 0.003, during)
    others_stay(check, name, start, end, ("orange block", "green block"))


def hand_over(check, root, port):
    """In Two arms nothing but Play is pressed: one arm brings the block to the middle, and the other takes it to the goal. Keep makes that the new start, from
    which the sliders move each of them. The recordings come along with the world, also into a copy that is saved, and neither can move the real arm."""
    check("the recordings are what make_two_arms.py makes", make_two_arms.recordings(FOLDER / "Two arms" / "scene.xml") == {path.stem: path.read_text() for path in (FOLDER / "Two arms" / "recordings").glob("*.txt")}, "")
    parts, folder = parts_of("Two arms"), make_folder(root, "defaults-two", {})
    (folder / "streamer" / "play_on_arm.py").write_text(f"#!{sys.executable}\n" + PRETEND_SERVOS.format(streamer=str(STREAMER)))
    slides = lambda which: [f"click-on {which}", "wait 0.1", "click-on Sliders", "wait 0.1", f"state before_{which}", "slide Shoulder pan 0.7", "wait 2", f"state after_{which}"]
    run = simulate(folder, port, [
        "wait 0.3", *open_default("Two arms"), "click-on Workspace", "wait 0.1", "state list", "click-on brings", "click-on Rename", "wait 0.1", "state picked", *OPEN_REAL_ARM, "tick Move the real arm", "wait 0.1", "click-on Play physics", "wait 0.2",
        "click-on Switch the motors on and play", "wait 0.8", "state refused", "untick Move the real arm", "wait 0.1", "state start", "click-on Play physics",
        "wait 11.6", "state middle", "shot middle", "wait 16.5", "state end", "shot end", "click-on Keep", "wait 0.1", "state kept", *slides("SO-101"), *slides(TWO), "shot moved",
        "click-on Workspace", *save_as("mine"), "wait 0.2", "state saved", "click-on Workspace", "wait 0.1", "state list_of_mine", "click-on takes", "click-on Rename", "wait 0.1", "state picked_of_mine", "quit"], STUDIO, timeout=150)
    check.ran_clean(run)
    place = lambda part: (float(part.get("x")), float(part.get("y")))
    off = lambda state, at: math.hypot(places(run[state])["block"].x - at[0], places(run[state])["block"].y - at[1])
    check("the block is brought to the middle", off("middle", make_two_arms.MIDDLE) < 0.02, places(run["middle"])["block"])
    check("... and from there to the goal", off("end", place(parts["goal"])) < 0.02 and places(run["end"])["block"].upright() < 1, places(run["end"])["block"])
    check("Keep makes that the start", run["kept"]["physics"] == "off" and off("kept", place(parts["goal"])) < 0.02, (run["kept"]["physics"], run["kept"]["status"]))
    for which in ("SO-101", TWO):
        before, after = (poses(run[f"{when}_{which}"]) for when in ("before", "after"))
        check(f"{which} is moved by the sliders afterwards", abs(before[which][0] - after[which][0]) > 20, (before[which], after[which]))
        check("... and what was said before Keep does not come back", "brings" not in run[f"after_{which}"]["status"] + run[f"after_{which}"]["toast"], run[f"after_{which}"]["status"])
        check(f"... and the other one is not", all(apart(before[other], after[other]) < 3 for other in before if other != which), (before, after))
    check("both recordings are listed, and say that they came with the world", {"brings", "takes"} <= set(controls(run["list"])) and any("comes with this world" in text.words for text in texts(run["list"])), controls(run["list"]))
    check("... and are not to be renamed or deleted, which is said", "Save name" not in controls(run["picked"]) and run["picked"]["status"].startswith("This one comes with this world."), run["picked"]["status"])
    check("neither can move the real arm: no motor is on and no script was started", run["refused"]["motors_on"] == "0" and "stays on the screen" in run["refused"]["status"] and not (folder / "streamer" / "heard.log").exists(), run["refused"]["status"])
    check("a copy that is saved has them", sorted(path.name for path in (folder / "scenes" / "mine" / "recordings").iterdir()) == ["brings.txt", "takes.txt"], "")
    check("... as its own, to be renamed and deleted", {"brings", "takes"} <= set(controls(run["list_of_mine"])) and "Save name" in controls(run["picked_of_mine"]), controls(run["picked_of_mine"]))


SCENARIOS = [page, both_lists, played_and_saved, played_and_saved_too, in_reach, in_reach_past_others, a_block_goes_into_the_bin, the_arm_opens_all_three, a_ball_goes_into_the_cup, the_table_gets_cleared, a_block_goes_over_the_wall, all_dominoes_fall, out_of_tight_spots, hand_over]


if __name__ == "__main__":
    sys.exit(run_in_turns([named_in_the_command(SCENARIOS)], "default worlds"))
