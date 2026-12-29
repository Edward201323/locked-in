#!/usr/bin/env python3
"""The button "Grab" in the real program. Needs no arm; about two minutes.

    python simulator/test_grab.py              # everything
    python simulator/test_grab.py sort real    # only the scenarios whose name contains one of these
    python simulator/test_grab.py -v           # list every check

Works like test_play.py. How well it grabs is tried two hundred times by `simulator_tests --grab 200 50 1`. Here it is the button that is pressed.
"""
import math
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_arms as A  # noqa: E402
import test_default_worlds as D  # noqa: E402
import test_menu as M  # noqa: E402
import test_play as Y  # noqa: E402
import test_play_arm as R  # noqa: E402
import test_play_loose as L  # noqa: E402

HELD = "wait-for grab holding 25"
FREE = "wait-for grab_at_work 0 25"


def each_by_the_button(c, root, port, name: str):
    """Every loose thing of a world that comes with the program is picked up by the button alone, and let go of again."""
    things = [which for which, part in D.parts_of(name).items() if part.get("shape") != "bin"]
    steps = ["wait 0.3", *D.open_default(name), *R.ON_SCREEN_ONLY]
    for n, which in enumerate(things):
        steps += [f"click-on {which}", "wait 0.1", f"state before{n}", "click-on Grab", HELD, "wait 0.5", f"state held{n}", f"shot held{n}",
                  "click-on Let go", FREE, "wait 0.5", f"state down{n}"]
    run = M.simulate(M.make_folder(root, "grab-" + name.replace(" ", "-"), {}), port, [*steps, "quit"], M.STUDIO)
    c.ran_clean(run)
    for n, which in enumerate(things):
        before, held, down = (Y.places(run[f"{state}{n}"]) for state in ("before", "held", "down"))
        c(f"{name}: {which} is held", run[f"held{n}"]["grab"] == "holding" and run[f"held{n}"]["grab_thing"] == which, (run[f"held{n}"]["grab"], run[f"held{n}"]["status"]))
        c(f"{name}: ... above where it was", held[which].z - before[which].z > 0.03, (before[which], held[which]))
        c(f"{name}: ... and stands there again after Let go", down[which].from_(before[which]) < 0.012 and run[f"down{n}"]["grab"] == "nothing", (before[which], down[which], run[f"down{n}"]["status"]))
    c(f"{name}: the real arm is out of it", all(run[state][key] == "0" for state in run.states for key in ("with_real_arm", "edit_real_arm", "motors_on")), "")


def pick_and_place(c, root, port): each_by_the_button(c, root, port, "Pick and place")


def sorting(c, root, port): each_by_the_button(c, root, port, "Sorting")


def block(name: str, x: float, y: float, side: float = 0.03, **more) -> str:
    return Y.part(name, "box", (side,) * 3, (x, y, Y.TABLE_TOP), **more)


def begin(root, name: str, parts: list, usual=(Y.ARM, Y.TABLE)) -> tuple:
    folder = M.make_folder(root, "grab-" + name, {})
    Y.write_scene(folder, "world", parts, usual=usual)
    return folder, [*Y.open_scene("world"), *R.ON_SCREEN_ONLY]


def out_of_it(c, run) -> None:
    c("the real arm is out of it", all(run[state][key] == "0" for state in run.states for key in ("with_real_arm", "edit_real_arm", "motors_on")), "")


def says_no(c, root, port):
    """What can't be done is said, and nothing moves: too wide, too far, no room. What is anchored, a table or a cabinet has no button."""
    folder, opened = begin(root, "no", [block("wide", 0.18, 0.0, 0.07), block("far", 0.33, 0.12), block("stuck", 0.18, -0.12, anchored=True), block("left", 0.16, 0.12), block("middle", 0.16, 0.151), block("right", 0.16, 0.182),
                                        block("behind", 0.129, 0.151), block("before", 0.191, 0.151)])
    asked = [step for which in ("wide", "far", "middle") for step in (f"click-on {which}", "wait 0.1", "click-on Grab", "wait 0.6", f"state {which}")]
    run = M.simulate(folder, port, [*opened, "state start", *asked, "click-on stuck", "wait 0.1", "state stuck", "click-on table", "wait 0.1", "state table", "click-on Workspace", "wait 0.1", "state none", "click-on SO-101", "wait 0.1", "click-on Grab a thing", "wait 0.1", "state arm_picked", "quit"], M.STUDIO)
    c.ran_clean(run)
    for which, words in (("wide", "wide is too wide: the gripper takes up to 6 cm."), ("far", "far is out of reach of a gripper that points down."), ("middle", "middle has no room beside it for the gripper.")):
        state = run[which]
        c(f"{which}: it says why not", state["status"] == words, state["status"])
        c(f"{which}: ... and nothing has moved, and physics is off again", state["arm_pose"] == run["start"]["arm_pose"] and not Y.moved_parts(run["start"], state) and state["physics"] == "off", (state["arm_pose"], state["physics"]))
    for which in ("stuck", "table", "none"):
        c(f"{which}: there is no Grab", "Grab" not in M.controls(run[which]), M.controls(run[which]))
    offered = [label.removeprefix("Grab ") for label in M.controls(run["arm_picked"]) if label.startswith("Grab ") and label != "Grab a thing"]
    c("the arm has a button too, which lists what is loose and no more", offered == ["wide", "far", "left", "middle", "right", "behind", "before"], offered)
    out_of_it(c, run)


def is_ended_by_hand(c, root, port):
    """While the arm moves by itself, Reset, a slider or Stop end that at once. What is held can be carried with the sliders, and Let go puts it down there."""
    folder, opened = begin(root, "ended", [block("a", 0.18, 0.0), block("b", 0.18, 0.10)])
    begun = ["click-on Grab", "wait-for grab_at_work 1 5", "wait 0.6"]
    run = M.simulate(folder, port, [
        *opened, "click-on a", "wait 0.1", "state start", *begun, "state on_its_way", "click-on Reset", "wait 0.3", "state reset",
        *begun, "click-on SO-101", "wait 0.1", "slide Wrist roll 0.3", "wait 0.1", "state slid", "wait 1.5", "state slid_later", "click-on Reset", "wait 0.2", "click-on a", "wait 0.1",
        *begun, "click-on Stop grabbing", "wait 0.3", "state stopped", "wait 1", "state stopped_later", "click-on Reset", "wait 0.2",
        "click-on Grab", HELD, "state held", "click-on SO-101", "wait 0.1", "slide Shoulder pan 0.62", "wait 2.5", "state carried", "shot carried", "click-on Let go", FREE, "wait 0.8", "state down",
        "click-on Reset", "wait 0.3", "state undone", "click-on Grab a thing", "wait 0.1", "click-on Grab b", HELD, "state from_the_arm", "quit"], M.STUDIO)
    c.ran_clean(run)
    c("it is on its way", run["on_its_way"]["grab_at_work"] == "1" and run["on_its_way"]["status"] == "SO-101 grabs a.", run["on_its_way"]["status"])
    c("Reset ends it, and all is back to the last digit", run["reset"]["grab"] == "nothing" and run["reset"]["physics"] == "off" and not Y.moved_parts(run["start"], run["reset"]), run["reset"]["grab"])
    c("a slider ends it at once", run["slid"]["grab_at_work"] == "0" and run["slid"]["grab"] == "nothing", run["slid"]["grab"])
    slid, later = (R.pose(run[state], "chosen_pose") for state in ("slid", "slid_later"))
    c("... and from there on only that slider's joint moves", max(abs(a - b) for a, b in zip(slid[:4], later[:4])) < 1.5 and abs(slid[4] - later[4]) > 5, (slid, later))
    c("Stop ends it, and the arm stands still", run["stopped"]["grab"] == "nothing" and max(abs(a - b) for a, b in zip(R.pose(run["stopped"], "chosen_pose")[:5], R.pose(run["stopped_later"], "chosen_pose")[:5])) < 1.5, (run["stopped"]["chosen_pose"], run["stopped_later"]["chosen_pose"]))
    c("the thing did not move for any of that", Y.places(run["stopped_later"])["a"].from_(Y.places(run["start"])["a"]) < 1e-3, "")
    held, carried, down = (Y.places(run[state])["a"] for state in ("held", "carried", "down"))
    c("what is held goes along with the sliders", run["carried"]["grab"] == "holding" and carried.from_(held) > 0.04, (held, carried))
    c("Let go puts it down where the arm is by then", run["down"]["grab"] == "nothing" and math.hypot(down.x - carried.x, down.y - carried.y) < 0.02 and abs(down.z - Y.places(run["start"])["a"].z) < 1e-3 and down.upright() < 1, (carried, down, run["down"]["status"]))
    c("Reset takes all of it back", not Y.moved_parts(run["start"], run["undone"]), "")
    c("from the arm's own button it grabs what is picked in the list", run["from_the_arm"]["grab"] == "holding" and run["from_the_arm"]["grab_thing"] == "b", (run["from_the_arm"]["grab"], run["from_the_arm"]["grab_thing"]))
    out_of_it(c, run)


def the_chosen_arm(c, root, port):
    """With two arms it is the chosen one that grabs, and the other stands still. One that is not anchored has to be anchored first."""
    y = A.PLACES[A.TWO][1]
    folder, opened = begin(root, "chosen", [], usual=(block("mine", 0.18, y), *A.arms({A.ONE: (), A.TWO: ("sliders",)}), A.TABLE))
    run = M.simulate(folder, port, [*opened, f"click-on {A.TWO}", "wait 0.1", "click-on mine", "wait 0.1", "state start", "click-on Grab", HELD, "state held", "shot held", "click-on Let go", FREE, "wait 0.5", "state down", "quit"], M.STUDIO)
    c.ran_clean(run)
    start, held, down = (Y.places(run[state]) for state in ("start", "held", "down"))
    c("the arm that was clicked last is the chosen one", run["start"]["chosen_arm"] == A.TWO, run["start"]["chosen_arm"])
    c("it holds the thing", held["mine"].z - start["mine"].z > 0.03 and run["held"]["status"].startswith(f"{A.TWO} holds mine."), (held["mine"], run["held"]["status"]))
    c("... and puts it down", down["mine"].from_(start["mine"]) < 0.012, (start["mine"], down["mine"]))
    c("the other arm keeps its pose", A.apart(A.poses(run["held"])[A.ONE], A.poses(run["start"])[A.ONE]) < 2, run["held"]["arm_poses"])
    loose = Y.ARM.replace("/>", ' anchored="false"/>')
    folder, opened = begin(root, "loose", [], usual=(block("mine", 0.17, 0.0), loose, Y.TABLE))
    run = M.simulate(folder, port, [*opened, "click-on mine", "wait 0.1", "state start", "click-on Grab", "wait 0.5", "state pressed", "click-on SO-101", "click-on Anchor", "click-on mine", "wait 0.1", "click-on Grab", HELD, "state held", "quit"], M.STUDIO)
    c.ran_clean(run)
    c("a loose arm would tip over, so Grab is off and says what helps", run["start"]["grab_why_not"] == "Anchor SO-101 first. Loose, it tips over when it reaches out." and run["pressed"]["physics"] == "off", (run["start"]["grab_why_not"], run["pressed"]["physics"]))
    c("... and once it is anchored it holds the thing", Y.places(run["held"])["mine"].z - Y.places(run["start"])["mine"].z > 0.03, Y.places(run["held"])["mine"])


def nothing_of_it_reaches_the_real_arm(c, root, port):
    """On pretend servos. With "Move the real arm" on, or while the real arm is in use, Grab is off and says why. After it, the scripts that move the real arm
    are told the same, byte for byte, as if nothing had been grabbed, and a recording that is made then begins at rest."""
    slides = [step for name, to in (("Elbow", 0.4), ("Shoulder pan", 0.6)) for step in (f"slide {name} {to}", "wait 4")]
    drive = [*M.OPEN_REAL_ARM, "tick Move the real arm", "wait 0.1", "click-on a", "wait 0.1", "state ticked", "click-on SO-101", "wait 0.1", "slide Elbow 0.5", "wait 0.1", "click-on Switch the motors on", "wait-for have_ranges 1 5", "wait 0.5",
             "click-on a", "wait 0.1", "state driving", "click-on SO-101", "wait 0.1", *slides, "click-on Stop: back to rest", "wait-for source None 30", "untick Move the real arm"]
    record = ["click-on Record the world", "wait 1", "slide Elbow 0.9", "wait 1", "state recording", "key space", "wait 0.6"]

    def told(name: str, first: list) -> tuple:
        folder, opened = begin(root, name, [block("a", 0.18, 0.0)])
        for script in ("drive_arm.py", "play_on_arm.py"):
            (folder / "streamer" / script).write_text(f"#!{sys.executable}\n" + R.PRETEND_SERVOS.format(streamer=str(M.STREAMER)))
        run = M.simulate(folder, port, [*opened, "click-on a", "wait 0.1", *first, *drive, *record, "state end", "quit"], M.STUDIO, timeout=200)
        c.ran_clean(run)
        return run, (folder / "streamer" / "heard.log").read_bytes(), (folder / "streamer" / "sent.log").read_text(), folder

    grabbing = ["state none", "click-on Grab", HELD, "state held"]
    (run, heard, sent, folder), (_, heard_without, sent_without, _) = told("then-real", grabbing), told("only-real", [])
    c("the arm on screen held the thing before", run["held"]["grab"] == "holding" and run["held"]["with_real_arm"] == "0" and run["held"]["motors_on"] == "0", run["held"]["grab"])
    c("no script had been told anything until then", heard.count(b"\n") == 3, heard)
    c("with the box ticked Grab is off, and says why", "Move the real arm" in run["ticked"]["grab_why_not"], run["ticked"]["grab_why_not"])
    c("while the real arm is in use, too", run["driving"]["motors_on"] == "1" and run["driving"]["grab_why_not"] != "", run["driving"]["grab_why_not"])
    c("what holds the thing on screen is no Grab any more by then", run["driving"]["grab"] == "nothing", run["driving"]["grab"])
    c("the script was told the same, byte for byte, as without a Grab", heard == heard_without, (heard, heard_without))
    goals = lambda log: [line for line in log.splitlines() if line.startswith("Goal_Position")]
    c("... and the first goals its motors got are the same", goals(sent)[:5] == goals(sent_without)[:5] and goals(sent), (goals(sent)[:2], goals(sent_without)[:2]))
    names = [path for path in folder.rglob("*.txt") if path.parent.name == "recordings"]
    c("one recording was made", len(names) == 1, names)
    poses = [[float(word) for word in line.split()[2:8]] for line in names[0].read_text().splitlines() if not line.startswith("#")] if names else []
    c("... in which the arm begins at rest, not where Grab had it", len(poses) > 100 and max(max(abs(a - b) for a, b in zip(pose, M.REST)) for pose in poses[:50]) < 0.03, poses[:1])


SCENARIOS = [pick_and_place, sorting, says_no, is_ended_by_hand, the_chosen_arm, nothing_of_it_reaches_the_real_arm]


if __name__ == "__main__":
    sys.exit(M.run_in_turns([M.named_in_the_command(SCENARIOS)], "grab"))
