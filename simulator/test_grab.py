#!/usr/bin/env python3

import math
import sys

import scene_files
import test_arms
from menu_state import controls, largest_difference
from menu_steps import OPEN_REAL_ARM_SECTION
from scene_files import ARM_XML, TABLE_TOP_METRES, moved_parts, open_and_wait, part_xml, places, write_scene
from simulator_run import REST_POSE, STREAMER, STUDIO_STYLE, chosen_scenarios, make_folder, run_in_turns, simulate
from test_arms import ARM_PLACES, ONE, TWO, arms_xml, largest_joint_difference, poses_in_degrees
from test_default_worlds import open_default, parts_in_file
from test_play_arm import ON_SCREEN_ONLY, PRETEND_SERVOS, pose_in_degrees

WAIT_UNTIL_HELD = "wait-for grab holding 25"
WAIT_UNTIL_LET_GO = "wait-for grab_at_work 0 25"


def each_by_the_button(check, root, port, name: str):
    things = [which for which, part in parts_in_file(name).items() if part.get("shape") != "bin"]
    steps = ["wait 0.3", *open_default(name), *ON_SCREEN_ONLY]
    for n, which in enumerate(things):
        steps += [
            f"click-on {which}", "wait 0.1", f"state before{n}",
            "click-on Grab", WAIT_UNTIL_HELD, "wait 0.5", f"state held{n}",
            f"shot held{n}", "click-on Let go", WAIT_UNTIL_LET_GO, "wait 0.5", f"state down{n}",
        ]
    run = simulate(make_folder(root, "grab-" + name.replace(" ", "-"), {}), port, [*steps, "quit"], STUDIO_STYLE)
    check.ran_clean(run)
    for n, which in enumerate(things):
        before, held, down = (places(run[f"{state}{n}"]) for state in ("before", "held", "down"))
        check(
            f"{name}: {which} is held",
            run[f"held{n}"]["grab"] == "holding" and run[f"held{n}"]["grab_thing"] == which,
            (run[f"held{n}"]["grab"], run[f"held{n}"]["status"]),
        )
        check(f"{name}: ... above where it was", held[which].z - before[which].z > 0.03, (before[which], held[which]))
        check(
            f"{name}: ... and stands there again after Let go",
            down[which].distance_to(before[which]) < 0.012 and run[f"down{n}"]["grab"] == "nothing",
            (before[which], down[which], run[f"down{n}"]["status"]),
        )
    check(
        f"{name}: the real arm is out of it",
        all(run[state][key] == "0" for state in run.states for key in ("with_real_arm", "edit_real_arm", "motors_on")),
        "",
    )


def pick_and_place(check, root, port): each_by_the_button(check, root, port, "Pick and place")


def sorting(check, root, port): each_by_the_button(check, root, port, "Sorting")


def block_xml(name: str, x: float, y: float, side: float = 0.03, **more) -> str:
    return part_xml(name, "box", (side,) * 3, (x, y, TABLE_TOP_METRES), **more)


def begin_world(root, name: str, parts: list, usual=(ARM_XML, scene_files.TABLE_XML)) -> tuple:
    folder = make_folder(root, "grab-" + name, {})
    write_scene(folder, "world", parts, usual=usual)
    return folder, [*open_and_wait("world"), *ON_SCREEN_ONLY]


def state_after(check, run) -> None:
    check(
        "the real arm is out of it",
        all(run[state][key] == "0" for state in run.states for key in ("with_real_arm", "edit_real_arm", "motors_on")),
        "",
    )


def says_no(check, root, port):
    folder, opened = begin_world(root, "no", [
        block_xml("wide", 0.18, 0.0, 0.07),
        block_xml("far", 0.33, 0.12),
        block_xml("stuck", 0.18, -0.12, anchored=True),
        block_xml("left", 0.16, 0.12),
        block_xml("middle", 0.16, 0.151),
        block_xml("right", 0.16, 0.182),
        block_xml("behind", 0.129, 0.151),
        block_xml("before", 0.191, 0.151),
    ])
    asked = [
        step
        for which in ("wide", "far", "middle")
        for step in (f"click-on {which}", "wait 0.1", "click-on Grab", "wait 0.6", f"state {which}")
    ]
    run = simulate(folder, port, [
        *opened, "state start",
        *asked, "click-on stuck", "wait 0.1", "state stuck",
        "click-on table", "wait 0.1", "state table",
        "click-on Workspace", "wait 0.1", "state none",
        "click-on SO-101", "wait 0.1", "click-on Grab a thing", "wait 0.1", "state arm_picked",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for which, words in (
        ("wide", "wide is too wide: the gripper takes up to 6 cm."),
        ("far", "far is out of reach of a gripper that points down."),
        ("middle", "middle has no room beside it for the gripper."),
    ):
        state = run[which]
        check.equal(f"{which}: it says why not", state["status"], words)
        check(
            f"{which}: ... and nothing has moved, and physics is off again",
            (
                state["arm_pose"] == run["start"]["arm_pose"]
                and not moved_parts(run["start"], state)
                and state["physics"] == "off"
            ),
            (state["arm_pose"], state["physics"]),
        )
    for which in ("stuck", "table", "none"):
        check(f"{which}: there is no Grab", "Grab" not in controls(run[which]), controls(run[which]))
    offered = [
        label.removeprefix("Grab ")
        for label in controls(run["arm_picked"])
        if label.startswith("Grab ") and label != "Grab a thing"
    ]
    check.equal(
        "the arm has a button too, which lists what is loose and no more",
        offered,
        ["wide", "far", "left", "middle", "right", "behind", "before"],
    )
    state_after(check, run)


def is_ended_by_hand(check, root, port):
    folder, opened = begin_world(root, "ended", [block_xml("a", 0.18, 0.0), block_xml("b", 0.18, 0.10)])
    begun = ["click-on Grab", "wait-for grab_at_work 1 5", "wait 0.6"]
    run = simulate(folder, port, [
        *opened, "click-on a", "wait 0.1", "state start",
        *begun, "state on_its_way",
        "click-on Reset", "wait 0.3", "state reset",
        *begun, "click-on SO-101", "wait 0.1", "slide Wrist roll 0.3", "wait 0.1", "state slid",
        "wait 1.5", "state slid_later",
        "click-on Reset", "wait 0.2", "click-on a", "wait 0.1", *begun, "click-on Stop grabbing", "wait 0.3",
        "state stopped",
        "wait 1", "state stopped_later",
        "click-on Reset", "wait 0.2", "click-on Grab", WAIT_UNTIL_HELD, "state held",
        "click-on SO-101", "wait 0.1", "slide Shoulder pan 0.62", "wait 2.5", "state carried",
        "shot carried", "click-on Let go", WAIT_UNTIL_LET_GO, "wait 0.8", "state down",
        "click-on Reset", "wait 0.3", "state undone",
        "click-on Grab a thing", "wait 0.1", "click-on Grab b", WAIT_UNTIL_HELD, "state from_the_arm",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "it is on its way",
        run["on_its_way"]["grab_at_work"] == "1" and run["on_its_way"]["status"] == "SO-101 grabs a.",
        run["on_its_way"]["status"],
    )
    check(
        "Reset ends it, and all is back to the last digit",
        (
            run["reset"]["grab"] == "nothing"
            and run["reset"]["physics"] == "off"
            and not moved_parts(run["start"], run["reset"])
        ),
        run["reset"]["grab"],
    )
    check(
        "a slider ends it at once",
        run["slid"]["grab_at_work"] == "0" and run["slid"]["grab"] == "nothing",
        run["slid"]["grab"],
    )
    slid, later = (pose_in_degrees(run[state], "chosen_pose") for state in ("slid", "slid_later"))
    check(
        "... and from there on only that slider's joint moves",
        largest_difference(slid[:4], later[:4]) < 1.5 and abs(slid[4] - later[4]) > 5,
        (slid, later),
    )
    check(
        "Stop ends it, and the arm stands still",
        (
            run["stopped"]["grab"] == "nothing"
            and largest_difference(
                pose_in_degrees(run["stopped"], "chosen_pose")[:5],
                pose_in_degrees(run["stopped_later"], "chosen_pose")[:5],
            ) < 1.5
        ),
        (run["stopped"]["chosen_pose"], run["stopped_later"]["chosen_pose"]),
    )
    check(
        "the thing did not move for any of that",
        places(run["stopped_later"])["a"].distance_to(places(run["start"])["a"]) < 1e-3,
        "",
    )
    held, carried, down = (places(run[state])["a"] for state in ("held", "carried", "down"))
    check(
        "what is held goes along with the sliders",
        run["carried"]["grab"] == "holding" and carried.distance_to(held) > 0.04,
        (held, carried),
    )
    check(
        "Let go puts it down where the arm is by then",
        (
            run["down"]["grab"] == "nothing"
            and math.hypot(down.x - carried.x, down.y - carried.y) < 0.02
            and abs(down.z - places(run["start"])["a"].z) < 1e-3
            and down.lean_degrees() < 1
        ),
        (carried, down, run["down"]["status"]),
    )
    check("Reset takes all of it back", not moved_parts(run["start"], run["undone"]), "")
    check(
        "from the arm's own button it grabs what is picked in the list",
        run["from_the_arm"]["grab"] == "holding" and run["from_the_arm"]["grab_thing"] == "b",
        (run["from_the_arm"]["grab"], run["from_the_arm"]["grab_thing"]),
    )
    state_after(check, run)


def the_chosen_arm(check, root, port):
    y = ARM_PLACES[TWO][1]
    folder, opened = begin_world(
        root,
        "chosen",
        [],
        usual=(block_xml("mine", 0.18, y), *arms_xml({ONE: (), TWO: ("sliders",)}), test_arms.LARGE_TABLE_XML),
    )
    run = simulate(folder, port, [
        *opened, f"click-on {TWO}", "wait 0.1", "click-on mine", "wait 0.1", "state start",
        "click-on Grab", WAIT_UNTIL_HELD, "state held",
        "shot held", "click-on Let go", WAIT_UNTIL_LET_GO, "wait 0.5", "state down",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    start, held, down = (places(run[state]) for state in ("start", "held", "down"))
    check.equal("the arm that was clicked last is the chosen one", run["start"]["chosen_arm"], TWO)
    check(
        "it holds the thing",
        held["mine"].z - start["mine"].z > 0.03 and run["held"]["status"].startswith(f"{TWO} holds mine."),
        (held["mine"], run["held"]["status"]),
    )
    check("... and puts it down", down["mine"].distance_to(start["mine"]) < 0.012, (start["mine"], down["mine"]))
    check(
        "the other arm keeps its pose",
        largest_joint_difference(poses_in_degrees(run["held"])[ONE], poses_in_degrees(run["start"])[ONE]) < 2,
        run["held"]["arm_poses"],
    )
    loose = ARM_XML.replace("/>", ' anchored="false"/>')
    folder, opened = begin_world(root, "loose", [], usual=(block_xml("mine", 0.17, 0.0), loose, scene_files.TABLE_XML))
    run = simulate(folder, port, [
        *opened, "click-on mine", "wait 0.1", "state start",
        "click-on Grab", "wait 0.5", "state pressed",
        "click-on SO-101", "click-on Anchor", "click-on mine", "wait 0.1", "click-on Grab", WAIT_UNTIL_HELD,
        "state held",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "a loose arm would tip over, so Grab is off and says what helps",
        (
            run["start"]["grab_why_not"] == "Anchor SO-101 first. Loose, it tips over when it reaches out."
            and run["pressed"]["physics"] == "off"
        ),
        (run["start"]["grab_why_not"], run["pressed"]["physics"]),
    )
    check(
        "... and once it is anchored it holds the thing",
        places(run["held"])["mine"].z - places(run["start"])["mine"].z > 0.03,
        places(run["held"])["mine"],
    )


def nothing_of_it_reaches_the_real_arm(check, root, port):
    slides = [step for name, to in (("Elbow", 0.4), ("Shoulder pan", 0.6)) for step in (f"slide {name} {to}", "wait 4")]
    drive = [
        *OPEN_REAL_ARM_SECTION, "tick Move the real arm", "wait 0.1", "click-on a", "wait 0.1", "state ticked",
        "click-on SO-101", "wait 0.1", "slide Elbow 0.5", "wait 0.1", "click-on Switch the motors on",
        "wait-for have_ranges 1 5", "wait 0.5", "click-on a", "wait 0.1", "state driving",
        "click-on SO-101", "wait 0.1", *slides, "click-on Stop: back to rest", "wait-for source None 30",
        "untick Move the real arm",
    ]
    record = [
        "click-on Record the world", "wait 1", "slide Elbow 0.9", "wait 1", "state recording",
        "key space", "wait 0.6",
    ]

    def told(name: str, first: list) -> tuple:
        folder, opened = begin_world(root, name, [block_xml("a", 0.18, 0.0)])
        for script in ("drive_arm.py", "play_on_arm.py"):
            (folder / "streamer" / script).write_text(
                f"#!{sys.executable}\n"
                + PRETEND_SERVOS.format(streamer=str(STREAMER))
            )
        run = simulate(folder, port, [
            *opened, "click-on a", "wait 0.1", *first, *drive, *record, "state end",
            "quit",
        ], STUDIO_STYLE, timeout=200)
        check.ran_clean(run)
        heard, sent = folder / "streamer" / "heard.log", folder / "streamer" / "sent.log"
        return run, heard.read_bytes(), sent.read_text(), folder

    grabbing = ["state none", "click-on Grab", WAIT_UNTIL_HELD, "state held"]
    (run, heard, sent, folder), (_, heard_without, sent_without, _) = told("then-real", grabbing), told("only-real", [])
    check(
        "the arm on screen held the thing before",
        run["held"]["grab"] == "holding" and run["held"]["with_real_arm"] == "0" and run["held"]["motors_on"] == "0",
        run["held"]["grab"],
    )
    check("no script had been told anything until then", heard.count(b"\n") == 3, heard)
    check(
        "with the box ticked Grab is off, and says why",
        "Move the real arm" in run["ticked"]["grab_why_not"],
        run["ticked"]["grab_why_not"],
    )
    check(
        "while the real arm is in use, too",
        run["driving"]["motors_on"] == "1" and run["driving"]["grab_why_not"] != "",
        run["driving"]["grab_why_not"],
    )
    check.equal("what holds the thing on screen is no Grab any more by then", run["driving"]["grab"], "nothing")
    check(
        "the script was told the same, byte for byte, as without a Grab",
        heard == heard_without,
        (heard, heard_without),
    )
    goals = lambda log: [line for line in log.splitlines() if line.startswith("Goal_Position")]
    check(
        "... and the first goals its motors got are the same",
        goals(sent)[:5] == goals(sent_without)[:5] and goals(sent),
        (goals(sent)[:2], goals(sent_without)[:2]),
    )
    names = [path for path in folder.rglob("*.txt") if path.parent.name == "recordings"]
    check("one recording was made", len(names) == 1, names)
    poses = (
        [
            [float(word) for word in line.split()[2:8]]
            for line in names[0].read_text().splitlines()
            if not line.startswith("#")
        ]
        if names
        else []
    )
    check(
        "... in which the arm begins at rest, not where Grab had it",
        len(poses) > 100 and max(largest_difference(pose, REST_POSE) for pose in poses[:50]) < 0.03,
        poses[:1],
    )


SCENARIOS = [pick_and_place, sorting, says_no, is_ended_by_hand, the_chosen_arm, nothing_of_it_reaches_the_real_arm]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "grab"))
