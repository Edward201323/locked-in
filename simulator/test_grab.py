#!/usr/bin/env python3

import math
import sys

import scene_files
import test_arms
from menu_state import controls, largest_difference
from menu_steps import (
    OPEN_REAL_ARM_SECTION, TICK_REAL_ARM, UNTICK_REAL_ARM, WAIT_FOR_ARM_SLIDERS, WAIT_UNTIL_ARM_ARRIVES,
    WAIT_UNTIL_ARM_SCRIPT_ENDS,
)
from scene_files import ARM_XML, TABLE_TOP_METRES, moved_parts, open_and_wait, part_xml, places, write_scene
from simulator_run import REST_POSE, STREAMER, STUDIO_STYLE, chosen_scenarios, make_folder, run_in_turns, simulate
from test_arms import ARM_PLACES, ONE, TWO, arms_xml, largest_joint_difference, poses_in_degrees
from test_default_worlds import open_default, parts_in_file
from test_play_arm import ON_SCREEN_ONLY, PRETEND_SERVOS, pose_in_degrees

WAIT_UNTIL_HELD = "wait-for grab holding 25"
WAIT_UNTIL_LET_GO = "wait-for grab_at_work 0 25"
LET_GO_HERE = ["click-on Let go", "wait 0.1", "key enter", "wait-for grab_at_work 1 5"]
PLAY = ["click-on Play physics", "wait-for physics playing 20"]


def each_by_the_button(check, root, port, name: str):
    things = [which for which, part in parts_in_file(name).items() if part.get("shape") != "bin"]
    steps = ["wait 0.3", *open_default(name), *ON_SCREEN_ONLY, *PLAY]
    for n, which in enumerate(things):
        steps += [
            f"click-on {which}", "wait 0.1", f"state before{n}",
            "click-on Grab", WAIT_UNTIL_HELD, "wait 0.5", f"state held{n}",
            f"shot held{n}", *LET_GO_HERE, WAIT_UNTIL_LET_GO, "wait 0.5", f"state down{n}",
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
        block_xml("heavy", 0.12, 0.0, 0.05, material="Metal"),
        block_xml("icy", 0.12, -0.11, 0.045, material="Ice"),
    ])
    asked = [
        step
        for which in ("wide", "far", "middle", "heavy", "icy")
        for step in (f"click-on {which}", "wait 0.1", "click-on Grab", "wait 0.6", f"state {which}")
    ]
    run = simulate(folder, port, [
        *opened, *PLAY, "wait 1", "state start",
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
        ("heavy", "heavy is too heavy for this grip."),
        ("icy", "icy is too slippery to hold."),
    ):
        state = run[which]
        check.equal(f"{which}: it says why not", state["status"], words)
        check(
            f"{which}: ... and nothing has moved, and physics goes on",
            (
                largest_joint_difference(pose_in_degrees(state), pose_in_degrees(run["start"])) < 0.5
                and all(
                    place.distance_to(places(run["start"])[name]) < 1e-3
                    and largest_difference(sum(place.rows, []), sum(places(run["start"])[name].rows, [])) < 0.01
                    for name, place in places(state).items()
                )
                and (state["physics"], state["grab_at_work"]) == ("playing", "0")
            ),
            (state["arm_pose"], state["physics"], state["grab_at_work"]),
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
        ["wide", "far", "left", "middle", "right", "behind", "before", "heavy", "icy"],
    )
    state_after(check, run)


def is_ended_by_hand(check, root, port):
    folder, opened = begin_world(root, "ended", [block_xml("a", 0.18, 0.0), block_xml("b", 0.18, 0.10)])
    begun = ["click-on Grab", "wait-for grab_at_work 1 5", "wait 0.6"]
    run = simulate(folder, port, [
        *opened, "click-on a", "wait 0.1", "state start",
        *PLAY, *begun, "state on_its_way",
        "click-on Reset", "wait 0.3", "state reset",
        *PLAY, *begun, "state on_its_way_again", "untick Physics", "wait 0.3", "state unticked", "tick Physics", "wait 0.1",
        *PLAY, *begun, "click-on SO-101", "wait 0.1", "slide Wrist roll 0.3", "wait 0.1", "state slid",
        "wait 1.5", "state slid_later",
        "click-on Reset", "wait 0.2", "click-on a", "wait 0.1", *PLAY, *begun, "click-on Stop grabbing", "wait 0.3",
        "state stopped",
        "wait 1", "state stopped_later",
        "click-on Reset", "wait 0.2", *PLAY, "click-on Grab", WAIT_UNTIL_HELD, "state held",
        "click-on SO-101", "wait 0.1", "slide Shoulder pan 0.62", *WAIT_UNTIL_ARM_ARRIVES,
        "state carried",
        "shot carried", *LET_GO_HERE, WAIT_UNTIL_LET_GO, "wait 0.8", "state down",
        "click-on Reset", "wait 0.3", "state undone",
        *PLAY, "click-on Grab a thing", "wait 0.1", "click-on Grab b", WAIT_UNTIL_HELD, "state from_the_arm",
        "slide Gripper 0.9", *WAIT_UNTIL_ARM_ARRIVES, "state opened_by_hand",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "it is on its way",
        run["on_its_way"]["grab_at_work"] == "1" and run["on_its_way"]["status"] == "SO-101 goes to a.",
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
        "it no longer says that the arm goes there when physics ends in another way",
        "goes to" in run["on_its_way_again"]["status"] and "goes to" not in run["unticked"]["status"],
        (run["on_its_way_again"]["status"], run["unticked"]["status"]),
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
    check.equal(
        "a gripper that its slider opens lets the thing go, and it says so",
        (run["opened_by_hand"]["grab"], run["opened_by_hand"]["status"]),
        ("nothing", "b fell out of the gripper."),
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
        *PLAY, "click-on Grab", WAIT_UNTIL_HELD, "state held",
        "shot held", *LET_GO_HERE, WAIT_UNTIL_LET_GO, "wait 0.5", "state down",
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
        "click-on SO-101", "click-on Anchor", "click-on mine", "wait 0.1", *PLAY, "click-on Grab", WAIT_UNTIL_HELD,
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
        *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM, "wait 0.1", "click-on a", "wait 0.1", "state ticked",
        "click-on SO-101", "wait 0.1", "slide Elbow 0.5", "wait 0.1", "click-on Switch the motors on",
        WAIT_FOR_ARM_SLIDERS, "wait 0.5", "click-on a", "wait 0.1", "state driving",
        "click-on SO-101", "wait 0.1", *slides, "click-on Stop: back to rest", WAIT_UNTIL_ARM_SCRIPT_ENDS,
        *UNTICK_REAL_ARM,
    ]
    record = [
        "click-on Record the world", "wait 1", "slide Elbow 0.9", *WAIT_UNTIL_ARM_ARRIVES, "state recording",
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

    grabbing = ["state none", *PLAY, "click-on Grab", WAIT_UNTIL_HELD, "state held"]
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


def only_while_physics_plays(check, root, port):
    folder, opened = begin_world(root, "only-playing", [block_xml("a", 0.18, 0.0)])
    ways = {"off": [], "off, box unticked": ["untick Physics"], "paused": [*PLAY, "wait 0.3", "click-on Pause physics"]}
    steps = [*opened]
    for name, way in ways.items():
        steps += [
            *way, "wait 0.1", "click-on a", "wait 0.1", f"state {name}",
            "click-on Grab", "wait 0.6", f"state {name}, beside it",
            "click-on Select", "click-on SO-101", "wait 0.1", "click-on Grab a thing", "wait 0.6", f"state {name}, of the arm",
            *(["tick Physics"] if "unticked" in name else []),
        ]
    run = simulate(folder, port, [
        *steps, "click-on a", "wait 0.1", "click-on Play physics", "wait 0.1", "state playing",
        "click-on Grab", "wait 0.6", "click-on Pause physics", "wait 0.1", "state waits", "wait 0.8", "state waits_on",
        "click-on Play physics", WAIT_UNTIL_HELD, "wait 0.3", "click-on Pause physics", "wait 0.1", "state held",
        "click-on Let go", "wait 0.8", "state still_held",
        "click-on Select", "click-on SO-101", "wait 0.1", "click-on Let go", "wait 0.8", "state still_held_by_the_arm",
        "click-on Play physics", "wait 0.2", *LET_GO_HERE, WAIT_UNTIL_LET_GO, "wait 0.3", "state down",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for name in ways:
        words = "Tick Physics and press Play first." if "unticked" in name else "Press Play first."
        before = run[name]
        for button in ("beside it", "of the arm"):
            state = run[f"{name}, {button}"]
            check.equal(f"{name}, the button {button}: it says why not", state["status"], words)
            check(
                f"{name}, the button {button}: ... and nothing begins",
                (
                    all(state[key] == before[key] for key in ("physics", "physics_seconds", "physics_wanted", "arm_pose"))
                    and state["grab_at_work"] == "0"
                    and not moved_parts(before, state)
                ),
                {key: state[key] for key in ("physics", "physics_seconds", "physics_wanted", "grab_at_work")},
            )
    check.equal("nothing is in the way of it while physics plays", run["playing"]["grab_why_not"], "")
    waits, waits_on = run["waits"], run["waits_on"]
    check(
        "paused on the way, the arm waits, and goes on after Play",
        waits["grab_at_work"] == waits_on["grab_at_work"] == "1" and waits["arm_pose"] == waits_on["arm_pose"],
        (waits["grab"], waits_on["grab"]),
    )
    for name in ("still_held", "still_held_by_the_arm"):
        check(
            f"{name}: Let go waits for Play too, and says so",
            (
                run[name]["status"] == "Press Play first."
                and run[name]["physics"] == "paused"
                and run[name]["grab"] == "holding"
                and not moved_parts(run["held"], run[name])
            ),
            (run[name]["status"], run[name]["physics"], run[name]["grab"]),
        )
    check("... and works after it", run["down"]["grab"] == "nothing" and places(run["down"])["a"].z < 0.02, run["down"]["grab"])
    state_after(check, run)


def says_what_the_arm_does(check, root, port):
    on_its_way = {
        "going there": "SO-101 goes to a.",
        "coming down": "SO-101 comes down to a.",
        "closing": "SO-101 closes its gripper on a.",
        "lifting": "SO-101 tries to lift a.",
        "holding": "SO-101 holds a. Move it with the ball or the sliders.",
        "putting down": "SO-101 puts a down.",
        "opening": "SO-101 opens its gripper.",
        "leaving": "SO-101 moves away from a.",
    }
    folder, opened = begin_world(root, "words", [block_xml("a", 0.18, 0.0)])
    seen = [step for doing in on_its_way for step in (
        f"wait-for grab {doing} 25", "wait 0.05", f"state {doing}", *(LET_GO_HERE if doing == "holding" else []),
    )]
    run = simulate(folder, port, [
        *opened, "click-on a", "wait 0.1", *PLAY, "state start", "click-on Grab", *seen,
        WAIT_UNTIL_LET_GO, "wait 0.2", "state end",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for doing, words in on_its_way.items():
        check.equal(f"{doing}: that is what it says", (run[doing]["grab"], run[doing]["status"]), (doing, words))
    check(
        "it says that it holds the thing only once that is in the air",
        places(run["holding"])["a"].z - places(run["start"])["a"].z > 0.02,
        places(run["holding"])["a"],
    )
    check.equal("at the end it says where the thing is", run["end"]["status"], "a is put down.")

    under_both = [
        part_xml(f"bar {side}", "box", (0.06, 0.02, 0.02), (0.2, side * 0.08, TABLE_TOP_METRES + 0.031), anchored=True) for side in (-1, 1)
    ]
    long_block = part_xml("a", "box", (0.03, 0.18, 0.03), (0.2, 0.0, TABLE_TOP_METRES))
    folder, opened = begin_world(root, "slips", [long_block, *under_both])
    run = simulate(folder, port, [
        *opened, "click-on a", "wait 0.1", *PLAY, "click-on Grab",
        "wait-for grab lifting 25", "wait-for grab opening 25", "wait 0.05", "state again",
        "wait-for grab going there 25", "wait 0.05", "state goes_again",
        "wait-for grab lifting 25", "wait-for grab opening 25", "wait 0.05", "state gives_up",
        WAIT_UNTIL_LET_GO, "wait 0.2", "state end",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for name, words in {
        "again": "a slipped out of the gripper. SO-101 tries again.",
        "goes_again": "a slipped out of the gripper. SO-101 goes to it again.",
        "gives_up": "a slipped out of the gripper. SO-101 gives up.",
        "end": "a slipped out of the gripper.",
    }.items():
        check.equal(f"a thing that slips, {name}: it says so, and why", run[name]["status"], words)
    check.equal("a thing that slips: at the end nothing is held", run["end"]["grab"], "nothing")


def stopped_on_the_way(check, root, port):
    folder, opened = begin_world(root, "stopped", [block_xml("a", 0.18, 0.0)])
    whiles = {"going there": 0.3, "coming down": 0.2, "closing": 0.3, "lifting": 0.3}
    steps = [*opened, "click-on a", "wait 0.1"]
    for doing, later in whiles.items():
        steps += [
            *PLAY, "wait 0.3", f"state {doing} start", "click-on Grab", f"wait-for grab {doing} 25", f"wait {later}",
            "click-on Stop grabbing", "wait 0.3", f"state {doing} stopped",
            "click-on Reset", "wait 0.2",
        ]
    run = simulate(folder, port, [*steps, "quit"], STUDIO_STYLE)
    check.ran_clean(run)
    for doing in whiles:
        stopped = run[f"{doing} stopped"]
        risen = places(stopped)["a"].z - places(run[f"{doing} start"])["a"].z
        is_up = risen > 0.004
        check.equal(f"stopped while {doing}: the thing is up only if it was lifted", is_up, doing == "lifting")
        check.equal(f"stopped while {doing}: it holds only what it carries", stopped["grab"], "holding" if is_up else "nothing")
        words = "SO-101 holds a. Move it with the ball or the sliders." if is_up else "The grab was stopped. SO-101 doesn't hold a."
        check.equal(f"stopped while {doing}: ... and says that", stopped["status"], words)


def never_holds_what_it_lost(check, root, port):
    holds = lambda state: " holds " in state["status"] or state["grab"] == "holding"
    folder, opened = begin_world(root, "lost", [block_xml("a", 0.18, 0.0), block_xml("b", 0.18, 0.10)])
    moments = [f"moment {n}" for n in range(45)]
    run = simulate(folder, port, [
        *opened, "click-on a", "wait 0.1", *PLAY, "state start", "click-on Grab", WAIT_UNTIL_HELD,
        "click-on b", "wait 0.1", "click-on Grab", "wait 0.2", "state refused",
        "untick Physics", "wait 0.4", "state unticked", "tick Physics", "wait 0.2", "state ticked",
        "click-on a", "wait 0.1", *PLAY, "click-on Grab", WAIT_UNTIL_HELD, "wait 0.3", "click-on SO-101",
        "click-on Speed", "click-on ½×", "wait 0.1", "state held", "slide Gripper 0.98",
        *(step for name in moments for step in ("wait 0.02", f"state {name}")),
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal("with a thing in the gripper, another waits", run["refused"]["status"], "SO-101 holds a. Let go of it first.")
    for name in ("unticked", "ticked"):
        check(f"{name}: once physics has ended, it no longer says that it holds something", not holds(run[name]), run[name]["status"])
    height = lambda name: places(run[name])["a"].z
    fallen = [name for name in moments if height(name) < height("held") - 0.006]
    check("the opened gripper drops it", len(fallen) > 10 and height(moments[-1]) < height("start") + 0.002, len(fallen))
    wrong = [(name, run[name]["status"], round(height("held") - height(name), 4)) for name in fallen if holds(run[name])]
    check("at no moment of the fall does it say that it holds it", not wrong, wrong)

    folder, opened = begin_world(
        root, "lost-by-one-of-two", [], usual=(block_xml("a", 0.18, 0.0), *arms_xml({ONE: (), TWO: ()}), test_arms.LARGE_TABLE_XML),
    )
    run = simulate(folder, port, [
        *opened, f"click-on {ONE}", "wait 0.1", "click-on a", "wait 0.1", *PLAY, "state start", "click-on Grab", WAIT_UNTIL_HELD,
        f"click-on {ONE}", "wait 0.1", "state held", "slide Gripper 0.98", f"click-on {TWO}", "wait 2", "state other_arm",
        f"click-on {ONE}", "wait 0.3", "state first_arm_again",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check("the first arm holds it", holds(run["held"]), run["held"]["status"])
    for name in ("other_arm", "first_arm_again"):
        check(
            f"{name}: what fell while another arm was chosen is not said to be held",
            not holds(run[name]) and abs(places(run[name])["a"].z - places(run["start"])["a"].z) < 0.002,
            (run[name]["status"], places(run[name])["a"]),
        )


SCENARIOS = [
    pick_and_place, sorting, says_no, is_ended_by_hand, the_chosen_arm, nothing_of_it_reaches_the_real_arm,
    only_while_physics_plays, says_what_the_arm_does, stopped_on_the_way, never_holds_what_it_lost,
]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "grab"))
