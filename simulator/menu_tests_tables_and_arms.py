import math
import re
import sys
import typing

from camera import all_close
from menu_state import (
    added_parts, arms_that_follow, check_nothing_overlaps, check_tidy, controls, menu_says, menu_texts, number, numbers,
    table_size_and_place, table_top_cm, things,
)
from menu_steps import (
    ADD_BOX, DELETE_ARM, FOCUS_PART_NAME, FOCUS_SEARCH, FOCUS_TOOLBOX_SEARCH, GO_TO_WORLD_PAGE, JOINT_LABELS,
    LOW_LEGLESS_TABLE, NEW_WORLD, NO_ARM_MESSAGE, OPEN_REAL_ARM_SECTION, PICK_ARM, REAL_ARM_LABELS, SMALL_TABLE,
    TICK_REAL_ARM, WAIT_FOR_ARM_SCRIPT, WAIT_FOR_CAMERA, WAIT_FOR_FILES, WAIT_UNTIL_ARM_ARRIVES, WAIT_UNTIL_BALL_LET_GO,
    add_from_toolbox, open_world, play_on_real_arm, play_recording, save_as, set_table, type_in,
)
from pictures import png_pixels
from simulator_run import PAN, STUDIO_STYLE, TemporaryDisk, make_folder, simulate, wave_samples


def build_table(check, root, port):
    folder = make_folder(root, "build-table", {"wave": wave_samples(8)})
    table = lambda name: table_size_and_place(run[name])
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        *set_table(width=80, depth=60, height=20, x=12, y=-5), "state typed",
        *type_in("Part width", "60"), "wait 0.3", "shot square", "wait 0.2", "click-on Undo", "state before_square",
        "click-on Part depth", "type ^5", "state too_small",
        "key esc", "click-on Part X", "type ^95", "state away_from_arm",
        "key esc", "state as_before",
        *NEW_WORLD, "click-on Do not save", "state new",
        "key cmd-z", "state undone",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check("the table is today's to begin with", all_close(table("start"), [60, 140, 73, 20, 0]), table("start"))
    check("its size and place are typed in", all_close(table("typed"), [80, 60, 20, 12, -5]), table("typed"))
    width, height, rows = png_pixels(folder / "square.png")
    black = sum(1 for row in rows for x in range(0, 3 * (width * 840 // 1280), 3) if row[x:x + 3] == b"\0\0\0")
    check("a square table leaves no black holes in the picture", black == 0, f"{black} black pixels")
    check(
        "its top stays under the arm, which goes up with it",
        (
            all_close([table_top_cm(run["typed"])], [table_top_cm(run["start"])])
            and all_close(things(run["typed"])["SO-101"].place, [0, 0, 20])
        ),
        (table_top_cm(run["typed"]), things(run["typed"])["SO-101"].place),
    )
    check(
        "a table too small to be one is not taken",
        run["too_small"]["status"] == "Part depth can be 6 to 200." and all_close(table("too_small"), table("typed")),
        run["too_small"]["status"],
    )
    check(
        "moved out from under the arm, only the table moves",
        (
            all_close(table("away_from_arm"), [80, 60, 20, 95, -5])
            and things(run["away_from_arm"])["SO-101"] == things(run["typed"])["SO-101"]
        ),
        run["away_from_arm"]["parts"],
    )
    check("Esc leaves it as it was", all_close(table("as_before"), table("typed")), table("as_before"))
    check("New brings back today's table", all_close(table("new"), table("start")), table("new"))
    check("... and undo the other", all_close(table("undone"), table("typed")), table("undone"))

    lower_it = [
        *PICK_ARM, "wait 0.2", "slide Elbow 0.5", *WAIT_UNTIL_ARM_ARRIVES, "slide Shoulder lift 0.9",
        *WAIT_UNTIL_ARM_ARRIVES,
    ]
    small = set_table(**SMALL_TABLE)
    run = simulate(folder, port, [
        *small, "state small",
        *lower_it, "state lowered",
        "click-on table", "state building_meanwhile",
        "click-on Part width", "type ^90", "state in_the_way",
        "key enter", "state still_small",
        *type_in("Part height", "25"), "state lower_table",
        *PICK_ARM, "slide Shoulder lift 0.3", *WAIT_UNTIL_ARM_ARRIVES, "click-on table", *type_in("Part width", "90"),
        "state now_bigger",
        *PICK_ARM, "slide Shoulder lift 0.9", *WAIT_UNTIL_ARM_ARRIVES, "state stopped_by_bigger",
        "click-on Back to rest", "wait 0.3", "click-on table", "click-on Part width", "type ^70", "state going_to_rest",
        "key esc", *WAIT_UNTIL_ARM_ARRIVES, "state at_rest",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    below = lambda name: numbers(run[name], "ik_target")[2] * 100 - table_top_cm(run[name])
    check(
        "beside a small table the gripper goes down below its top",
        below("lowered") < -3,
        f"{below('lowered'):.1f} cm",
    )
    for name in ("lowered", "lower_table", "now_bigger", "stopped_by_bigger", "going_to_rest", "at_rest"):
        check(
            f"{name}: the arm is in no part of the table",
            number(run[name], "arm_depth") <= 2e-4,
            f"{number(run[name], 'arm_depth') * 1000:.2f} mm",
        )
    check(
        "the sliders and the table are on one page",
        (
            run["lowered"]["shown"],
            run["building_meanwhile"]["shown"],
            run["building_meanwhile"]["picked"],
        ) == ("Home", "Home", "table"),
        run["building_meanwhile"]["shown"],
    )
    check(
        "a table where the arm is now is not taken, and that is said",
        (
            run["in_the_way"]["status"] == "table does not fit there: SO-101 is in the way."
            and run["in_the_way"]["status_is_warning"] == "1"
            and all_close(table("still_small"), table("small"))
        ),
        (run["in_the_way"]["status"], table("still_small")),
    )
    check(
        "... but one that is clear of it is",
        all_close(table("lower_table"), [14, 14, 25, 0, 0]),
        table("lower_table"),
    )
    check(
        "with the arm out of the way the bigger one is",
        all_close(table("now_bigger")[:1], [90]),
        table("now_bigger"),
    )
    check(
        "... and stops the arm where the small one did not",
        below("stopped_by_bigger") > -0.5,
        f"{below('stopped_by_bigger'):.1f} cm",
    )


def build_while_moving(check, root, port):
    folder = make_folder(root, "build-moving", {})
    small = set_table(**SMALL_TABLE)
    moments = {"early": 0.7, "midway": 1.0, "late": 1.3}
    steps = [*small, *PICK_ARM, "wait 0.2", "slide Elbow 0.5", *WAIT_UNTIL_ARM_ARRIVES]
    for name, seconds in moments.items():
        steps += [
            "slide Shoulder lift 0.9", f"wait {seconds}", "click-on table", *type_in("Part width", "60"),
            f"state {name}",
            *WAIT_UNTIL_ARM_ARRIVES, f"state {name}_settled",
            *type_in("Part width", "14"), *PICK_ARM, "slide Shoulder lift 0.3",
            *WAIT_UNTIL_ARM_ARRIVES,
        ]
    run = simulate(folder, port, [*steps, "quit"], STUDIO_STYLE)
    check.ran_clean(run)
    for name in moments:
        settled = run[name + "_settled"]
        check(
            f"{name}: the arm is in no part of the table",
            number(settled, "arm_depth") <= 2e-4,
            (settled["arm_depth"], table_size_and_place(run[name]), run[name]["status"]),
        )


def build_stop_keys(check, root, port):
    folder = make_folder(root, "build-stop", {"wave": wave_samples(8)})
    begun = ["click-on Switch the motors on and play", WAIT_FOR_ARM_SCRIPT, "wait 2"]
    first, again = [*play_on_real_arm(), "wait 2"], ["click-on View", "click-on Home", "click-on Play physics", *begun]
    run = simulate(folder, port, [
        *first, *ADD_BOX, "click-on Part width", "state typing",
        "key space", "state space",
        "wait-for motors_on 0 20", *again, *ADD_BOX, FOCUS_PART_NAME, "wait 0.1", "key esc", "state escape",
        "wait-for motors_on 0 20", "state after_escape",
        *(
            step
            for page, field in (("Home", [FOCUS_SEARCH]), ("Toolbox", ["click-on Toolbox", FOCUS_TOOLBOX_SEARCH]))
            for key in ("space", "esc")
            for step in (
                *again,
                *field,
                "wait 0.1",
                "type ^ta",
                f"state searching_{page}_{key}",
                f"key {key}",
                f"state {key}_in_{page}",
                "wait-for motors_on 0 20",
            )
        ),
        "quit",
    ], STUDIO_STYLE, timeout=180)
    check.ran_clean(run)
    for page, key in ((page, key) for page in ("Home", "Toolbox") for key in ("space", "esc")):
        before, after = run[f"searching_{page}_{key}"], run[f"{key}_in_{page}"]
        check(
            f"{key} stops the arm while something is typed in the search of {page}",
            (
                before["shown"] == page
                and (
                    before["editing"],
                    before["motors_on"],
                    before["asked_to_finish"],
                    after["asked_to_finish"],
                ) == ("1", "1", "0", "1")
            ),
            (before["editing"], after["asked_to_finish"]),
        )
    check(
        "a field has the focus while the arm moves",
        (run["typing"]["editing"], run["typing"]["motors_on"], run["typing"]["asked_to_finish"]) == ("1", "1", "0"),
        run["typing"]["editing"],
    )
    check.equal("Space sends the arm back to rest all the same", run["space"]["asked_to_finish"], "1")
    check.equal("... and so does Esc", run["escape"]["asked_to_finish"], "1")
    check(
        "... without closing the program",
        "after_escape" in run.states and "box-2" in added_parts(run["after_escape"]),
        list(run.states),
    )

    fails = folder / "streamer" / "play_on_arm.py"
    fails.write_text(
        f"#!{sys.executable}\n"
        "import pathlib, sys, time\n"
        "began = time.monotonic()\n"
        f"while not pathlib.Path({str(folder / 'states' / 'running.txt')!r}).exists() and time.monotonic() < began + 60: time.sleep(0.05)\n"
        "print('Playing 8.0 s of recording.', flush=True)\n"
        "print('Joint elbow_flex did not answer.', file=sys.stderr)\n"
        "sys.exit(1)\n"
    )
    run = simulate(folder, port, [
        *play_on_real_arm()[:-1], *ADD_BOX, "state running",
        "wait-for motors_on 0 20", "wait 0.2", "state failed",
        *add_from_toolbox("Ball"), "state went_on",
        "quit",
    ], STUDIO_STYLE)
    check(
        "that the arm did not get back to rest is said on Home",
        (
            run["running"]["motors_on"] == "1"
            and "NOT get back to rest" in run["failed"]["status"]
            and run["failed"]["status_is_warning"] == "1"
        ),
        run["failed"]["status"],
    )
    check(
        "... for as long as the page has nothing newer to say",
        "NOT get back to rest" in run["went_on"]["status"],
        run["went_on"]["status"],
    )


def build_tables(check, root, port):
    folder = make_folder(root, "build-tables", {})
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        "dragpart table 60 -20", "wait 1.6", "state dragged",
        "click-on Undo", "state dragged_back",
        "click-on table", *type_in("Turn about Z", "30"), "state turned",
        "click-on Blue", "state blue",
        "click-on Plain", "state plain",
        "click-on Undo", "click-on Undo", "click-on Undo", "state plain_again",
        *add_from_toolbox("Table"), "state added",
        *type_in("Part up", "20"), "state raised",
        "click-on Copy", "state copied",
        "key delete", "state one_less",
        "click-on table", "key delete", "state without",
        *ADD_BOX, "state box",
        "click-on Undo", "click-on Undo", "state with_it",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check_nothing_overlaps(check, run)
    start = things(run["start"])
    now = lambda name, thing="table": things(run[name])[thing]
    check(
        "the table is dragged with the mouse",
        now("dragged").place != start["table"].place and run["dragged"]["picked"] == "table",
        now("dragged").place,
    )
    check.equal("... and nothing else moves", now("dragged", "SO-101"), start["SO-101"])
    check.equal("... in one step to undo", run["dragged_back"]["parts"], run["start"]["parts"])
    check(
        "it can be turned",
        all_close(now("turned").turns, [0, 0, 30]) and now("turned", "SO-101") == start["SO-101"],
        now("turned").turns,
    )
    check(
        "... painted, and made plain again",
        start["table"].is_plain and not now("blue").is_plain and now("plain").is_plain,
        [now(name).is_plain for name in ("start", "blue", "plain")],
    )
    check.equal("... and undo takes each of it back", run["plain_again"]["parts"], run["start"]["parts"])
    check(
        "the Toolbox adds another on the floor beside it",
        (
            list(added_parts(run["added"])) == ["table-2"]
            and now("added", "table-2").place[2] == 0
            and now("added", "table-2").is_plain
        ),
        run["added"]["parts"],
    )
    check("... that can hang on a wall", now("raised", "table-2").place[2] == 20, now("raised", "table-2").place)
    check(
        "it can be copied and deleted",
        (
            list(added_parts(run["copied"])) == ["table-2", "table-3"]
            and list(added_parts(run["one_less"])) == ["table-2"]
        ),
        run["copied"]["parts"],
    )
    check(
        "... also the one that the arm stands on",
        "table" not in things(run["without"]) and now("without", "SO-101") == start["SO-101"],
        run["without"]["parts"],
    )
    check(
        "then a new part goes on the table that is left",
        now("box", "box-1").place[2] == 93,
        now("box", "box-1").place,
    )
    check.equal("... and undo brings the table back", run["with_it"]["parts"], run["one_less"]["parts"])


def build_tables_stop_arm(check, root, port):
    folder = make_folder(root, "build-tables-stop-arm", {})
    lower_it = [
        *PICK_ARM, "wait 0.2", "slide Elbow 0.5", *WAIT_UNTIL_ARM_ARRIVES, "slide Shoulder lift 0.9",
        *WAIT_UNTIL_ARM_ARRIVES,
    ]
    for how, change in {
        "beside the first": [],
        "turned": type_in("Turn about Z", "15"),
        "in the air": [*type_in("Part height", "3"), *type_in("Part up", "24")],
    }.items():
        run = simulate(folder, port, [
            *set_table(**SMALL_TABLE), *add_from_toolbox("Table"), *type_in("Part width", "30"),
            *type_in("Part depth", "60"), *type_in("Part height", "27"), *type_in("Part X", "24"),
            *type_in("Part Y", "0"), *change, "state set",
            *lower_it, "state lowered",
            "shot lowered", "wait 0.2", "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        state = run["lowered"]
        over = numbers(state, "ik_target")[2] * 100 - table_top_cm(state, "table-2")
        check(
            f"a second table {how}: it is where it was put",
            all_close(table_size_and_place(state, "table-2")[3:], [24, 0]),
            table_size_and_place(state, "table-2"),
        )
        check(
            "... and the arm stops at its top",
            -0.5 < over < 6 and number(state, "arm_depth") <= 2e-4,
            f"{over:.1f} cm over it, {number(state, 'arm_depth') * 1000:.2f} mm in it",
        )


def build_robots(check, root, port):
    folder = make_folder(root, "build-robots", {})
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        *add_from_toolbox("SO-101"), "state added",
        *type_in("Part X", "-60"), *type_in("Part Y", "20"), *type_in("Turn about Z", "40"), "state placed",
        "click-on Copy", "state copied",
        "key delete", "state deleted",
        "key cmd-z", "state undone",
        "key delete", "dragpart SO-101-2 -20 30", "wait 1.6", "state dragged",
        "click-on SO-101", "key delete", "state arm_deleted",
        "key cmd-z", "state arm_undone",
        "dragpart SO-101 40 40", "wait 1.6", "state arm_dragged",
        "click-on Undo", *type_in("Turn about Z", "90"), *type_in("Part X", "12"), "state arm_placed",
        "click-on Copy", "state arm_copied",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check_nothing_overlaps(check, run)
    now = lambda name, thing="SO-101-2": things(run[name])[thing]
    of = lambda name: [thing for thing, part in things(run[name]).items() if part.shape == "so101"]
    check(
        "the Toolbox adds a whole robot",
        of("added") == ["SO-101", "SO-101-2"] and run["added"]["picked"] == "SO-101-2",
        run["added"]["parts"],
    )
    check(
        "... that does not follow the arm",
        now("added", "SO-101").follows_arm and not now("added").follows_arm,
        run["added"]["parts"],
    )
    check(
        "... and has a color, but no size and no material to change",
        (
            not {"Part width", "Material"} & set(controls(run["added"]))
            and {"Red", "Plain", "Part X", "Turn about Z", "Copy", "Delete"} <= set(controls(run["added"]))
        ),
        run["added"]["controls"],
    )
    check(
        "it can be moved and turned",
        all_close(now("placed").place[:2], [-60, 20]) and all_close(now("placed").turns, [0, 0, 40]),
        now("placed"),
    )
    check(
        "... copied, deleted and brought back",
        (
            of("copied") == of("undone") == ["SO-101", "SO-101-2", "SO-101-3"]
            and of("deleted") == ["SO-101", "SO-101-2"]
            and run["undone"]["parts"] == run["copied"]["parts"]
        ),
        run["undone"]["parts"],
    )
    check("... and dragged", now("dragged").place[:2] != now("deleted").place[:2], now("dragged").place)
    check(
        "the robot that follows the arm can be deleted too, and what then does is said",
        (
            of("arm_deleted") == ["SO-101-2"]
            and run["arm_deleted"]["status"].startswith("Deleted SO-101. The next one that you add follows the arm.")
        ),
        run["arm_deleted"]["status"],
    )
    check.equal("... and it is brought back", run["arm_undone"]["parts"], run["dragged"]["parts"])
    check(
        "... but dragged",
        now("arm_dragged", "SO-101").place[:2] != [0, 0] and now("arm_dragged", "table") == now("start", "table"),
        now("arm_dragged", "SO-101").place,
    )
    check(
        "... and turned",
        (
            all_close(now("arm_placed", "SO-101").place[:2], [12, 0])
            and all_close(now("arm_placed", "SO-101").turns, [0, 0, 90])
        ),
        now("arm_placed", "SO-101"),
    )
    check(
        "a copy of it stands still too",
        (
            [part.follows_arm for part in things(run["arm_copied"]).values() if part.shape == "so101"].count(True) == 1
            and len(of("arm_copied")) == 3
        ),
        run["arm_copied"]["parts"],
    )

    sliders = ["slide Shoulder pan 0.4", *WAIT_UNTIL_ARM_ARRIVES, "slide Elbow 0.4", *WAIT_UNTIL_ARM_ARRIVES]
    plain = simulate(folder, port, [*PICK_ARM, *sliders, "state posed", "quit"], STUDIO_STYLE)
    run = simulate(folder, port, [
        *set_table(width=120, depth=80), "click-on SO-101", *type_in("Turn about Z", "90"), *type_in("Part X", "15"),
        *add_from_toolbox("SO-101"), *type_in("Part X", "-35"), *type_in("Part Y", "0"), "click-on SO-101", "key 3",
        WAIT_FOR_CAMERA, "key 2", WAIT_FOR_CAMERA, "wait 0.5", "shot before", "wait 0.2", *sliders, "state posed",
        "shot after", "wait 0.2", "dragball 0 -60", "wait 0.3", WAIT_UNTIL_BALL_LET_GO, *WAIT_UNTIL_ARM_ARRIVES,
        "state ball_dragged",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(plain)
    check.ran_clean(run)
    x, y, z = numbers(plain["posed"], "ik_target")
    check(
        "the gripper of a robot that was moved and turned is there too",
        all_close(numbers(run["posed"], "ik_target"), [0.15 - y, x, z], 0.002),
        (numbers(run["posed"], "ik_target"), [0.15 - y, x, z]),
    )
    check(
        "... and follows the ball that is dragged",
        numbers(run["ball_dragged"], "ik_target")[2] > z + 0.01 and number(run["ball_dragged"], "ik_miss") < 0.002,
        (numbers(run["ball_dragged"], "ik_target"), run["ball_dragged"]["ik_miss"]),
    )
    check(
        "the sliders move the arm, and no part of the scene",
        (
            run["posed"]["parts"].split("|")[2] == run["ball_dragged"]["parts"].split("|")[2]
            and number(run["posed"], "arm_depth") <= 2e-4
        ),
        run["posed"]["parts"],
    )


def build_without_arm(check, root, port):
    folder = make_folder(root, "build-without-arm", {})
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        *DELETE_ARM, "state deleted",
        "click-on Undo", "state undone",
        "key delete", "state by_key",
        "click-on table", "click-on Delete", "wait 0.2", "state empty",
        "key cmd-z", "key cmd-z", "wait 0.2", "state back",
        *DELETE_ARM, *add_from_toolbox("SO-101"), "state again",
        *set_table(**LOW_LEGLESS_TABLE), *add_from_toolbox("SO-101"), "state second",
        *DELETE_ARM, "state one_still",
        "click-on SO-101-2", "click-on Copy", "state copied",
        *add_from_toolbox("SO-101"), "state follows_again",
        *PICK_ARM, "slide Shoulder pan 0.4", *WAIT_UNTIL_ARM_ARRIVES, "state moved",
        *DELETE_ARM, "state taken",
        *add_from_toolbox("SO-101"), "wait 0.2", "state elsewhere",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check_nothing_overlaps(check, run)
    start = run["start"]
    check(
        "Delete takes it away, and the table stays",
        list(things(run["deleted"])) == ["table"] and things(run["deleted"])["table"] == things(start)["table"],
        run["deleted"]["parts"],
    )
    check(
        "Undo brings it back as it was",
        run["undone"]["parts"] == start["parts"] and run["undone"]["picked"] == "SO-101",
        run["undone"]["parts"],
    )
    check("the Delete key does the same", list(things(run["by_key"])) == ["table"], run["by_key"]["parts"])
    check(
        "an empty floor is a scene",
        run["empty"]["parts"] == "" and run["empty"]["status_is_warning"] == "0",
        (run["empty"]["parts"], run["empty"]["status"]),
    )
    check.equal("... from which all comes back", run["back"]["parts"], start["parts"])
    again = things(run["again"])["SO-101"]
    check(
        "the next one from the Toolbox follows the arm, has its name and stands where it stood at the start",
        arms_that_follow(run["again"]) == ["SO-101"] and vars(again) == vars(things(start)["SO-101"]),
        again,
    )
    check(
        "... and one more stands still",
        arms_that_follow(run["second"]) == ["SO-101"] and "SO-101-2" in things(run["second"]),
        run["second"]["parts"],
    )
    check(
        "without the arm that one goes on standing still",
        "SO-101-2" in things(run["one_still"]) and arms_that_follow(run["one_still"]) == [],
        run["one_still"]["parts"],
    )
    check(
        "... and so does a copy of it",
        len(things(run["copied"])) == 3 and arms_that_follow(run["copied"]) == [],
        run["copied"]["parts"],
    )
    check(
        "... and the next one from the Toolbox follows",
        arms_that_follow(run["follows_again"]) == ["SO-101"],
        run["follows_again"]["parts"],
    )
    check(
        "the sliders move it",
        (
            abs(numbers(run["moved"], "chosen_pose")[PAN]) > 0.1
            and (run["moved"]["ik_shown"], run["moved"]["chosen_arm"]) == ("1", "SO-101")
        ),
        (run["moved"]["chosen_pose"], run["moved"]["ik_shown"]),
    )
    check(
        "... and not the others",
        {name: part for name, part in things(run["moved"]).items()} == things(run["follows_again"]),
        run["moved"]["parts"],
    )
    check(
        "the copy has taken its place",
        any(part.place[:2] == [0, 0] for part in things(run["taken"]).values()),
        run["taken"]["parts"],
    )
    check(
        "... so the next one stands somewhere else",
        (
            arms_that_follow(run["elsewhere"]) == ["SO-101"]
            and math.hypot(*things(run["elsewhere"])["SO-101"].place[:2]) > 5
        ),
        things(run["elsewhere"])["SO-101"],
    )

    run = simulate(folder, port, [
        "wait 0.3", *DELETE_ARM, "click-on table", "click-on Delete", *add_from_toolbox("SO-101"), "wait 0.2",
        "state on_floor",
        "click-on Delete", *ADD_BOX, FOCUS_PART_NAME, "wait 0.1", "type ^SO-101", "key enter",
        *add_from_toolbox("SO-101"), "state name_taken",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check_nothing_overlaps(check, run)
    check(
        "on an empty floor it stands in the same place, on the floor",
        (
            arms_that_follow(run["on_floor"]) == ["SO-101"]
            and things(run["on_floor"])["SO-101"].place == [0, 0, 0]
            and run["on_floor"]["picked_hangs"] == "0"
        ),
        run["on_floor"]["parts"],
    )
    check(
        "if its name is taken it gets a number",
        arms_that_follow(run["name_taken"]) == ["SO-101-2"] and "SO-101" in things(run["name_taken"]),
        run["name_taken"]["parts"],
    )


def pages_without_arm(check, root, port):
    says_so = lambda state: any(text.words.startswith(NO_ARM_MESSAGE[:30]) for text in menu_texts(state))
    for size in ((1280, 800), (900, 600)):
        what = f"{size[0]} x {size[1]}"
        (root / f"no-arm-{size[0]}").mkdir()
        with TemporaryDisk(root / f"no-arm-{size[0]}") as disk:
            folder = make_folder(disk.place, "no-arm", {"wave": wave_samples(8), "other": wave_samples(4)})
            run = simulate(folder, port, [
                "wait 0.3", "state start",
                *OPEN_REAL_ARM_SECTION, "state arm_there",
                *DELETE_ARM, "state home",
                "click-on View", "click-on Home", "click-on Add SO-101", "wait 0.1", "state added",
                *DELETE_ARM, "untick Physics", "click-on Play physics", "wait 0.2", "state pressed",
                "key space", "wait 0.2", "state pressed_space",
                "click-on wave", "wait 0.1", "state wave",
                "click-on Rename", "wait 0.1", "type ^my wave", "key enter", "wait 0.3", "state renamed",
                "click-on Delete recording", "wait 0.1", "state asked",
                "click-on Delete", "wait 0.3", "state deleted",
                "quit",
            ], STUDIO_STYLE + ["--size", *size])
            check.ran_clean(run)
            home = run["home"]
            check(
                f"{what}: with the arm nothing of this is said",
                (
                    not says_so(run["start"])
                    and "Add SO-101" not in controls(run["start"])
                    and set(REAL_ARM_LABELS.split("|")) <= set(controls(run["arm_there"]))
                ),
                run["start"]["controls"],
            )
            check(
                f"{what}: Home says that it is not there",
                says_so(home) and "Add SO-101" in controls(home),
                home["texts"],
            )
            check(
                f"{what}: ... shows no servos, and nothing that needs the real arm",
                (
                    not set((JOINT_LABELS + "|" + REAL_ARM_LABELS).split("|")) & set(controls(home))
                    and home["ik_shown"] == "0"
                ),
                home["controls"],
            )
            check(
                f"{what}: ... and has the list of recordings",
                {"wave", "other"} <= set(controls(home)),
                home["controls"],
            )
            check(
                f"{what}: one button adds it",
                (
                    arms_that_follow(run["added"]) == ["SO-101"]
                    and run["added"]["shown"] == "Home"
                    and not says_so(run["added"])
                    and "Shoulder pan" in controls(run["added"])
                ),
                run["added"]["controls"],
            )
            check.equal(f"{what}: ... which is said", run["added"]["toast"], "Added SO-101.")
            check(
                f"{what}: nothing plays a recording",
                all(
                    (run[name]["source"], run[name]["jobs_on"]) == ("None", "0")
                    for name in ("pressed", "pressed_space")
                ),
                [(run[name]["source"], run[name]["jobs_on"]) for name in ("pressed", "pressed_space")],
            )
            check(
                f"{what}: ... which Play and Space are told",
                all("no arm here has one" in run[name]["status"] for name in ("pressed", "pressed_space")),
                run["pressed_space"]["status"],
            )
            check(
                f"{what}: a recording can be looked at",
                run["wave"]["chosen"] == "wave" and says_so(run["wave"]) and menu_says(run["wave"], "1 arm    0:07"),
                run["wave"]["texts"],
            )
            check(
                f"{what}: it can be renamed",
                run["renamed"]["chosen"] == "my wave" and run["renamed"]["recordings"].count("my wave") == 1,
                (run["renamed"]["chosen"], run["renamed"]["recordings"]),
            )
            check(
                f"{what}: ... and deleted",
                (
                    run["asked"]["page"] == "ConfirmDelete"
                    and run.recordings() == ["other"]
                    and disk.in_trash() == ["my wave.txt"]
                ),
                (run["asked"]["page"], run.recordings(), disk.in_trash()),
            )
            for name in ("home", "wave", "renamed", "deleted"): check_tidy(check, f"{what}: {name}", run[name])

            run = simulate(folder, port, [
                "wait 0.3", *OPEN_REAL_ARM_SECTION, *TICK_REAL_ARM, "wait 0.1", "state ticked",
                *DELETE_ARM, "wait 0.1", "state without",
                "click-on Undo", "wait 0.1", "state back",
                "quit",
            ], STUDIO_STYLE + ["--size", *size])
            check.ran_clean(run)
            check.equal(
                f"{what}: with the arm goes the leave to move the real one, and does not come back by itself",
                [run[name]["with_real_arm"] for name in ("ticked", "without", "back")],
                ["1", "0", "0"],
            )

    folder = make_folder(root, "no-room", {})
    simulate(folder, port, [
        "wait 0.3", *add_from_toolbox("SO-101"), *DELETE_ARM, *save_as("one"), "wait 0.1", "quit",
    ], STUDIO_STYLE)
    scene = (folder / "scenes" / "one" / "scene.xml").read_text()
    still = re.search(r'<part name="SO-101-2".*?/>', scene, re.S).group(0)
    (folder / "scenes" / "six").mkdir()
    (folder / "scenes" / "six" / "scene.xml").write_text(
        scene.replace(
            still,
            "".join(
                re.sub(r' x="[^"]*"', f' x="{0.5 + n / 2}"', still.replace("SO-101-2", f"SO-101-{n + 2}"))
                for n in range(-3, 3)
            ),
        )
    )
    run = simulate(folder, port, [
        "wait 0.3", *open_world("six"), "wait 0.1", "state six_still",
        "click-on Add SO-101", "wait 0.1", "state refused",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "with six that stand still it cannot be added, and Home says why",
        (
            len(things(run["six_still"])) == 7
            and arms_that_follow(run["refused"]) == []
            and run["refused"]["status"] == "A world can have 6 robots at most."
        ),
        (run["refused"]["parts"], run["refused"]["status"]),
    )


def build_arm_in_use(check, root, port):
    uses = {
        **{
            f"about to be recorded ({how})": ArmUse(
                [*OPEN_REAL_ARM_SECTION, "click-on Record by hand"],
                "wait 0.1",
                "Cancel",
                "Press \"Cancel\" first.",
                (how,),
            )
            for how in ("button", "key", "undo")
        },
        "followed": ArmUse(
            [*OPEN_REAL_ARM_SECTION, "click-on Follow live arm"],
            "wait-for source Live 5",
            "Stop following",
            "Press \"Stop following\" first.",
        ),
        "recorded by hand": ArmUse(
            [*OPEN_REAL_ARM_SECTION, "click-on Record by hand"],
            "wait-for rec_live 1 10",
            "Stop and save (Space)",
            "Press \"Stop and save\" first.",
            ("key", "undo", "open"),
        ),
    }
    check_arm_stays_while_in_use(check, root, port, uses)


def arm_on_screen_may_go(check, root, port):
    folder = make_folder(root, "on-screen-may-go", {"wave": wave_samples(30)})
    begin = {
        "plays": [*PICK_ARM, *play_recording("wave"), "untick Physics", "click-on Play physics", "wait 0.8"],
        "sliders": [*PICK_ARM, "slide Elbow 0.2", "wait 0.4"],
        "rest": [*PICK_ARM, "slide Elbow 0.2", "wait 3", "click-on Back to rest", "wait 0.2"],
    }
    for name, steps in begin.items():
        run = simulate(folder, port, [
            "wait 0.3", *steps, "state used",
            *PICK_ARM, "key delete", "wait 0.2", "state gone",
            "click-on Undo", "wait 0.2", "state back",
            "quit",
        ], STUDIO_STYLE)
        check.ran_clean(run)
        check(
            f"{name}: the arm is at work on screen, and the real one is not",
            (
                (run["used"]["jobs_going"] == "1" or run["used"]["chosen_moving"] == "1")
                and run["used"]["motors_on"] == "0"
            ),
            (run["used"]["jobs_going"], run["used"]["chosen_moving"]),
        )
        check(
            f"{name}: it can be deleted at once, and nothing goes on without it",
            arms_that_follow(run["gone"]) == [] and (run["gone"]["jobs_on"], run["gone"]["source"]) == ("0", "None"),
            (run["gone"]["parts"], run["gone"]["jobs_on"], run["gone"]["status"]),
        )
        check(
            f"{name}: ... and one Undo brings it back",
            arms_that_follow(run["back"]) == ["SO-101"] and run["back"]["jobs"] == run["used"]["jobs"],
            (run["back"]["parts"], run["back"]["jobs"]),
        )
    run = simulate(folder, port, [
        "wait 0.3", *PICK_ARM, "click-on Record the world", "wait 0.6", "state used",
        "key delete", "wait 0.1", "state by_key",
        "click-on Undo", "wait 0.1", "state by_undo",
        "click-on Stop and save the world", "wait 0.6", *PICK_ARM, "key delete", "wait 0.1", "state gone",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for name in ("by_key", "by_undo"):
        check(
            f"recorded, {name}: it stays",
            run[name]["parts"] == run["used"]["parts"] and "Stop and save the world" in controls(run[name]),
            run[name]["parts"],
        )
    check.equal(
        "... and what to press is said",
        run["by_key"]["status"],
        "While a recording is made, the world cannot be changed. Press \"Stop and save\" first.",
    )
    check("... afterwards it can be deleted", arms_that_follow(run["gone"]) == [], run["gone"]["parts"])


class ArmUse(typing.NamedTuple):
    begin: list[str]
    until: str
    press_first: str
    message: str
    tried: tuple = ("button", "key", "undo", "open")


def check_arm_stays_while_in_use(check, root, port, uses: dict[str, ArmUse]):
    tries = {
        "button": ["click-on SO-101", "click-on Delete"],
        "key": ["click-on SO-101", "key delete"],
        "undo": ["click-on Undo"],
        "open": [
            *GO_TO_WORLD_PAGE, "wait 0.1", "click-on no arm", "click-on Open", "click-on Do not save", "wait 0.1",
            WAIT_FOR_FILES, "click-on Home",
        ],
    }
    for n, (use, (begin, until, press_first, message, tried)) in enumerate(uses.items()):
        folder = make_folder(root, f"in-use-{n}", {"wave": wave_samples(30)})
        is_recording = "recorded" in use
        steps = (
            {
                **tries,
                "open": [
                    *GO_TO_WORLD_PAGE, "wait 0.1", "click-on no arm", "click-on Open", "wait 0.1", "click-on Home",
                ],
            }
            if is_recording
            else tries
        )
        if "click-on wave" in begin: steps = {**steps, "undo": ["click-on Undo"] * 2}
        returns = use in ("driven", "played on")
        run = simulate(folder, port, [
            "wait 0.3", *DELETE_ARM, *save_as("no arm"), *add_from_toolbox("SO-101"), "state before",
            *begin, until, "state used",
            *(step for how in tried for step in (*steps[how], "wait 0.1", f"state {how}")), "state still_used",
            f"click-on {press_first}", "wait 0.1",
            *(
                ["click-on SO-101", "key delete", "wait 0.1", "state returning", "wait-for source None 40"]
                if returns
                else []
            ),
            "wait 0.2", *DELETE_ARM, "state deleted",
            "quit",
        ], STUDIO_STYLE, timeout=150)
        check.ran_clean(run)
        check(
            f"while it is {use}, Home has \"{press_first}\"",
            press_first in controls(run["used"]),
            run["used"]["controls"],
        )
        for how in tried:
            check.equal(f"{use}, {how}: it stays", run[how]["parts"], run["before"]["parts"])
            if how == "open" and is_recording:
                check(
                    f"{use}, {how}: ... and nothing is asked, as the recording belongs to this world",
                    "Do not save" not in controls(run[how]) and press_first in controls(run[how]),
                    run[how]["controls"],
                )
                continue
            check(
                f"{use}, {how}: ... and what to press is said",
                (
                    run[how]["status"] == f"SO-101 is in use, so it has to stay. {message}"
                    and run[how]["status_is_warning"] == "1"
                ),
                run[how]["status"],
            )
        same = [
            (run[name]["source"], run[name]["motors_on"], run[name]["countdown_left"] != "0")
            for name in ("used", "still_used")
        ]
        check(f"{use}: ... and nothing of its run is changed", same[0] == same[1], same)
        if returns:
            check(
                f"{use}: on its way back to rest it stays as well",
                (
                    arms_that_follow(run["returning"]) == ["SO-101"]
                    and run["returning"]["status"].endswith("It is going back to rest. Wait until it is there.")
                ),
                run["returning"]["status"],
            )
        check(f"{use}: afterwards it can be deleted", arms_that_follow(run["deleted"]) == [], run["deleted"]["parts"])


def view_without_arm(check, root, port):
    folder = make_folder(root, "view-without-arm", {})
    views = {"home": "key 1", "front": "key 2", "side": "key 3", "top": "key 4"}
    look = lambda when: [step for name, key in views.items() for step in (key, WAIT_FOR_CAMERA, f"state {name}_{when}")]
    why = "This world has no SO-101 to look from. Add one first."
    run = simulate(folder, port, [
        "wait 0.3", *look("at_start"), *DELETE_ARM, *look("gone_at_start"), "key cmd-z", "click-on SO-101",
        *type_in("Turn about Z", "90"), *type_in("Part X", "12"), *look("moved"), *DELETE_ARM, *look("gone"), "key 5",
        "wait 0.1", "state wrist_key",
        "click-on View", "wait 0.1", "state view",
        "click-on Wrist (5)", "wait 0.3", "state wrist_button",
        "shot wrist_button", "click-on Home", "key cmd-z", "key 1", WAIT_FOR_CAMERA, "state home",
        "drag 300 300 420 330", "wait 1.4", "key 5", "wait 0.2", "state on_wrist",
        "key delete", "state at_once",
        WAIT_FOR_CAMERA, "state glided",
        "key cmd-z", "wait 0.2", "state undone",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    camera = lambda name: [*numbers(run[name], "eye"), number(run[name], "heading_deg"), number(run[name], "pitch_deg")]
    for name in views:
        check(
            f"{name}: without the arm it is the same view",
            camera(f"{name}_gone_at_start") == camera(f"{name}_at_start"),
            (camera(f"{name}_at_start"), camera(f"{name}_gone_at_start")),
        )
        check(
            f"{name}: ... also after the arm had been moved",
            camera(f"{name}_gone") == camera(f"{name}_moved") != camera(f"{name}_at_start"),
            (camera(f"{name}_moved"), camera(f"{name}_gone")),
        )
    check(
        "the key for the wrist does nothing, and says why",
        (
            run["wrist_key"]["from_wrist"] == "0"
            and run["wrist_key"]["toast"] == why
            and camera("wrist_key") == camera("top_gone")
        ),
        (run["wrist_key"]["from_wrist"], run["wrist_key"]["toast"]),
    )
    check(
        "... and so does its button",
        run["wrist_button"]["from_wrist"] == "0" and run["wrist_button"]["toast"] == why,
        (run["wrist_button"]["from_wrist"], run["wrist_button"]["toast"]),
    )
    check(
        "the View page says it without being asked",
        why in " ".join(text.words for text in menu_texts(run["view"])),
        run["view"]["texts"],
    )
    check_tidy(check, "the View page", run["view"])
    check(
        "from the wrist, deleting the arm leads to the free view",
        run["on_wrist"]["from_wrist"] == "1" and run["at_once"]["from_wrist"] == "0",
        (run["on_wrist"]["from_wrist"], run["at_once"]["from_wrist"]),
    )
    check.equal("... which glides", run["at_once"]["gliding"], "1")
    check("... to Home", all_close(camera("glided"), camera("home"), 1e-6), (camera("glided"), camera("home")))
    check(
        "Undo brings the arm back, and leaves the camera there",
        (
            arms_that_follow(run["undone"]) == ["SO-101"]
            and run["undone"]["from_wrist"] == "0"
            and all_close(camera("undone"), camera("home"), 1e-6)
        ),
        camera("undone"),
    )


def build_saved_without_arm(check, root, port):
    folder = make_folder(root, "saved-without-arm", {})
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        *ADD_BOX, *add_from_toolbox("SO-101"), *DELETE_ARM, *save_as("no arm"), "state saved",
        *NEW_WORLD, "wait 0.1", "state new",
        *open_world("no arm"), "wait 0.2", "state opened",
        "click-on Undo", "state undone",
        *open_world("no arm"), "click-on table", "click-on Delete", "click-on SO-101-2", "click-on Delete",
        "click-on box-1", "click-on Delete", *save_as("empty"), "wait 0.1", "state emptied",
        *NEW_WORLD, *open_world("empty"), "wait 0.2", "state empty_opened",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    scene = (folder / "scenes" / "no arm" / "scene.xml").read_text()
    check(
        "it is saved without the arm",
        run["saved"]["scene_unsaved"] == "0" and 'follows_arm="true"' not in scene and scene.count("follows_arm") == 1,
        scene[-400:],
    )
    check.equal("a new scene begins with the arm and the table", run["new"]["parts"], run["start"]["parts"])
    check(
        "it opens as it was",
        run["opened"]["parts"] == run["saved"]["parts"] and run["opened"]["scene_unsaved"] == "0",
        run["opened"]["parts"],
    )
    check(
        "... with nobody that follows the arm",
        arms_that_follow(run["opened"]) == [] and "SO-101-2" in things(run["opened"]),
        run["opened"]["parts"],
    )
    check.equal("... and Undo brings back the arm that was there before", run["undone"]["parts"], run["new"]["parts"])
    check(
        "an empty floor is saved and opened as well",
        run["emptied"]["parts"] == run["empty_opened"]["parts"] == "" and run["empty_opened"]["scene"] == "empty",
        (run["empty_opened"]["scene"], run["empty_opened"]["parts"]),
    )

    two = folder / "scenes" / "two arms"
    two.mkdir()
    still = re.search(r'<part name="SO-101-2".*?/>', scene, re.S).group(0)
    follows = re.sub(r'follows_arm="false" joints="[^"]*"', 'follows_arm="true"', still)
    (two / "scene.xml").write_text(scene.replace(still, follows + follows.replace("SO-101-2", "SO-101-3")))
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        *open_world("two arms"), "wait 0.1", "state refused",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "one with two that follow the arm is not opened, and that is said",
        (
            run["refused"]["parts"] == run["start"]["parts"]
            and "more than one of its robots follows the arm" in run["refused"]["status"]
        ),
        run["refused"]["status"],
    )
