import math
import re
import sys

from camera import all_close, degrees
from menu_state import (
    added_parts, controls, difference, labels_in_section, largest_difference, number, numbers, stop_buttons,
    table_size_and_place, written_at,
)
from menu_steps import (
    ADD_BOX, ARM_LABELS, NEW_WORLD, OPEN_REAL_ARM_SECTION, PICK_ARM, SWITCH_MOTORS_ON, WAIT_FOR_ARM_SCRIPT,
    WAIT_FOR_ARM_SLIDERS, WAIT_FOR_FILES, WAIT_UNTIL_ARM_ARRIVES, WAIT_UNTIL_BALL_LET_GO, WAIT_UNTIL_REAL_ARM_ARRIVES,
    WAIT_UNTIL_REAL_ARM_RESTS, add_from_toolbox, labels_with_rail, open_world, play_on_real_arm, play_recording,
    save_as, set_table,
)
from simulator_run import (
    ELBOW, GRIPPER, LIFT, PAN, REST_POSE, ROLL, STUDIO_STYLE, WRIST, make_folder, rest_of_pretend_servos, simulate,
    wave_samples, write_recording,
)


def real_arm_is_off_at_first(check, root, port):
    folder = make_folder(root, "off-at-first", {"wave": wave_samples(8)})
    ticks = lambda state: (state["edit_real_arm"], state["with_real_arm"])
    ticked = simulate(folder, port, [
        *OPEN_REAL_ARM_SECTION, "tick Move the real arm", "wait 0.1", "state ticked",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(ticked)
    check.equal("the box can be ticked", ticks(ticked["ticked"]), ("1", "1"))
    run = simulate(folder, port, [
        "state start",
        *PICK_ARM, "wait 0.1", "slide Elbow 0.4", "wait 0.4", "state sliders",
        *play_recording("wave"), "click-on Play physics", "wait 0.5", "state button",
        "click-on Reset", "wait 0.1", "key space", "wait 0.5", "state space",
        "click-on Reset", "wait 0.1", "click-on Real arm", "wait 0.1", "untick Move the real arm",
        "untick Move the real arm", "state still_off",
        "tick Move the real arm", "tick Move the real arm", "state still_on",
        "untick Move the real arm", "state off_again",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal("at the next start it is off", ticks(run["start"]), ("0", "0"))
    for name in ("sliders", "button", "space"):
        check(
            f"{name}: on screen only, and nothing is asked",
            (
                (run[name]["source"], run[name]["motors_on"], run[name]["page"]) == ("None", "0", "Main")
                and "[arm]" not in run.out
            ),
            (run[name]["source"], run[name]["page"]),
        )
    check(
        "... though the arm on screen moves",
        (
            run["sliders"]["chosen_pose"] != run["start"]["chosen_pose"]
            and all(run[name]["jobs_going"] == "1" for name in ("button", "space"))
        ),
        [run[name]["jobs_going"] for name in ("button", "space")],
    )
    check.equal(
        "the steps tick and untick don't turn a box over that is so already",
        [run[name]["with_real_arm"] for name in ("still_off", "still_on", "off_again")],
        ["0", "1", "0"],
    )
    stuck = simulate(folder, port, [
        *PICK_ARM, *play_recording("wave"), "click-on Real arm", "click-on Play physics", "wait 0.5",
        "untick Move the real arm", "wait 0.1", "tick Move the real arm", "wait 0.1", "state stuck",
        "quit",
    ], STUDIO_STYLE)
    check(
        "... and fail if it cannot be changed",
        stuck.code == 3 and stuck.err.count("Move the real arm") == 1 and stuck["stuck"]["with_real_arm"] == "0",
        (stuck.code, stuck.err[-200:]),
    )


def pose_on_screen(check, root, port):
    folder = make_folder(root, "pose", {"wave": wave_samples(4)})
    run = simulate(folder, port, [
        "wait 0.3", "click-on SO-101", "wait 0.1", "state on",
        "slide Shoulder lift 0.9", "wait 0.25", "state refused_at_once",
        "wait 0.7", "state refused",
        "slide Elbow 0.25", *WAIT_UNTIL_ARM_ARRIVES, "state opened",
        "slide Shoulder lift 0.45", *WAIT_UNTIL_ARM_ARRIVES, "state lifted",
        "slide Elbow 1", "wait-for toast The arm is in its own way 10", "state folded_at_once",
        *WAIT_UNTIL_ARM_ARRIVES, "state folded",
        "slide Elbow 0.25", *WAIT_UNTIL_ARM_ARRIVES, "state reopened",
        "slide Shoulder pan 0.2", "slide Wrist flex 0.6", *WAIT_UNTIL_ARM_ARRIVES, "state panned",
        "dragball 50 -40", "wait 0.3", WAIT_UNTIL_BALL_LET_GO, *WAIT_UNTIL_ARM_ARRIVES, "state followed",
        "dragball 0 900", "wait 0.7", "state down_dragging",
        WAIT_UNTIL_BALL_LET_GO, *WAIT_UNTIL_ARM_ARRIVES, "state down",
        "dragball -1300 -1300", "wait 0.6", "state far_dragging",
        WAIT_UNTIL_BALL_LET_GO, *WAIT_UNTIL_ARM_ARRIVES, "state far_let_go",
        "click-on Back to rest", "wait 0.3", "state finishing",
        *WAIT_UNTIL_ARM_ARRIVES, "state done",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    on = run["on"]
    check(
        "the sliders are there as soon as the arm is picked, with no question",
        (on["source"], on["page"], on["motors_on"], on["have_ranges"]) == ("None", "Main", "0", "1"),
        (on["source"], on["page"], on["have_ranges"]),
    )
    check(
        "... and the real arm is not touched",
        (
            all(state["motors_on"] == "0" and state["with_real_arm"] == "0" for state in run.states.values())
            and "[arm]" not in run.out
        ),
        "",
    )
    check.equal(
        "the section has the six sliders, Grab, Back to rest and the view from the wrist",
        labels_in_section(on, "Move"),
        ARM_LABELS.split("|"),
    )
    check(
        "the arm on screen is at rest and the ball at its gripper",
        largest_difference(numbers(on, "led_pose"), REST_POSE) < 1e-4 and on["ik_shown"] == "1",
        on["led_pose"],
    )
    check(
        "the arm at rest is just clear of the table",
        -0.012 < number(on, "arm_depth") <= 0,
        f"{number(on, 'arm_depth') * 1000:.2f} mm",
    )
    check(
        "... and counts as clear of itself, whatever the model shows there",
        -0.01 < number(on, "self_depth") <= -0.0015,
        f"{number(on, 'self_depth') * 1000:.2f} mm",
    )

    refused = run["refused"]
    check.equal("its own gripper under the shoulder says no, over the view", run["refused_at_once"]["toast"], "The arm is in its own way")
    check(
        "the shoulder barely moves",
        degrees(abs(numbers(refused, "led_pose")[LIFT] - REST_POSE[LIFT])) < 3,
        degrees(numbers(refused, "led_pose")[LIFT] - REST_POSE[LIFT]),
    )
    check(
        "its slider goes back to where the joint is",
        abs(numbers(refused, "slider_goal")[LIFT] - numbers(refused, "led_pose")[LIFT]) < 1e-9,
        (refused["slider_goal"], refused["led_pose"]),
    )
    low, high = numbers(on, "slider_low"), numbers(on, "slider_high")
    check.near(
        "with the elbow opened first",
        numbers(run["opened"], "led_pose")[ELBOW],
        low[ELBOW] + 0.25 * (high[ELBOW] - low[ELBOW]),
        1e-6,
    )
    check.near(
        "... the shoulder is free to lift",
        numbers(run["lifted"], "led_pose")[LIFT],
        low[LIFT] + 0.45 * (high[LIFT] - low[LIFT]),
        1e-6,
    )
    folded = run["folded"]
    check.equal(
        "the arm says no to going into itself, over the view",
        run["folded_at_once"]["toast"],
        "The arm is in its own way",
    )
    check(
        "the elbow stops part of the way, short of where its slider was put",
        math.radians(40) < numbers(folded, "led_pose")[ELBOW] < high[ELBOW] - math.radians(10),
        degrees(numbers(folded, "led_pose")[ELBOW]),
    )
    check(
        "... with the gripper up against the base and not in it",
        -0.004 < number(folded, "self_depth") <= -0.001,
        f"{number(folded, 'self_depth') * 1000:.2f} mm",
    )
    check(
        "its slider goes back to where the joint is",
        abs(numbers(folded, "slider_goal")[ELBOW] - numbers(folded, "led_pose")[ELBOW]) < 1e-9,
        (folded["slider_goal"], folded["led_pose"]),
    )
    check(
        "only the elbow moved",
        all(
            abs(numbers(folded, "led_pose")[k] - numbers(run["lifted"], "led_pose")[k]) < 1e-9
            for k in (PAN, LIFT, WRIST, ROLL, GRIPPER)
        ),
        folded["led_pose"],
    )
    check.near(
        "... and it opens again freely",
        numbers(run["reopened"], "led_pose")[ELBOW],
        low[ELBOW] + 0.25 * (high[ELBOW] - low[ELBOW]),
        1e-6,
    )
    panned = numbers(run["panned"], "led_pose")
    check.near("the shoulder pan follows its slider", panned[PAN], low[PAN] + 0.2 * (high[PAN] - low[PAN]), 1e-6)
    check.near("... and the wrist its own", panned[WRIST], low[WRIST] + 0.6 * (high[WRIST] - low[WRIST]), 1e-6)

    followed = run["followed"]
    check(
        "the gripper follows a ball dragged a little way",
        number(followed, "ik_miss") == 0 and followed["slider_goal"] != run["panned"]["slider_goal"],
        followed["slider_goal"],
    )
    check(
        "... the arm on screen arriving at the solver's pose",
        largest_difference(numbers(followed, "led_pose"), numbers(followed, "slider_goal")) < 1e-6,
        "",
    )
    down = run["down"]
    check(
        "dragged far below the table, the ball stops on it",
        numbers(run["down_dragging"], "ik_target")[2] < 0.03,
        run["down_dragging"]["ik_target"],
    )
    check(
        "... and the arm stops at the table instead of going through",
        number(down, "arm_depth") <= 2e-4,
        f"{number(down, 'arm_depth') * 1000:.2f} mm",
    )
    far = run["far_dragging"]
    check(
        "dragged far out of reach, the ball is held and the gripper is short of it",
        far["ik_grabbed"] == "1" and number(far, "ik_miss") > 0.05,
        f"{number(far, 'ik_miss') * 100:.1f} cm short",
    )
    let_go = run["far_let_go"]
    check(
        "let go there, the ball goes back to the gripper",
        (let_go["ik_grabbed"], number(let_go, "ik_miss")) == ("0", 0.0),
        (let_go["ik_grabbed"], let_go["ik_miss"]),
    )
    check(
        "every joint stayed inside its slider's range throughout",
        all(
            l - 1e-9 <= v <= h + 1e-9
            for name in run.states
            for v, l, h in zip(numbers(run[name], "led_pose"), low, high)
        ),
        "",
    )
    for name in (
        "refused", "opened", "lifted", "folded_at_once", "folded", "reopened", "panned", "followed", "down_dragging",
        "down", "far_dragging", "far_let_go",
    ):
        check(
            f"{name}: the arm on screen is not in the table",
            number(run[name], "arm_depth") <= 2e-4,
            f"{number(run[name], 'arm_depth') * 1000:.2f} mm",
        )
        check(
            f"{name}: ... nor in itself",
            number(run[name], "self_depth") <= 0,
            f"{number(run[name], 'self_depth') * 1000:.2f} mm",
        )
    check.equal("Back to rest sends it there", run["finishing"]["chosen_moving"], "1")
    done = run["done"]
    check(
        "... where it arrives",
        done["chosen_moving"] == "0" and largest_difference(numbers(done, "led_pose"), REST_POSE) < 1e-3,
        (done["chosen_moving"], done["led_pose"]),
    )
    check.equal("nothing was recorded", run.recordings(), ["wave"])


def drive_the_arm(check, root, port):
    folder = make_folder(root, "drive", {"wave": wave_samples(4)})
    run = simulate(folder, port, [
        *OPEN_REAL_ARM_SECTION, "tick Move the real arm", "wait 0.1", "state ticked",
        "slide Elbow 0.3", "wait 0.1", "state asks",
        "key esc", "state escaped",
        "slide Elbow 0.3", "wait 0.1", "key enter", "key space", "state keys_do_not_answer",
        "click-on Cancel", "state cancelled",
        "dragball -40 -110", "wait 1.6", "state asks_for_ball",
        "click-on Cancel", "wait 0.1", "state ball_cancelled",
        "slide Elbow 0.3", "wait 0.1", "click-on Switch the motors on", WAIT_FOR_ARM_SLIDERS,
        "wait-for supply_now 4.6 20", "state on",
        "slide Elbow 0.3", "wait 1.0", "state moving",
        *WAIT_UNTIL_REAL_ARM_ARRIVES, "state there",
        "dragball -40 -110", "wait 1.6", *WAIT_UNTIL_REAL_ARM_ARRIVES, "state dragged",
        "click-on Stop: back to rest", "wait 0.3", "state asked",
        *WAIT_UNTIL_REAL_ARM_RESTS, "state done",
        "quit",
    ], STUDIO_STYLE, timeout=150)
    check.ran_clean(run)
    asks = run["asks"]
    check.equal("ticked, the first touch of a slider asks", (asks["page"], asks["source"]), ("ConfirmEdit", "None"))
    check.equal(
        "... and so does that of the ball",
        (run["asks_for_ball"]["page"], run["asks_for_ball"]["source"]),
        ("ConfirmEdit", "None"),
    )
    check(
        "... with a warning in amber that the motors come on",
        asks["status"].startswith("This switches the real arm's motors on") and asks["status_is_warning"] == "1",
        asks["status"],
    )
    check.equal("... and two answers", asks["controls"], labels_with_rail("Cancel|Switch the motors on"))
    check(
        "Esc says no, and does not quit",
        (run["escaped"]["page"], run["escaped"]["source"]) == ("Main", "None"),
        run["escaped"]["page"],
    )
    check.equal(
        "Enter and Space do not say yes: only the click does",
        (run["keys_do_not_answer"]["page"], run["keys_do_not_answer"]["source"]),
        ("ConfirmEdit", "None"),
    )
    check(
        "Cancel says no",
        (run["cancelled"]["page"], run["cancelled"]["source"]) == ("Main", "None"),
        run["cancelled"]["page"],
    )
    before = ("ticked", "asks", "escaped", "keys_do_not_answer", "cancelled", "asks_for_ball", "ball_cancelled")
    check(
        "until then neither arm has moved, nor its sliders",
        (
            len({run[name][key] for name in before for key in ("chosen_pose",)}) == 1
            and len({run[name]["slider_goal"] for name in before}) == 1
            and all(run[name]["motors_on"] == "0" for name in before)
        ),
        [run[name]["chosen_pose"] for name in before],
    )
    on = run["on"]
    check.equal("the click switches the motors on", (on["source"], on["motors_on"]), ("Edit", "1"))
    check(
        "... and the arm begins from where it stands",
        (
            largest_difference(numbers(on, "last_sample"), rest_of_pretend_servos()) < math.radians(1.5)
            and largest_difference(numbers(on, "slider_goal"), numbers(on, "last_sample")) < math.radians(1.5)
        ),
        (on["last_sample"], on["slider_goal"]),
    )
    check(
        "it is said that the arm follows them",
        on["status"] == "The real arm follows the sliders." and on["following"] == "Real arm moves",
        (on["status"], on["following"]),
    )
    check(
        "the supply voltage is shown, now and at its lowest",
        number(on, "supply_now") == 4.6 and number(on, "supply_lowest") == 4.6,
        (on["supply_now"], on["supply_lowest"]),
    )
    check(
        "the page has the sliders and, before all else, the way to stop the arm",
        (
            controls(on)[0] == "Stop: back to rest"
            and labels_in_section(on, "Move") == ARM_LABELS.split("|")
            and stop_buttons(on) == ["Stop: back to rest"]
        ),
        on["controls"],
    )
    check("the ball is at the gripper", on["ik_shown"] == "1" and number(on, "ik_miss") == 0, on["ik_shown"])
    check(
        "what the script says is also printed for the terminal",
        "[arm] Motors on. The arm follows the sliders." in run.out,
        "",
    )
    check("... but not the twice-a-second voltage", "[arm] SUPPLY" not in run.out, "")
    low, high = numbers(on, "slider_low"), numbers(on, "slider_high")
    wanted = low[ELBOW] + 0.3 * (high[ELBOW] - low[ELBOW])
    moving, there = run["moving"], run["there"]
    gone = degrees(abs(numbers(moving, "last_sample")[ELBOW] - numbers(on, "last_sample")[ELBOW]))
    took = written_at(folder, "moving") - written_at(folder, "on")
    check(
        "a slider drives the arm's joint at no more than 40 degrees a second",
        15 < gone < 40 * took + 3,
        f"{gone:.1f} degrees in {took:.2f} s",
    )
    check.near("... to where the slider says", numbers(there, "last_sample")[ELBOW], wanted, math.radians(1.5))
    dragged = run["dragged"]
    turned = [degrees(abs(a - b)) for a, b in zip(numbers(dragged, "slider_goal"), numbers(there, "slider_goal"))]
    check(
        "dragging the ball changes the sliders",
        sum(1 for k in (PAN, LIFT, ELBOW, WRIST) if turned[k] > 1) >= 2,
        [round(v) for v in turned],
    )
    check(
        "... and the arm goes to the pose they show",
        largest_difference(numbers(dragged, "last_sample")[:4], numbers(dragged, "slider_goal")[:4]) < math.radians(2),
        (dragged["last_sample"], dragged["slider_goal"]),
    )
    check("... so the gripper ends on the ball", number(dragged, "ik_miss") == 0, dragged["ik_miss"])
    asked = run["asked"]
    check(
        "Stop asks the script to take the arm back to rest",
        (
            (asked["asked_to_finish"], asked["status"]) == ("1", "Going back to rest...")
            and "Stop: back to rest" not in controls(asked)
        ),
        (asked["asked_to_finish"], asked["status"], asked["controls"]),
    )
    check.equal("the ball is put away while it does", asked["ik_shown"], "0")
    done = run["done"]
    check(
        "it ends with the arm at rest and the motors off, said plainly",
        (
            done["source"] == "None"
            and done["status"].startswith(
                "The arm is back at rest and its motors are off. Supply voltage: 4.9 V before starting, 4.6 V at "
                "its lowest"
            )
        ),
        done["status"],
    )
    check.equal("... and not as a warning", done["status_is_warning"], "0")
    check(
        "the arm on screen is where rest is",
        largest_difference(numbers(done, "last_sample"), rest_of_pretend_servos()) < math.radians(1),
        done["last_sample"],
    )
    check(
        "the script finished cleanly",
        "[arm] Back at rest." in run.out and "[arm] finished with exit code 0" in run.out,
        run.out[-400:],
    )


def close_while_driving(check, root, port):
    folder = make_folder(root, "close", {"wave": wave_samples(4)})
    run = simulate(folder, port, [
        *SWITCH_MOTORS_ON, "slide Elbow 0.5", *WAIT_UNTIL_REAL_ARM_ARRIVES, "state away",
        "close", "wait 0.5", "state closing",
    ], STUDIO_STYLE, timeout=60)
    check.ran_clean(run)
    check(
        "the arm had been moved away from rest",
        degrees(abs(numbers(run["away"], "last_sample")[ELBOW] - rest_of_pretend_servos()[ELBOW])) > 40,
        run["away"]["last_sample"],
    )
    closing = run["closing"]
    check(
        "the window stays open while the arm goes back",
        closing["source"] == "Edit" and closing["asked_to_finish"] == "1",
        (closing["source"], closing["asked_to_finish"]),
    )
    check.equal(
        "... saying what it is doing",
        closing["status"],
        "Going back to rest, then quitting. Close the window again to quit now.",
    )
    check(
        "the arm got back to rest before the simulator quit",
        "[arm] Back at rest." in run.out and "[arm] finished with exit code 0" in run.out,
        run.out[-400:],
    )
    check("then it quit by itself", run.code == 0 and run.seconds < 40, f"exit {run.code} after {run.seconds:.0f} s")


def play_on_the_arm(check, root, port):
    folder = make_folder(root, "arm_stop", {"wave": wave_samples(8)})
    run = simulate(folder, port, [
        *OPEN_REAL_ARM_SECTION, "tick Move the real arm", *play_recording("wave"), "key space", "state asks",
        "key space", "key enter", "state still_asks",
        "click-on Cancel", "state cancelled",
        "click-on Play physics", "key esc", "state escaped",
        "click-on Play physics", "click-on Switch the motors on and play",
        "wait-for supply_now 4.6 20", "wait 1.5", "state playing",
        "wait-for supply_lowest 4.1 20", "wait-for supply_now 4.6 20", "state after_dip",
        "key space", "wait 0.4", "state stopping",
        *WAIT_UNTIL_REAL_ARM_RESTS, "state stopped",
        "quit",
    ], STUDIO_STYLE, timeout=150)
    check.ran_clean(run)
    asks = run["asks"]
    check.equal(
        "Space, with the real arm ticked and a recording given to it, asks first",
        (asks["page"], asks["source"]),
        ("ConfirmArmPlayback", "None"),
    )
    check(
        "... with the warning in amber",
        asks["status"].startswith("This switches the real arm's motors on") and asks["status_is_warning"] == "1",
        asks["status"],
    )
    check.equal("... and two answers", asks["controls"], labels_with_rail("Cancel|Switch the motors on and play"))
    check(
        "Space and Enter do not say yes",
        (run["still_asks"]["page"], run["still_asks"]["source"]) == ("ConfirmArmPlayback", "None"),
        run["still_asks"]["page"],
    )
    check(
        "Cancel goes back to the arm",
        (
            run["cancelled"]["page"],
            run["cancelled"]["source"],
            run["cancelled"]["picked"],
        ) == ("Main", "None", "SO-101"),
        run["cancelled"]["page"],
    )
    check(
        "Esc does too",
        (run["escaped"]["page"], run["escaped"]["source"]) == ("Main", "None"),
        run["escaped"]["page"],
    )
    playing = run["playing"]
    check(
        "the click plays it on the arm",
        (playing["source"], playing["motors_on"], playing["following"]) == (
            "ArmPlayback",
            "1",
            "Playing wave on the arm",
        ),
        (playing["source"], playing["following"]),
    )
    check.equal("... and on screen nothing else plays", (playing["jobs_on"], playing["physics"]), ("0", "off"))
    check(
        "the only thing to start or stop is Stop",
        controls(playing)[0] == "Stop: back to rest" and stop_buttons(playing) == ["Stop: back to rest"],
        playing["controls"],
    )
    check.near("the script says how long the recording is", number(playing, "play_total"), 7.99, 0.02)
    ago = difference(run["escaped"], playing) - 0.05
    check(
        "... and how far through it is",
        0.8 < number(playing, "play_at") < ago - 0.15,
        f"at {playing['play_at']} s, {ago:.2f} s after the click",
    )
    check("the supply voltage is shown", number(playing, "supply_now") == 4.6, playing["supply_now"])
    check(
        "the screen shows the arm moving",
        largest_difference(numbers(playing, "last_sample"), rest_of_pretend_servos()) > 0.05,
        playing["last_sample"],
    )
    check.equal("no ball is shown while a recording plays", playing["ik_shown"], "0")
    dip = run["after_dip"]
    check(
        "a dip in the supply is caught as the lowest reading",
        number(dip, "supply_lowest") == 4.1,
        dip["supply_lowest"],
    )
    check("... and the reading recovers", number(dip, "supply_now") == 4.6, dip["supply_now"])
    stopping = run["stopping"]
    check(
        "Space sends the arm back to rest",
        stopping["asked_to_finish"] == "1" and "Stop: back to rest" not in controls(stopping),
        (stopping["asked_to_finish"], stopping["controls"]),
    )
    stopped = run["stopped"]
    check(
        "it ends saying it stopped early, with the arm at rest and the motors off",
        (
            stopped["source"] == "None"
            and stopped["status"].startswith(
                "Stopped early. The arm is back at rest and its motors are off. Supply voltage: 4.9 V before "
                "starting, 4.1 V"
            )
        ),
        stopped["status"],
    )
    check.equal("... which is not a warning", stopped["status_is_warning"], "0")
    check(
        "the arm on screen is at rest",
        largest_difference(numbers(stopped, "last_sample"), rest_of_pretend_servos()) < math.radians(1),
        stopped["last_sample"],
    )
    check(
        "the script went back to rest",
        "[arm] Stopping early." in run.out and "[arm] Back at rest." in run.out,
        run.out[-500:],
    )


def play_on_the_arm_to_the_end(check, root, port):
    folder = make_folder(root, "arm_whole", {"wave": wave_samples(5)})
    run = simulate(folder, port, [
        *play_on_real_arm(), "wait-for play_total 4.99 20", "state playing", *WAIT_UNTIL_REAL_ARM_RESTS, "state played",
        *play_on_real_arm(again=True), "wait-for play_total 4.99 20", "wait 0.5", "click-on Stop: back to rest",
        *WAIT_UNTIL_REAL_ARM_RESTS, "state stopped",
        "quit",
    ], STUDIO_STYLE, timeout=150)
    check.ran_clean(run)
    check.near("it plays", number(run["playing"], "play_total"), 4.99, 0.02)
    played = run["played"]
    check(
        "it ends by itself, saying it played and that the arm is at rest with its motors off",
        (
            played["source"] == "None"
            and played["status"].startswith(
                "Played wave. The arm is back at rest and its motors are off. Supply voltage:"
            )
        ),
        played["status"],
    )
    check.equal("... which is not a warning", played["status_is_warning"], "0")
    check(
        "the arm is still picked, and there is Play again",
        (played["page"], played["picked"]) == ("Main", "SO-101") and "Play physics" in controls(played),
        played["controls"],
    )
    check("the script finished cleanly", "[arm] finished with exit code 0" in run.out, run.out[-300:])
    check(
        "the Stop button stops it early, back at rest",
        run["stopped"]["status"].startswith("Stopped early. The arm is back at rest and its motors are off."),
        run["stopped"]["status"],
    )


def stop_before_play_on_arm_has_loaded(check, root, port):
    folder = make_folder(root, "arm_slow_to_load", {"wave": wave_samples(5)})
    script = folder / "streamer" / "play_on_arm.py"
    script.write_text(script.read_text().replace("\n", "\nimport time; time.sleep(60)\n", 1))
    run = simulate(folder, port, [
        *play_on_real_arm()[:-1], "wait-for source ArmPlayback 10", "wait 0.5", "state loading", "click-on Stop: back to rest", "wait-for source None 20", "state stopped", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal("it is still loading", (run["loading"]["source"], run["loading"]["arm_script_sends"], run["loading"]["play_total"]), ("ArmPlayback", "0", "0"))
    stopped = run["stopped"]
    check("Stop ends it at once, and it says that the arm was not moved", stopped["status"].startswith("Stopped before the motors went on. The arm was not moved."), stopped["status"])
    check.equal("... which is not a warning", stopped["status_is_warning"], "0")


def live_arm(check, root, port):
    folder = make_folder(root, "live", {"wave": wave_samples(4)})
    run = simulate(folder, port, [
        *OPEN_REAL_ARM_SECTION, "click-on Follow live arm", "wait 0.1", "state connecting",
        WAIT_FOR_ARM_SCRIPT, "wait 2.4", "state live",
        "wait 1.0", "state live_on",
        "click-on World", "wait 0.1", "state live_on_world",
        "click-on Home", "click-on Stop following", "wait 0.3", "state stopped",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal("Live arm starts at once", run["connecting"]["source"], "Live")
    live = run["live"]
    check(
        "samples arrive at about 120 a second",
        95 < number(live, "samples_per_second") < 130,
        live["samples_per_second"],
    )
    said = re.fullmatch(r"Live: following the real arm, (\d+) samples a second\.", live["pinned"])
    check(
        "the message box says so",
        said is not None and abs(int(said[1]) - number(live, "samples_per_second")) < 8,
        (live["pinned"], live["samples_per_second"]),
    )
    check.equal("the chip says Live arm", live["following"], "Live arm")
    check(
        "none are lost",
        live["samples_lost"] == "0" and live["samples_malformed"] == "0",
        (live["samples_lost"], live["samples_malformed"]),
    )
    check(
        "a sample is a few milliseconds old when it is drawn",
        0 <= number(live, "latency_ms") < 40,
        live["latency_ms"],
    )
    check("the page offers to stop following", "Stop following" in controls(live), live["controls"])
    elsewhere = run["live_on_world"]
    check(
        "... and so does every other page, with what the arm does",
        "Stop following" in controls(elsewhere) and elsewhere["pinned"].startswith("Live: following the real arm, 1"),
        (elsewhere["pinned"], elsewhere["controls"]),
    )
    check(
        "the arm on screen moves with the arm",
        numbers(live, "last_sample")[ELBOW] != numbers(run["live_on"], "last_sample")[ELBOW],
        live["last_sample"],
    )
    check(
        "... and shows what the servos say",
        abs(numbers(live, "last_sample")[GRIPPER] - 0.5) < 1e-6,
        live["last_sample"],
    )
    check.equal("Stop stops it", run["stopped"]["source"], "None")

    broken = make_folder(root, "live_no_arm", {"wave": wave_samples(4)})
    script = broken / "streamer" / "stream_angles.py"
    script.write_text(
        f"#!{sys.executable}\n"
        "import sys\n"
        "sys.exit(\"No USB serial port found. Is the arm's controller board plugged in?\")\n"
    )
    run = simulate(broken, port, [
        *OPEN_REAL_ARM_SECTION, "click-on Follow live arm", "wait-for source None 20", "state failed",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    failed = run["failed"]
    check(
        "with no arm, Live arm stops and gives the script's reason, in amber",
        (failed["source"], failed["status"], failed["status_is_warning"]) == (
            "None",
            "Live stopped: No USB serial port found. Is the arm's controller board plugged in?",
            "1",
        ),
        (failed["source"], failed["status"]),
    )
    run = simulate(broken, port, ["wait-for source None 20", "state play_failed", "quit"], STUDIO_STYLE + ["--play", "wave"])
    check.ran_clean(run)
    check(
        "a playback that fails gives its reason too",
        (
            run["play_failed"]["status"].startswith("Could not play wave: No USB serial port found")
            and run["play_failed"]["status_is_warning"] == "1"
        ),
        run["play_failed"]["status"],
    )

    script.unlink()
    run = simulate(broken, port, [
        *OPEN_REAL_ARM_SECTION, "click-on Follow live arm", "wait-for source None 20", "state missing",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "a script that is not there is reported, in amber, and nothing runs",
        run["missing"]["source"] == "None" and run["missing"]["status_is_warning"] == "1",
        run["missing"]["status"],
    )


def build_with_motors(check, root, port):
    folder = make_folder(root, "build-motors", {"wave": wave_samples(20)})
    table = lambda name: table_size_and_place(run[name])
    run = simulate(folder, port, [
        *play_on_real_arm(), "wait 2.5", "state playing",
        "click-on table", "click-on Part width", "type ^70", "dragpart table 60 0", "wait 1.6", "click-on Delete",
        "click-on SO-101", "click-on Part X", "type ^5", "dragpart SO-101 60 0", "wait 1.6", "state refused",
        *ADD_BOX, "state added",
        *NEW_WORLD, "state other_scene",
        "click-on Stop: back to rest", *WAIT_UNTIL_REAL_ARM_RESTS, "state stopped",
        *set_table(width=70), "state free_again",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "with the motors on the way to stop the arm is on Home too",
        run["playing"]["motors_on"] == "1" and "Stop: back to rest" in controls(run["playing"]),
        run["playing"]["controls"],
    )
    check.equal("... and the table and the arm stay as they are", run["refused"]["parts"], run["playing"]["parts"])
    check.equal(
        "... which is said",
        run["refused"]["status"],
        "The tables and the robot stay as they are while the arm is at work.",
    )
    check("... while parts can be added", "box-1" in added_parts(run["added"]), run["added"]["parts"])
    check(
        "... but no other scene is opened or begun",
        run["other_scene"]["parts"] == run["added"]["parts"] and "Do not save" not in controls(run["other_scene"]),
        run["other_scene"]["controls"],
    )
    check(
        "the Stop button stops it early",
        run["stopped"]["status"].startswith("Stopped early. The arm is back at rest"),
        run["stopped"]["status"],
    )
    check(
        "afterwards it can be changed again",
        run["stopped"]["motors_on"] == "0" and all_close(table("free_again")[:1], [70]),
        table("free_again"),
    )


def leaving_with_motors(check, root, port):
    folder = make_folder(root, "leaving-motors", {"wave": wave_samples(20)})
    first = [*play_on_real_arm(), "wait 1.5"]
    again = [
        *PICK_ARM, "tick Move the real arm", *play_recording("wave"), "key cmd-s", "wait 0.1", WAIT_FOR_FILES,
        "click-on Play physics", "click-on Switch the motors on and play", WAIT_FOR_ARM_SCRIPT, "wait 1.5",
    ]
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, *save_as("one"), *add_from_toolbox("Ball"), *save_as("two"), *ADD_BOX, *first,
        "click-on World", "wait 0.1", "click-on one", "state list",
        "click-on Open", "wait 0.2", "state pressed",
        "key esc", "wait 0.1", "state escaped",
        "wait-for motors_on 0 30", "wait 0.1", "click-on Open", "wait 0.1", "state asked",
        "click-on Do not save", "wait 0.1", WAIT_FOR_FILES, "state opened",
        *again, "click-on World", "wait 0.1", "click-on two", "click-on Open", "wait 0.3", "state all_saved",
        "click-on Home", "wait 0.1", "state back",
        "click-on Stop: back to rest", "wait-for motors_on 0 30", "wait 0.1", *open_world("two"), "state opened_two",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    can_be_stopped = lambda name: (
        run[name]["motors_on"],
        run[name]["asked_to_finish"],
    ) == ("1", "0") and "Stop: back to rest" in controls(run[name])
    check(
        "the list of scenes is up while the arm plays",
        can_be_stopped("list") and "one" in controls(run["list"]),
        run["list"]["controls"],
    )
    check(
        "a click on a scene asks nothing then, and the button that stops the arm stays",
        can_be_stopped("pressed") and "Do not save" not in controls(run["pressed"]),
        run["pressed"]["controls"],
    )
    check(
        "... and nothing is opened",
        (run["pressed"]["scene"], run["pressed"]["parts"]) == ("two", run["list"]["parts"]),
        run["pressed"]["scene"],
    )
    check.equal("... and Esc sends the arm to rest", run["escaped"]["asked_to_finish"], "1")
    check(
        "with the arm at rest the same click asks",
        "Do not save" in controls(run["asked"]) and "open one?" in run["asked"]["status"],
        run["asked"]["status"],
    )
    check(
        "... and opens the scene",
        run["opened"]["scene"] == "one" and list(added_parts(run["opened"])) == ["box-1"],
        (run["opened"]["scene"], run["opened"]["parts"]),
    )
    check(
        "a scene that is all saved is not swapped either while the arm plays",
        (
            can_be_stopped("all_saved")
            and (run["all_saved"]["scene"], run["all_saved"]["parts"]) == ("one", run["opened"]["parts"])
        ),
        run["all_saved"]["scene"],
    )
    check(
        "... but one can go back from the list",
        can_be_stopped("back") and "+ Box" in controls(run["back"]),
        run["back"]["controls"],
    )
    check.equal("... and with the arm at rest it is", run["opened_two"]["scene"], "two")

    write_recording(folder / "streamer" / "recordings" / "wave.txt", wave_samples(20))
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, *play_on_real_arm(), "wait 3", "close", "wait 0.1", "close", "wait 0.1", "state asked",
        "click-on Quit without saving", "wait 5", "state still_there",
    ], STUDIO_STYLE)
    asked = run["asked"]
    check(
        "closing the window twice asks about the scene, but by then the arm was told to go to rest",
        (asked["motors_on"], asked["asked_to_finish"]) == ("1", "1") and "Quit without saving" in controls(asked),
        (asked["asked_to_finish"], asked["controls"]),
    )
    check(
        "... and it can still be quit at once",
        run.code == 0 and "still_there" not in run.states,
        (run.code, list(run.states)),
    )
