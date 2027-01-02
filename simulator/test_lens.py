#!/usr/bin/env python3

import itertools
import pathlib
import random
import re
import sys

import numpy as np

import check_fk
from camera import FIELD_OF_VIEW_DEGREES, Eye, link_poses
from menu_state import menu_texts, number, numbers
from menu_steps import NEW_WORLD, PICK_ARM, WAIT_FOR_CAMERA, open_world
from menu_tests_view import ball_in_view
from pictures import png_pixels, png_size
from scene_files import TABLE_TOP_METRES, TABLE_XML, open_and_wait, places, write_scene
from simulator_run import STUDIO_STYLE, chosen_scenarios, make_folder, run_in_turns, simulate
from test_play_arm import ON_SCREEN_ONLY
from test_play_loose import FOLDED_JOINTS, base_pose, lean_degrees_of, link_in_room, robot_xml

SMALL = ["--size", 800, 500]
WAIT_UNTIL_TRACED = "wait-for traced done 60"
WAIT_UNTIL_SAVED = "wait-for pictures_being_drawn 0 90"
OPEN_SETTINGS = ["click-on Settings", "wait 0.1"]
FEW_SAMPLES, MANY_SAMPLES = ["--trace-samples", 24], ["--trace-samples", 1500]
POSES = {"low": "pose 0 23.5 10 63.2 0 0.5", "aside": "pose 45 -20 30 40 30 0.2", "back": "pose -40 -60 60 50 -40 0.8"}
TIP, GRIPPER = "gripper_frame_link", "gripper_link"
SAVED = re.compile(r"^Saved (\S+?\.png)(?: with f/(\d), in focus at ([\d.]+) m, drawn in ([\d.]+) s)?$", re.MULTILINE)


def pixels_of(path: pathlib.Path) -> np.ndarray:
    wide, high, rows = png_pixels(path)
    return np.frombuffer(b"".join(rows), np.uint8).reshape(high, wide, 3).astype(float)


class Saved:
    def __init__(self, path, f_number, focus, seconds):
        self.path, self.f_number = pathlib.Path(path), int(f_number) if f_number else None
        self.focus_metres, self.seconds = float(focus or 0), float(seconds or 0)

    def __repr__(self): return f"{self.path.name} f/{self.f_number} at {self.focus_metres} m"

    def pixels(self) -> np.ndarray: return pixels_of(self.path)


def saved_by(run) -> list[Saved]: return [Saved(*found) for found in SAVED.findall(run.out)]


def depth_of(state: dict, point_metres) -> float:
    eye = Eye(state)
    return float(np.dot(np.array(point_metres) - np.array(eye.at) / 100, eye.forward))


def tip_metres(state: dict) -> np.ndarray: return link_poses(state)[TIP][:3, 3]


def fine_detail(pixels: np.ndarray, x: float, y: float, reach: int) -> float:
    patch = pixels[max(0, int(y) - reach):int(y) + reach, max(0, int(x) - reach):int(x) + reach].mean(axis=2)
    return float(np.abs(np.diff(patch, axis=0)).mean() + np.abs(np.diff(patch, axis=1)).mean())


def all_files_are_there(check, run, saved: list[Saved]) -> None:
    files = {path.name for path in (run.folder / "shots").glob("*.png")}
    check("every saved picture is a file of its own", len(files) == len(saved) == len({s.path for s in saved}), saved)


WORDS_AT_TOP_POINTS, AXES_POINTS = 50, 110


def sharp_until_asked(check, root, port):
    folder = make_folder(root, "sharp", {})
    run = simulate(folder, port, [
        *OPEN_SETTINGS, WAIT_UNTIL_TRACED, "state start", "shot window", "key p", "state at_once", "wait 0.3",
        "click-on f/8", "wait 0.1", "state f8", "click-on Sharp", "wait 0.1", "state sharp", "key p", "wait 0.3",
        "click-on f/4", "wait 0.1", WAIT_UNTIL_TRACED, "shot window_f4", "key P", "wait 0.3", "state whole", "quit",
    ], [*SMALL, *FEW_SAMPLES])
    check.ran_clean(run)
    check.equal("it starts sharp", run["start"]["lens"], "0")
    check(
        "the three choices are beside the picture button",
        "|Save|Picture (P)|Video (V)|Sharp|f/8|f/4|" in run["start"]["controls"],
        run["start"]["controls"],
    )
    check.equal("the choice is the one clicked", (run["f8"]["lens"], run["sharp"]["lens"]), ("1", "0"))
    saved = saved_by(run)
    all_files_are_there(check, run, saved)
    check.equal("sharp pictures and those of the whole window go no new way", [s.f_number for s in saved], [None] * 3)
    if len(saved) != 3: return
    check("a sharp picture is saved at once", run["at_once"]["pictures_being_drawn"] == "0", "")
    window, sharp = pixels_of(folder / "window.png"), saved[0].pixels()
    high, scale = window.shape[0], window.shape[0] / numbers(run["start"], "window")[1]
    view = window[:, :int(number(run["start"], "view_width") * scale)]
    without_words = np.ones((high, view.shape[1]), bool)
    without_words[:int(WORDS_AT_TOP_POINTS * scale)] = False
    without_words[-int(AXES_POINTS * scale):, :int(AXES_POINTS * scale)] = False
    check(
        "the sharp picture is what the window shows, to the last bit",
        sharp.shape == view.shape and (sharp == view)[without_words].all(),
        (sharp.shape, view.shape),
    )
    check("... also after another lens was picked", saved[0].path.read_bytes() == saved[1].path.read_bytes(), "")
    check(
        "Shift-P saves the window as it is, whatever the lens",
        (saved[2].pixels() == pixels_of(folder / "window_f4.png"))[int(WORDS_AT_TOP_POINTS * scale):].all()
        and run["whole"]["pictures_being_drawn"] == "0",
        "",
    )


NEAR_THE_GRIPPER_METRES, GRIPPER_SIZE_METRES = 0.30, 0.12


def camera_near(point, azimuth_degrees: float, elevation_degrees: float, metres: float) -> list:
    a, e = np.radians(azimuth_degrees), np.radians(elevation_degrees)
    eye = point + metres * np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    return ["--camera", *(round(float(v), 4) for v in (*eye, *point)), FIELD_OF_VIEW_DEGREES]


def soft_behind_the_gripper(check, root, port):
    folder = make_folder(root, "soft", {})
    where = simulate(folder, port, [POSES["low"], "wait 0.3", "state pose", "quit"], [*SMALL, *STUDIO_STYLE])
    camera = camera_near(tip_metres(where["pose"]), -70, 12, NEAR_THE_GRIPPER_METRES)
    run = simulate(folder, port, [
        POSES["low"], *OPEN_SETTINGS, WAIT_UNTIL_TRACED, "state near", "key p", "wait 0.3",
        "click-on f/8", "wait 0.1", "key p", "wait 0.1", WAIT_UNTIL_SAVED,
        "click-on f/4", "wait 0.1", "key p", "wait 0.1", WAIT_UNTIL_SAVED, "wait 0.1", "state after",
        "quit",
    ], [*SMALL, *camera])
    check.ran_clean(run)
    saved = saved_by(run)
    all_files_are_there(check, run, saved)
    if not check.equal("one picture is saved for each lens", [s.f_number for s in saved], [None, 8, 4]): return
    check(
        "the window says when it has saved it",
        run["after"]["toast"] == f"Saved screenshots/{saved[-1].path.name}",
        run["after"]["toast"],
    )
    check("all have the size of the view", len({png_size(s.path) for s in saved}) == 1, saved)
    state = run["near"]
    for each in saved[1:]:
        check.near(f"f/{each.f_number} is in focus at the gripper", each.focus_metres, depth_of(state, tip_metres(state)), 0.002)
    pictures = [each.pixels() for each in saved]
    high, wide = pictures[0].shape[:2]
    scale = high / numbers(state, "window")[1]
    tip, eye = tip_metres(state), Eye(state)
    away = np.array([*eye.forward[:2], 0]) / np.hypot(*eye.forward[:2])
    on_table = np.array([*tip[:2], 0])
    at = lambda metres: [scale * v for v in eye.on_screen(100 * np.array(metres))]
    screws = at(link_poses(state)[GRIPPER][:3, 3])
    detail = lambda point, reach: [fine_detail(picture, *point, int(reach * scale)) for picture in pictures]
    gripper, behind, far_behind = detail(screws, 40), detail(at(on_table + 0.12 * away), 20), detail(at(on_table + 0.3 * away), 12)
    seen = f"gripper {np.round(gripper, 2)}, table behind {np.round(behind, 2)}, further {np.round(far_behind, 2)}"
    check("the gripper stays as sharp as in the sharp picture", min(gripper[1:]) > 0.9 * gripper[0], seen)
    check("the grain of the table behind it gets softer, and more so at f/4", behind[2] < 0.85 * behind[1] < 0.7 * behind[0], seen)
    check("... and further behind it is gone with both", max(far_behind[1:]) < 0.55 * far_behind[0], seen)


def sharp_where_it_says(check, root, port):
    folder = make_folder(root, "says", {})
    steps = [*OPEN_SETTINGS, "key 1", WAIT_FOR_CAMERA]
    for pose in ("low", "aside"):
        steps += [POSES[pose], "wait 0.5", WAIT_UNTIL_TRACED, f"state {pose}", "click-on Sharp", "key p", "wait 0.2",
                  "click-on f/4", "key p", "wait 0.1", WAIT_UNTIL_SAVED]
    run = simulate(folder, port, [*steps, "quit"], SMALL)
    check.ran_clean(run)
    saved = saved_by(run)
    if not check.equal("each click saved a picture", [s.f_number for s in saved], [None, 4, None, 4]): return
    for n, pose in enumerate(("low", "aside")):
        sharp, soft = (each.pixels() for each in saved[2 * n:2 * n + 2])
        state, scale = run[pose], sharp.shape[0] / numbers(run[pose], "window")[1]
        spot = [scale * v for v in Eye(state).on_screen(100 * link_poses(state)[GRIPPER][:3, 3])]
        detail = [fine_detail(picture, *spot, int(20 * scale)) for picture in (sharp, soft)]
        check(f"{pose}: a metre away the gripper is as sharp as without the lens", detail[1] > 0.85 * detail[0], detail)


def other_arm_or_the_middle(check, root, port):
    folder = make_folder(root, "others", {})
    behind_the_camera = robot_xml(x=0.9, y=-2.0)
    write_scene(folder, "two", [], usual=(behind_the_camera, robot_xml("Other", joints=FOLDED_JOINTS), TABLE_XML))
    write_scene(folder, "one", [], usual=(behind_the_camera, TABLE_XML))
    steps = []
    for world in ("two", "one"):
        steps += [*open_and_wait(world), *OPEN_SETTINGS, "click-on f/8", "key tab", "wait 0.3", f"state {world}", "key p",
                  "wait 0.1", WAIT_UNTIL_SAVED, "key tab", "wait 0.2"]
    run = simulate(folder, port, [*steps, "quit"], [*SMALL, *FEW_SAMPLES])
    check.ran_clean(run)
    saved = saved_by(run)
    if not check.equal("each click saved a picture", [s.f_number for s in saved], [8, 8]): return
    state = run["two"]
    *turns, gripper = map(float, dict(one.split(":") for one in state["arm_poses"].split("|"))["Other"].split())
    links = check_fk.link_poses([*np.degrees(turns), gripper])
    depths = [depth_of(state, (base_pose(state, "Other") @ links[link])[:3, 3]) for link in (TIP, GRIPPER)]
    check(
        "with the first arm behind the camera, the other arm's gripper is in focus",
        any(depth - GRIPPER_SIZE_METRES < saved[0].focus_metres < depth + 0.002 for depth in depths),
        f"{saved[0].focus_metres} m, tip and gripper at {np.round(depths, 4)} m",
    )
    eye = Eye(run["one"])
    table = (places(run["one"])["table"].z + TABLE_TOP_METRES) * 100
    to_table = (table - eye.at[2]) / eye.forward[2] / 100
    check(
        "without a gripper in the picture, the table in the middle is in focus",
        0.93 * to_table < saved[1].focus_metres < 1.001 * to_table,
        f"{saved[1].focus_metres} m, the table in the middle {to_table:.4f} m",
    )


def without_the_ball(check, root, port):
    folder = make_folder(root, "ball", {})
    run = simulate(folder, port, [
        *OPEN_SETTINGS, "click-on f/8", *PICK_ARM, "pose 0 3.5 0 73.2 0 0.9", "wait 0.4", "state shown", "shot shown", "key p",
        "wait 0.1", WAIT_UNTIL_SAVED, "quit",
    ], [*SMALL, *FEW_SAMPLES])
    check.ran_clean(run)
    saved, state = saved_by(run), run["shown"]
    check("the gripper's ball is in the window", state["ik_shown"] == "1" and ball_in_view(folder / "shown.png", state), "")
    check(
        "... and not in the picture",
        [s.f_number for s in saved] == [8] and not ball_in_view(saved[0].path, state),
        saved,
    )


def focus_goes_with_the_gripper(check, root, port):
    folder = make_folder(root, "follows", {})
    choose, places = random.Random(17), []
    for _ in range(14):
        pose = [choose.uniform(*each) for each in ((-60, 60), (-60, 30), (-20, 60), (0, 80), (-90, 90), (0, 1))]
        places.append("pose " + " ".join(f"{value:.1f}" for value in pose))
    steps = [*OPEN_SETTINGS, "click-on f/8", "wait 0.1"]
    for n, pose in enumerate(places):
        steps += [f"key {1 + n % 4}", WAIT_FOR_CAMERA, pose, "wait 0.4", f"state at{n}", "key p", "wait 0.1", WAIT_UNTIL_SAVED]
    run = simulate(folder, port, [*steps, "quit"], ["--size", 640, 400, "--trace-samples", 4], timeout=300)
    check.ran_clean(run)
    saved = saved_by(run)
    if not check.equal("each click saved a picture", len(saved), len(places)): return
    on_tip = 0
    for n, each in enumerate(saved):
        state = run[f"at{n}"]
        links = link_poses(state)
        depths = [depth_of(state, links[link][:3, 3]) for link in (TIP, GRIPPER)]
        on_tip += abs(each.focus_metres - depths[0]) < 0.002
        check(
            f"{places[n]}: the gripper is in focus",
            any(depth - GRIPPER_SIZE_METRES < each.focus_metres < depth + 0.002 for depth in depths),
            f"{each.focus_metres} m, tip and gripper at {np.round(depths, 4)} m",
        )
    check("the tip itself is in focus where one sees between the fingers", on_tip > 2, f"{on_tip} of {len(places)}")


STRETCHED_FORWARD = "pose 0 0 0 0 0 0.1"


def loose_arm(check, root, port):
    folder = make_folder(root, "loose", {})
    write_scene(folder, "loose", [robot_xml(anchored=False)], usual=(TABLE_XML,))
    run = simulate(folder, port, [
        *open_and_wait("loose"), *ON_SCREEN_ONLY, STRETCHED_FORWARD, *OPEN_SETTINGS, "click-on f/4", "wait 0.4",
        "click-on Play physics", "wait 2.5", "click-on Pause physics", "key 1", WAIT_FOR_CAMERA, "key tab", "wait 0.3",
        "state home", "key p", "wait 0.1", WAIT_UNTIL_SAVED, "key 4", WAIT_FOR_CAMERA, "wait 0.3", "state top", "key p",
        "wait 0.1", WAIT_UNTIL_SAVED, "quit",
    ], [*SMALL, *FEW_SAMPLES])
    check.ran_clean(run)
    saved = saved_by(run)
    check("the arm has tipped over", lean_degrees_of(run["home"]) > 20, lean_degrees_of(run["home"]))
    if not check.equal("each click saved a picture", len(saved), 2): return
    for each, view in zip(saved, ("home", "top")):
        depths = [depth_of(run[view], link_in_room(run[view], link)[:3, 3]) for link in (TIP, GRIPPER)]
        check(
            f"{view}: the gripper of the arm that lies there is in focus",
            any(depth - GRIPPER_SIZE_METRES < each.focus_metres < depth + 0.01 for depth in depths),
            f"{each.focus_metres} m, tip and gripper at {np.round(depths, 4)} m",
        )


def moment_of_the_click(check, root, port):
    folder = make_folder(root, "moment", {})
    write_scene(folder, "bare", [])
    get_ready = [
        *open_and_wait("bare"), *ON_SCREEN_ONLY, *OPEN_SETTINGS, "key 1", WAIT_FOR_CAMERA, "click-on f/8", POSES["low"],
        "wait 0.6",
    ]
    run = simulate(folder, port, [
        *get_ready, "state still", "key p", "wait 0.1", WAIT_UNTIL_SAVED,
        POSES["aside"], "wait 0.6", "key p", "wait 0.1", WAIT_UNTIL_SAVED, POSES["low"], "wait 0.6",
        "key p", POSES["aside"], "wait 0.6", "key p", "state both_wait", POSES["back"], "key 2", *NEW_WORLD, "wait 0.1",
        "state new_world", WAIT_UNTIL_SAVED, "quit",
    ], [*SMALL, *MANY_SAMPLES])
    check.ran_clean(run)
    saved = saved_by(run)
    if not check.equal("each click saved a picture", len(saved), 4): return
    check.equal(
        "the first was still being drawn when all had changed",
        [run[name]["pictures_being_drawn"] for name in ("both_wait", "new_world")],
        ["2", "2"],
    )
    check("the window says that it draws", run["both_wait"]["toast"] == "Drawing the picture with f/8...", run["both_wait"]["toast"])
    places_of = lambda name: {text.words: (text.left, text.top) for text in menu_texts(run[name])}
    check.equal("nothing in the menu moves under the mouse while it draws", places_of("both_wait"), places_of("still"))
    check("the world is another", run["new_world"]["parts"] != run["still"]["parts"], run["new_world"]["parts"])
    low, aside, low_while_moving, aside_that_waited = (each.pixels() for each in saved)
    apart = lambda a, b: float(np.abs(a - b).mean())
    check("another pose gives another picture", apart(low, aside) > 1, apart(low, aside))
    check(
        "a picture is of the moment of the click, though arm, camera and world changed while it was drawn",
        apart(low, low_while_moving) < 0.05,
        apart(low, low_while_moving),
    )
    check("... also one that had to wait for the picture before it", apart(aside, aside_that_waited) < 0.05,
          apart(aside, aside_that_waited))


def many_clicks(check, root, port):
    folder = make_folder(root, "many", {})
    run = simulate(folder, port, [
        *OPEN_SETTINGS, WAIT_UNTIL_TRACED, "click-on f/8", "key p", "key p", "click-on f/4", "key p", "click-on Sharp",
        "key p", "click-on f/8", "click-on View", "click-on Picture (P)", "state clicked", "close",
    ], [*SMALL, *MANY_SAMPLES])
    check.equal("closing the window ends the program", run.code, 0)
    check("it was still drawing", number(run["clicked"], "pictures_being_drawn") > 1, run["clicked"]["pictures_being_drawn"])
    saved = saved_by(run)
    all_files_are_there(check, run, saved)
    check.equal(
        "every click gives its picture, though the window was closed",
        sorted(str(s.f_number) for s in saved),
        ["4", "8", "8", "8", "None"],
    )
    check.equal("those with a lens in the order of the clicks", [s.f_number for s in saved if s.f_number], [8, 8, 4, 8])


def kept_in_each_new_world(check, root, port):
    folder = make_folder(root, "worlds", {})
    write_scene(folder, "one", [])
    run = simulate(folder, port, [
        *OPEN_SETTINGS, "click-on f/4", "wait 0.1", "state picked", *NEW_WORLD, "wait 0.3", "state new",
        *OPEN_SETTINGS, "click-on f/8", "wait 0.1", "state again", *open_world("one"), "wait 0.3", "state opened", "quit",
    ], [*SMALL, *FEW_SAMPLES])
    check.ran_clean(run)
    check.equal(
        "a new world and an opened one leave the lens as it was picked",
        [run[name]["lens"] for name in ("picked", "new", "again", "opened")],
        ["2", "2", "1", "1"],
    )


def every_order_of_three(count: int, choose: random.Random) -> list[int]:
    left = {pair: choose.sample(range(count), count) for pair in itertools.product(range(count), repeat=2)}
    path, order = [(0, 0)], []
    while path:
        last = path[-1]
        if left[last]: path.append((last[1], left[last].pop()))
        else: order.append(path.pop())
    order.reverse()
    return [order[0][0], *(pair[1] for pair in order)]


ORDERS_WITH_MANY_SOFT_PICTURES = 317


def in_any_order(check, root, port):
    folder = make_folder(root, "orders", {})
    actions = ["f/4", "Sharp", "picture", "wrist or home", "studio or traced"]
    order = every_order_of_three(len(actions), random.Random(ORDERS_WITH_MANY_SOFT_PICTURES))
    triples = {tuple(order[n:n + 3]) for n in range(len(order) - 2)}
    check.equal("the script has every order of three", len(triples), len(actions) ** 3)
    lens, from_wrist, in_studio, wanted, steps = None, False, False, [], [*OPEN_SETTINGS]
    for action in (actions[n] for n in order):
        stays_sharp = from_wrist or in_studio
        if action in ("f/4", "Sharp"):
            lens = 4 if action == "f/4" else None
            steps.append(f"click-on {action}")
        elif action == "picture":
            wanted.append(None if stays_sharp else lens)
            steps += ["key p", "wait 0.1", WAIT_UNTIL_SAVED]
        elif action == "wrist or home":
            from_wrist = not from_wrist
            steps += [f"key {5 if from_wrist else 1}", WAIT_FOR_CAMERA]
        else:
            in_studio = not in_studio
            steps.append(f"click-on Picture quality: {'Studio' if in_studio else 'Traced'}")
    run = simulate(folder, port, [*steps, "state end", "quit"],
                   ["--size", 640, 400, "--trace-samples", 2], timeout=400)
    check.ran_clean(run)
    saved = saved_by(run)
    all_files_are_there(check, run, saved)
    check("there are many of both kinds", min(wanted.count(None), wanted.count(4)) > 8, wanted)
    check.equal(
        "each picture is soft only if a lens was picked, the view free and the style Traced",
        [s.f_number for s in saved],
        wanted,
    )
    check.equal("the lens picked last is the one still picked", run["end"]["lens"], "2" if lens else "0")


def says_why_it_stays_sharp(check, root, port):
    folder = make_folder(root, "why", {})
    run = simulate(folder, port, [
        *OPEN_SETTINGS, "click-on f/8", "wait 0.1", "state traced", "key 5", WAIT_FOR_CAMERA, "state wrist", "key p",
        "state wrist_after", "key 1", WAIT_FOR_CAMERA, "state home", "click-on Picture quality: Studio", "wait 0.3", "state studio",
        "key p", "state studio_after", "quit",
    ], ["--size", 900, 600, *FEW_SAMPLES])
    check.ran_clean(run)
    says = lambda name: " ".join(run[name]["texts"].split("|"))
    words = lambda name: re.sub(r"[-\d.]+ [-\d.]+ [-\d.]+ [-\d.]+ ", "", says(name))
    check("from the wrist it says why", "from the wrist go by the wrist camera" in words("wrist"), words("wrist")[-300:])
    check("in Studio style it says why", "Only the Traced style can blur" in words("studio"), words("studio")[-300:])
    check("with a lens it says that the window shows something else", "not quite what the window shows" in words("traced"),
          words("traced")[-300:])
    check.equal("the lens is kept for later", (run["wrist"]["lens"], run["home"]["lens"]), ("1", "1"))
    check.equal("such pictures are saved sharp at once", [s.f_number for s in saved_by(run)], [None, None])
    check.equal(
        "... with nothing left to draw",
        [run[name]["pictures_being_drawn"] for name in ("wrist_after", "studio_after")],
        ["0", "0"],
    )


def page_stays_in_place(check, root, port):
    folder = make_folder(root, "in_place", {})
    look_around = lambda lens: [
        "click-on Picture quality: Traced", "wait 0.3", f"state traced{lens}", "key 5", WAIT_FOR_CAMERA, f"state wrist{lens}", "key 1",
        WAIT_FOR_CAMERA, "click-on Picture quality: Studio", "wait 0.3", f"state studio{lens}",
    ]
    run = simulate(folder, port, [
        *OPEN_SETTINGS, *look_around(0), "click-on Picture quality: Traced", "wait 0.3", "key 5", WAIT_FOR_CAMERA, "click-on f/4",
        "wait 0.1", "state picked_from_wrist", "key p", "wait 0.3", "key 1", WAIT_FOR_CAMERA, "click-on Picture quality: Studio",
        "wait 0.3", "click-on f/8", "wait 0.1", "state picked_in_studio", "key p", "wait 0.3",
        *look_around(1), "click-on Picture quality: Traced", "wait 0.3", "key p", "wait 0.1", WAIT_UNTIL_SAVED, "quit",
    ], ["--size", 900, 600, *FEW_SAMPLES])
    check.ran_clean(run)
    states = [f"{view}{lens}" for lens in (0, 1) for view in ("traced", "wrist", "studio")]
    place_of_touches = lambda name: [(text.left, text.top) for text in menu_texts(run[name]) if text.words == "Wrist camera"]
    check("the last thing on the page is in view", len(place_of_touches("traced0")) == 1, place_of_touches("traced0"))
    check.equal(
        "it is in the same place in every style, from the wrist and with a lens",
        {name: place_of_touches(name) for name in states},
        {name: place_of_touches("traced0") for name in states},
    )
    check.equal(
        "a lens can be picked from the wrist and in Studio",
        (run["picked_from_wrist"]["lens"], run["picked_in_studio"]["lens"]),
        ("2", "1"),
    )
    check.equal("... and blurs only the picture of the free view in Traced", [s.f_number for s in saved_by(run)], [None, None, 8])


SCENARIOS = [
    [sharp_until_asked, kept_in_each_new_world, says_why_it_stays_sharp, page_stays_in_place],
    [soft_behind_the_gripper, focus_goes_with_the_gripper, sharp_where_it_says, without_the_ball],
    [moment_of_the_click, loose_arm, other_arm_or_the_middle],
    [many_clicks, in_any_order],
]


def main() -> int:
    wanted = chosen_scenarios(list(itertools.chain(*SCENARIOS)))
    return run_in_turns([[s for s in turn if s in wanted] for turn in SCENARIOS], "lens")


if __name__ == "__main__":
    sys.exit(main())
