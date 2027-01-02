#!/usr/bin/env python3

import itertools
import math
import pathlib
import random
import re
import sys
import xml.etree.ElementTree
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np

from camera import Eye, camera_in_gripper_axes, largest_difference, link_poses
from menu_state import menu_texts, number, numbers
from menu_steps import PICK_ARM, WAIT_FOR_CAMERA
from scene_files import ARM_XML, FLOOR_METRES, TABLE_XML, open_and_wait, part_xml, write_scene
from simulator_run import HERE, chosen_scenarios, free_port, make_folder, run_in_turns, simulate
from test_arms import ONE, PLAY_WITHOUT_PHYSICS, TWO, make_world, to_radians
from test_lens import TIP, every_order_of_three
from test_play_loose import FOLDED_JOINTS, robot_xml
from test_traced import WAIT_UNTIL_TRACED

OWN_CAMERAS = HERE / "wrist_cameras"
EXAMPLE_FILE = OWN_CAMERAS / "innomaker-u20cam-1080p-s1.xml"
CLEAR_OF_THE_ARM = {
    "x": 0.03, "y": -0.16, "z": 0.02, "look_x": 0.05, "look_y": -1.0, "look_z": -0.1, "up_x": 0.1, "up_y": 0, "up_z": -1,
}
POSE = "pose 0 -36.5 30 43.2 20 0.5"


class Camera:
    def __init__(self, name, model, size, focal, middle, bending, place, example="no", blur=""):
        self.name, self.model, self.size, self.focal, self.middle = name, model, size, focal, middle
        self.bending, self.place, self.example, self.blur = bending, place, example, blur

    def write(self, folder: pathlib.Path) -> None:
        folder.mkdir(exist_ok=True)
        numbers_of = lambda names, values: " ".join(f'{name}="{float(value)!r}"' for name, value in zip(names, values))
        (folder / f"{self.name}.xml").write_text(
            f'<wrist_camera name="{self.name}" example="{self.example}"><note>Made up for a test.</note>'
            f'<picture {numbers_of(("width", "height"), self.size)}/>'
            f'<lens model="{self.model}" {numbers_of(("fx", "fy", "cx", "cy"), (*self.focal, *self.middle))} '
            f'{numbers_of(("k1", "k2", "k3", "k4"), self.bending)}/>'
            f'{self.blur}<place {numbers_of(self.place, self.place.values())}/></wrist_camera>\n'
        )

    def at(self, place: dict):
        return Camera(self.name, self.model, self.size, self.focal, self.middle, self.bending, place, self.example, self.blur)

    def blurred(self, name: str, blur: str):
        return Camera(name, self.model, self.size, self.focal, self.middle, self.bending, self.place, self.example, blur)

    def matrix(self) -> np.ndarray:
        return np.array([[self.focal[0], 0, self.middle[0]], [0, self.focal[1], self.middle[1]], [0, 0, 1.0]])

    def shares(self, in_camera: np.ndarray) -> np.ndarray:
        points, still = np.asarray(in_camera, float).reshape(-1, 1, 3), np.zeros(3)
        if self.model == "fisheye":
            pixels, _ = cv2.fisheye.projectPoints(points, still, still, self.matrix(), np.array(self.bending, float))
        else:
            k1, k2, k3, _ = self.bending
            pixels, _ = cv2.projectPoints(points, still, still, self.matrix(), np.array([k1, k2, 0, 0, k3]))
        return (pixels.reshape(-1, 2) + 0.5) / np.array(self.size, float)

    def way_through(self, share) -> np.ndarray:
        pixel = (np.array(share, float) * self.size - 0.5).reshape(1, 1, 2)
        if self.model == "fisheye":
            x, y = cv2.fisheye.undistortPoints(pixel, self.matrix(), np.array(self.bending, float)).ravel()
        else:
            k1, k2, k3, _ = self.bending
            most = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 500, 1e-12)
            x, y = cv2.undistortPointsIter(
                pixel, self.matrix(), np.array([k1, k2, 0, 0, k3]), None, None, most,
            ).ravel()
        way = np.array([x, y, 1.0])
        return way / np.linalg.norm(way)


def read_example() -> Camera:
    root = xml.etree.ElementTree.parse(EXAMPLE_FILE).getroot()
    picture, lens, place = (root.find(name).attrib for name in ("picture", "lens", "place"))
    values = lambda names: tuple(float(lens[name]) for name in names)
    return Camera(
        root.get("name"), lens["model"], (int(picture["width"]), int(picture["height"])), values(("fx", "fy")),
        values(("cx", "cy")), values(("k1", "k2", "k3", "k4")), {name: float(value) for name, value in place.items()},
        root.get("example"), "".join(xml.etree.ElementTree.tostring(root.find(name), "unicode").strip() for name in ("aperture", "shutter")),
    )


EXAMPLE = read_example()
OFF_CENTRE = Camera(
    "Off centre", "fisheye", (1280, 960), (720.0, 690.0), (671.0, 452.0), (-0.05, 0.01, -0.004, 0.0), CLEAR_OF_THE_ARM,
)
BARREL = Camera(
    "Barrel", "pinhole", (1000, 1000), (520.0, 520.0), (499.5, 499.5), (-0.14, 0.012, 0.0, 0.0), CLEAR_OF_THE_ARM,
)
CAMERAS_IN_THE_CLEAR = (EXAMPLE.at(CLEAR_OF_THE_ARM), OFF_CENTRE, BARREL)

SHARES_ACROSS = (0.02, 0.27, 0.5, 0.73, 0.98)
GRID = list(itertools.product(SHARES_ACROSS, SHARES_ACROSS))
METRES_AWAY = 0.25
BALL_METRES = 0.007


def in_camera_axes(state: dict, points: np.ndarray, traced: str = "") -> np.ndarray:
    eye = Eye(state, traced)
    way = np.asarray(points) - np.array(eye.at) / 100
    return np.stack([way @ np.array(eye.right), -way @ np.array(eye.up), way @ np.array(eye.forward)], axis=-1)


def in_room(state: dict, in_camera: np.ndarray) -> np.ndarray:
    eye = Eye(state)
    x, y, z = np.asarray(in_camera).T
    return np.array(eye.at) / 100 + np.outer(x, eye.right) - np.outer(y, eye.up) + np.outer(z, eye.forward)


def magenta_ball(name: str, middle, metres=BALL_METRES) -> str:
    x, y, z = (float(v) for v in middle)
    ball = part_xml(name, "ball", (metres, metres, metres), (x, y, z - metres / 2 - FLOOR_METRES), anchored=True)
    return ball.replace('hue="0.58" strength="0.65" brightness="0.8"', 'hue="0.8333" strength="1" brightness="0.9"')


def outline_shares(camera: Camera, middle: np.ndarray, metres: float) -> np.ndarray:
    far, radius = np.linalg.norm(middle), metres / 2
    ahead = middle / far
    side = np.cross(ahead, [0.3, 0.9, 0.1])
    side /= np.linalg.norm(side)
    over, half = np.cross(ahead, side), math.asin(radius / far)
    turns = np.linspace(0, 2 * math.pi, 90, endpoint=False)[:, None]
    return camera.shares(math.cos(half) * ahead + math.sin(half) * (np.cos(turns) * side + np.sin(turns) * over))


def middle_of_outline(points: np.ndarray) -> np.ndarray:
    after = np.roll(points, -1, axis=0)
    crossed = points[:, 0] * after[:, 1] - after[:, 0] * points[:, 1]
    return ((points + after) * crossed[:, None]).sum(0) / (3 * crossed.sum())


def how_magenta(picture: pathlib.Path) -> np.ndarray:
    blue, green, red = np.moveaxis(cv2.imread(str(picture)).astype(float), 2, 0)
    return np.clip((np.minimum(blue, red) - green) / np.maximum(np.maximum(blue, red), 20), 0, None)


def found_middle(magenta: np.ndarray, near: np.ndarray, within: float):
    (height, width), (x, y) = magenta.shape, near
    left, right = max(int(x - within), 0), min(int(x + within) + 1, width)
    top, bottom = max(int(y - within), 0), min(int(y + within) + 1, height)
    patch = magenta[top:bottom, left:right]
    if patch.size == 0 or patch.max() < 0.35: return None
    weight = np.clip((patch / patch.max() - 0.08) / 0.4, 0, 1)
    down, across = np.mgrid[top:bottom, left:right]
    return np.array([(weight * (across + 0.5)).sum(), (weight * (down + 0.5)).sum()]) / weight.sum()


def pixels_off(camera: Camera, in_camera: np.ndarray, picture: pathlib.Path) -> np.ndarray:
    magenta = how_magenta(picture)
    height, width = magenta.shape
    off = []
    for middle in in_camera:
        outline = outline_shares(camera, middle, BALL_METRES) * (width, height)
        wanted, reach = middle_of_outline(outline), 1.6 * np.ptp(outline, axis=0).max() / 2 + 3
        found = found_middle(magenta, wanted, reach)
        off.append(math.inf if found is None else float(np.hypot(*(found - wanted))))
    return np.array(off)


def start_with(camera: Camera, folder: pathlib.Path) -> list:
    return ["--wrist-cameras", folder / "cameras", "--wrist-camera", camera.name]


STAND_STILL = ["untick Physics", POSE]


def world_with_points(root, name: str, port, camera: Camera, arm=ARM_XML, get_ready=STAND_STILL) -> tuple:
    folder = make_folder(root, name, {})
    camera.write(folder / "cameras")
    write_scene(folder, "empty", [], usual=(arm, TABLE_XML))
    before = simulate(folder, port, [
        *open_and_wait("empty"), *get_ready, "key 5", "wait 0.3", "state before", "quit",
    ], ["--style", "studio", *start_with(camera, folder)])
    in_camera = METRES_AWAY * np.array([camera.way_through(share) for share in GRID])
    places = in_room(before["before"], in_camera)
    write_scene(folder, "points", [magenta_ball(f"p{n}", place) for n, place in enumerate(places)], usual=(arm, TABLE_XML))
    return folder, before, places


def says_points_are_right(check, what: str, off: np.ndarray) -> None:
    worst = int(np.argmax(off))
    check(f"{what}: each of the {len(off)} points is within 1 pixel", off.max() < 1, f"{off.max():.2f} at {GRID[worst]}")
    if "-n" in sys.argv: print(what, np.round(off, 2).reshape(5, 5), sep="\n")


def rect_of(state: dict, picture: np.ndarray) -> tuple:
    scale = picture.shape[1] / numbers(state, "window")[0]
    return tuple(round(v * scale) for v in numbers(state, "picture"))


def saved_pictures(folder: pathlib.Path) -> list:
    return sorted((folder / "shots").glob("*.png"))


SAVE_PICTURE = ["key p", "wait 1.1"]


def check_window_shows(check, what: str, state: dict, window: pathlib.Path, saved: pathlib.Path) -> None:
    shown, alone = cv2.imread(str(window)).astype(int), cv2.imread(str(saved)).astype(int)
    left, top, width, height = rect_of(state, shown)
    check.equal(f"{what}: the saved picture is the picture without its bars", alone.shape[:2], (height, width))
    if alone.shape[:2] != (height, width): return
    inside = shown[top:top + height, left:left + width]
    same = (np.abs(inside - alone).max(axis=2) == 0).mean()
    check(f"{what}: the window shows the same picture in the same place, but for the labels", same > 0.97, f"{same:.3f}")
    view = round(number(state, "view_width") * shown.shape[1] / numbers(state, "window")[0])
    bars = np.ones(shown.shape[:2], bool)
    bars[top:top + height, left:left + width] = False
    bars[:, view:] = False
    if bars.sum() < 1000: return
    black = (shown[bars].max(axis=1) == 0).mean()
    check(f"{what}: beside it all is black, but for the labels", black > 0.8, f"{black:.3f} of {bars.sum()}")


def points_where_the_lens_puts_them(check, root, port, camera: Camera):
    folder, before, places = world_with_points(root, "points" + camera.name.replace(" ", ""), port, camera)
    check.ran_clean(before)
    at, ahead, up = camera_in_gripper_axes(before["before"])
    eye, look = (np.array([camera.place[f"{which}{axis}"] for axis in "xyz"]) for which in ("", "look_"))
    check("the camera sits where its file says", largest_difference(list(at), list(eye)) < 1e-6, at)
    wanted_ahead = (look - eye) / np.linalg.norm(look - eye)
    check("... and looks where its file says", largest_difference(list(ahead), list(wanted_ahead)) < 1e-6, ahead)
    turned_up = np.array([camera.place[f"up_{axis}"] for axis in "xyz"], float)
    turned_up -= wanted_ahead * (turned_up @ wanted_ahead)
    check("... the right way up", largest_difference(list(up), list(turned_up / np.linalg.norm(turned_up))) < 1e-6, up)

    opened = [*open_and_wait("points"), "untick Physics", POSE, "key 5", "click-on Settings", "wait 0.3"]
    run = simulate(folder, port, [
        *opened, "click-on Picture quality: Studio", "wait 0.4", "state studio", "shot studio", *SAVE_PICTURE,
        "resize 900 900", "wait 0.6", "state small", "shot small", *SAVE_PICTURE,
        "resize 1800 1000", "click-on Picture quality: Traced", "wait 0.3", WAIT_UNTIL_TRACED, "state finished", "shot finished", *SAVE_PICTURE,
        "quit",
    ], ["--style", "studio", "--size", 1800, 1000, "--trace-samples", 32, *start_with(camera, folder)])
    check.ran_clean(run)
    for name, saved in zip(("studio", "small", "finished"), saved_pictures(folder), strict=True):
        says_points_are_right(check, name, pixels_off(camera, in_camera_axes(run[name], places), saved))
        check_window_shows(check, name, run[name], folder / f"{name}.png", saved)
    check.equal("the finished picture was finished", run["finished"]["traced"], "done")


def points_of_the_example(check, root, port):
    points_where_the_lens_puts_them(check, root, port, CAMERAS_IN_THE_CLEAR[0])


def points_of_a_lens_off_centre(check, root, port):
    points_where_the_lens_puts_them(check, root, port, OFF_CENTRE)


def points_of_a_barrel(check, root, port):
    points_where_the_lens_puts_them(check, root, port, BARREL)


def points_before_the_picture_is_finished(check, root, port):
    for camera in CAMERAS_IN_THE_CLEAR:
        folder, before, places = world_with_points(root, "early" + camera.name.replace(" ", ""), port, camera)
        check.ran_clean(before)
        run = simulate(folder, port, [
            *open_and_wait("points"), "untick Physics", POSE, "key 5", "wait 0.3",
            "wait-for traced refining 60", "state early", *SAVE_PICTURE, "quit",
        ], ["--style", "traced", "--size", 1800, 1000, *start_with(camera, folder)], environment=dict(SO101_FAIL_METAL="r1+"))
        check.ran_clean(run)
        state = run["early"]
        check.equal(f"{camera.name}: this is no finished picture", state["traced"], "refining")
        off = pixels_off(camera, in_camera_axes(state, places), saved_pictures(folder)[0])
        says_points_are_right(check, camera.name, off)


def points_from_an_arm_that_stands_loose(check, root, port):
    camera = CAMERAS_IN_THE_CLEAR[0]
    let_it_settle = ["tick Physics", "click-on Play physics", "wait-for physics playing 20", "wait 1.5"]
    folder, before, places = world_with_points(
        root, "loose", port, camera, arm=robot_xml(anchored=False, joints=FOLDED_JOINTS), get_ready=[*let_it_settle, "click-on Pause physics", "wait 0.3"],
    )
    check.ran_clean(before)
    run = simulate(folder, port, [
        *open_and_wait("points"), "untick Physics", "key 5", "wait 0.3", "state stiff", "tick Physics", "click-on Play physics",
        "wait-for physics playing 20", "wait 1.5", "click-on Pause physics", "wait 0.4", "state loose", *SAVE_PICTURE, "quit",
    ], ["--style", "studio", "--size", 1800, 1000, *start_with(camera, folder)])
    check.ran_clean(run)
    sagged = 1000 * math.dist(numbers(run["stiff"], "eye"), numbers(run["loose"], "eye"))
    check("physics moved the camera along with the arm", sagged > 0.3, f"{sagged:.2f} mm")
    off = pixels_off(camera, in_camera_axes(run["loose"], places), saved_pictures(folder)[0])
    says_points_are_right(check, "loose", off)


def turned_to_see(camera: Camera, point: np.ndarray, share) -> Camera:
    eye = np.array([camera.place[axis] for axis in "xyz"])
    ahead = np.array([camera.place[f"look_{axis}"] for axis in "xyz"]) - eye
    ahead /= np.linalg.norm(ahead)
    down = -np.array([camera.place[f"up_{axis}"] for axis in "xyz"], float)
    down -= ahead * (down @ ahead)
    down /= np.linalg.norm(down)
    axes = np.stack([np.cross(down, ahead), down, ahead], axis=1)
    now, wanted = axes @ camera.way_through(share), (point - eye) / np.linalg.norm(point - eye)
    turn = np.cross(now, wanted)
    angle = math.atan2(np.linalg.norm(turn), now @ wanted)
    axes = cv2.Rodrigues(turn / np.linalg.norm(turn) * angle)[0] @ axes
    values = zip(
        ("x", "y", "z", "look_x", "look_y", "look_z", "up_x", "up_y", "up_z"), (*eye, *(eye + axes[:, 2]), *-axes[:, 1]),
    )
    return camera.at({name: float(value) for name, value in values})


def the_ball_of_the_gripper(check, root, port):
    pose = "pose 0 3.5 0 73.2 0 0.9"
    for n, share in enumerate(((0.5, 0.4), (0.9, 0.2), (0.12, 0.8))):
        folder = make_folder(root, f"ball{n}", {})
        EXAMPLE.write(folder / "cameras")
        before = simulate(folder, port, ["untick Physics", pose, "wait 0.3", "state before", "quit"],
                          ["--style", "studio", *start_with(EXAMPLE, folder)])
        links = link_poses(before["before"])
        tip = (np.linalg.inv(links["gripper_link"]) @ links[TIP])[:3, 3]
        beside_it = {"x": float(tip[0]) + 0.1, "y": float(tip[1]), "z": float(tip[2]) - 0.09}
        camera = turned_to_see(EXAMPLE.at({**EXAMPLE.place, **beside_it}), tip, share)
        camera.write(folder / "cameras")
        run = simulate(folder, port, [
            "untick Physics", "click-on Workspace", *PICK_ARM, pose, "key 5", "wait 0.4", "state ball", "shot ball",
            *SAVE_PICTURE, "quit",
        ], ["--style", "studio", "--size", 1800, 1000, *start_with(camera, folder)])
        check.ran_clean(run)
        state, shown = run["ball"], cv2.imread(str(folder / "ball.png")).astype(int)
        check.equal(f"{share}: the ball is there", state["ik_shown"], "1")
        left, top, width, height = rect_of(state, shown)
        wanted = np.array(share) * (width, height) + (left, top)
        scale = shown.shape[1] / numbers(state, "window")[0]
        said = np.array(numbers(state, "ik_ball_at")) * scale
        check(f"{share}: the mouse finds it where the lens shows it", np.hypot(*(said - wanted)) < 1, (said, wanted))
        without = cv2.imread(str(saved_pictures(folder)[0])).astype(int)
        changed = np.abs(shown[top:top + height, left:left + width] - without).max(axis=2) > 12
        x, y = np.array(share) * (width, height)
        down, across = np.nonzero(changed[int(y) - 45:int(y) + 45, int(x) - 45:int(x) + 45])
        check(f"{share}: it is drawn", len(across) > 100, len(across))
        if not len(across): continue
        middle = (across.min() + across.max() + 1) / 2 + int(x) - 45, (down.min() + down.max() + 1) / 2 + int(y) - 45
        check(f"{share}: ... there too", math.dist(middle, (x, y)) < 2, (middle, (x, y)))


PLAIN = "Plain view"
TWIN = Camera("Same picture, other lens", "pinhole", EXAMPLE.size, (1000.0, EXAMPLE.focal[1]), (900.0, 560.0), (-0.1, 0.01, 0.0, 0.0), EXAMPLE.place)
SIZES = ((1000, 640), (900, 760))
ORDERS = 20


def label_of(camera: str) -> str: return f"{camera} (example)" if camera == EXAMPLE.name else camera


def pick_camera(name: str) -> list: return ["click-on Wrist camera", "wait 0.1", f"click-on {label_of(name)}", "wait 0.1"]


def pick_light(name: str) -> list: return ["click-on View", f"click-on Light: {name}", "click-on Settings"]


def in_any_order(check, root, port):
    folder, cameras = make_folder(root, "orders", {}), (PLAIN, EXAMPLE.name, TWIN.name)
    for camera in (EXAMPLE, TWIN): camera.write(folder / "cameras")
    begin = ["untick Physics", "pose 10 -16.5 40 63.2 10 0.6", "click-on Settings", "wait 0.2"]
    save = ["wait-for gliding 0 5", "wait 0.25"]
    args = ["--grid", "--object", "box", 0.25, 0.03, "--trace-samples", 2, "--wrist-cameras", folder / "cameras"]

    def picture_of(config: tuple, number_of_picture) -> list:
        traced = [WAIT_UNTIL_TRACED] if config[2] == "Traced" else []
        return [*save, *traced, f"state {number_of_picture}", "key p", "wait 1.05"]

    actions = ["wrist or home", "next camera", "studio or traced", "resize", "picture"]
    order = every_order_of_three(len(actions), random.Random(ORDERS))
    triples = {tuple(order[n:n + 3]) for n in range(len(order) - 2)}
    check.equal("the script has every order of three", len(triples), len(actions) ** 3)
    wrist, camera, style, size, taken, steps = False, 0, "Studio", 0, [], [*begin]
    for action in (actions[n] for n in order):
        if action == "wrist or home":
            wrist = not wrist
            steps += [f"key {5 if wrist else 1}"]
        elif action == "next camera":
            camera = (camera + 1) % len(cameras)
            steps += pick_camera(cameras[camera])
        elif action == "studio or traced":
            style = "Traced" if style == "Studio" else "Studio"
            steps.append(f"click-on Picture quality: {style}")
        elif action == "resize":
            size = 1 - size
            steps.append(f"resize {SIZES[size][0]} {SIZES[size][1]}")
        else:
            taken.append((cameras[camera] if wrist else "home", cameras[camera], style, size))
            steps += picture_of(taken[-1], len(taken))
    run = simulate(folder, port, [*steps, "quit"], ["--style", "studio", "--size", *SIZES[0], *args], timeout=300)
    check.ran_clean(run)
    pictures = saved_pictures(folder)
    check.equal("there is a picture for each time", len(pictures), len(taken))

    def taken_afresh(config: tuple) -> np.ndarray:
        seen, _, style, size = config
        own = make_folder(root, "fresh-" + "-".join(map(str, (seen.replace(" ", ""), style, size))), {})
        camera = ["--wrist-camera", seen] if seen != "home" else []
        fresh = simulate(own, free_port(), [*begin, *([] if seen == "home" else ["key 5"]), *picture_of(config, 0), "quit"],
                         ["--style", style.lower(), "--size", *SIZES[size], *args, *camera])
        check.ran_clean(fresh)
        return cv2.imread(str(saved_pictures(own)[0]))

    kinds = {(seen, style, size): (seen, chosen, style, size) for seen, chosen, style, size in taken}
    with ThreadPoolExecutor(3) as several:
        afresh = dict(zip(kinds, several.map(taken_afresh, kinds.values())))
    wrong = []
    for n, (config, path) in enumerate(zip(taken, pictures), 1):
        seen, chosen, style, size = config
        check.equal(f"picture {n}: the camera picked last is the one still picked", run[str(n)]["wrist_camera"], chosen)
        wanted, got = afresh[seen, style, size], cv2.imread(str(path))
        if wanted.shape != got.shape or (wanted != got).any():
            worst = "another size" if wanted.shape != got.shape else np.abs(wanted.astype(int) - got).max()
            wrong.append((n, config, str(worst)))
    check("each is, to the pixel, the picture that a program just started takes", not wrong, wrong[:4])
    check("there were many kinds", len(afresh) > 8, len(afresh))


def two_arms_leave_no_trail(check, root, port):
    block = part_xml("block", "box", (0.05, 0.05, 0.05), (0.2, 0.0, 0.03), anchored=True)
    folder = make_world(root, "two-arms", {ONE: ("",), TWO: ("",)}, things=[block])
    EXAMPLE.write(folder / "cameras")
    run = simulate(folder, port, [
        *open_and_wait("arms"), "untick Physics", f"click-on {ONE}", "key 5", "wait 2", "state one", *SAVE_PICTURE,
        "key 5", "wait 0.05", "key p", "wait 2", "state two", *SAVE_PICTURE,
        "key 5", "wait 0.05", "key p", "wait 2", *SAVE_PICTURE, "key 1", WAIT_FOR_CAMERA, "wait 0.5", "key 5", "wait 0.05",
        "key p", "wait 2", "click-on Settings", "wait 0.2", *pick_camera(PLAIN), "wait 2", *SAVE_PICTURE,
        *pick_camera(EXAMPLE.name)[:-1], "key p", "wait 2", "quit",
    ], ["--style", "traced", "--size", 1280, 800, *start_with(EXAMPLE, folder)], environment=dict(SO101_FAIL_METAL="r1+"))
    check.ran_clean(run)
    blurred = [cv2.GaussianBlur(cv2.imread(str(path)).astype(float), (0, 0), 4) for path in saved_pictures(folder)]
    check.equal("all pictures were saved", len(blurred), 8)
    check.equal("they are traced, and no finished ones", run["two"]["traced"], "refining")
    one, two_at_once, two, one_at_once, one_again, one_from_home, _, one_after_plain = blurred
    apart = lambda a, b: float(np.percentile(np.abs(a - b).max(axis=2), 99))
    check("the two arms see different things", apart(one, two) > 40, apart(one, two))
    for name, early, late in (
        ("the second arm", two_at_once, two), ("the first again", one_at_once, one_again), ("from the home view", one_from_home, one),
        ("from the plain camera", one_after_plain, one),
    ):
        check(f"{name}: right after the switch nothing of the view before is left", apart(early, late) < 12, apart(early, late))


def films_show_no_mix_of_two_arms(check, root, port):
    block = part_xml("block", "box", (0.05, 0.05, 0.05), (0.2, 0.0, 0.03), anchored=True)
    folder = make_world(root, "filmed", {ONE: ("",), TWO: ("",)}, things=[block])
    EXAMPLE.write(folder / "cameras")
    run = simulate(folder, port, [
        *open_and_wait("arms"), "untick Physics", f"click-on {ONE}", "key 5", "wait 2",
        "key v", "wait 0.8", "key 5", "wait 1", "key v", "wait 1", "state filmed", "quit",
    ], ["--style", "traced", "--size", 1280, 800, *start_with(EXAMPLE, folder)])
    check.ran_clean(run)
    check.equal("it was filmed in Traced", run["filmed"]["traced"], "done")
    film = cv2.VideoCapture(str(next((folder / "videos").glob("*.mp4"))))
    frames = []
    while (read := film.read())[0]: frames.append(cv2.GaussianBlur(read[1][170:630, :840].astype(float), (0, 0), 3))
    apart = lambda a, b: float(np.percentile(np.abs(a - b).max(axis=2), 99))
    nearest = [min(apart(frame, frames[0]), apart(frame, frames[-1])) for frame in frames]
    check("the film goes from one arm to the other", apart(frames[0], frames[-1]) > 40, apart(frames[0], frames[-1]))
    check("each of its pictures is of one of them", max(nearest) < 16, max(nearest))


def pictures_taken_before_the_lens_is_ready(check, root, port):
    folder = make_folder(root, "at-once", {})
    EXAMPLE.write(folder / "cameras")
    run = simulate(folder, port, [
        "untick Physics", "key 5", WAIT_FOR_CAMERA, "click-on Settings", "wait 0.2", WAIT_UNTIL_TRACED, *SAVE_PICTURE,
        *pick_camera(EXAMPLE.name)[:-1], "key p", "wait 0.1", "key p", "wait 4", WAIT_UNTIL_TRACED, *SAVE_PICTURE, "quit",
    ], ["--style", "traced", "--size", 1280, 800, "--trace-samples", 16, "--wrist-cameras", folder / "cameras"], environment=dict(SO101_SLOW_BENT_METAL="1.5"))
    check.ran_clean(run)
    pictures = [cv2.imread(str(path)) for path in saved_pictures(folder)]
    check.equal("each press saves a picture", len(pictures), 4)
    before, *at_once, later = pictures
    for picture in at_once:
        check("while the old view is still on screen, P saves it whole", np.array_equal(picture, before), (picture.shape, before.shape))
    check.near("later it has the sensor's shape", later.shape[1] / later.shape[0], 1920 / 1080, 0.01)


def other_views_go_on_without_the_lens(check, root, port):
    folder = make_folder(root, "no-bent-shaders", {})
    EXAMPLE.write(folder / "cameras")
    run = simulate(folder, port, [
        "untick Physics", "click-on Settings", "wait 0.2", WAIT_UNTIL_TRACED, "state home", "key 5", WAIT_FOR_CAMERA,
        "wait-for traced failed 20", "state wrist", *SAVE_PICTURE, "state saved", "click-on Picture quality: Studio", "wait 0.4", *SAVE_PICTURE,
        "click-on Picture quality: Traced", "key 1", WAIT_FOR_CAMERA, WAIT_UNTIL_TRACED, "state home_again", *pick_camera(PLAIN), "key 5",
        WAIT_FOR_CAMERA, WAIT_UNTIL_TRACED, "state plain", "quit",
    ], ["--style", "traced", "--size", 1280, 800, "--trace-samples", 16, *start_with(EXAMPLE, folder)], environment=dict(SO101_NO_BENT_METAL="1"))
    check.ran_clean(run)
    check("the picture is saved before the style is changed", run["saved"]["toast"].startswith("Saved screenshots/"), run["saved"]["toast"])
    instead, studio = (cv2.imread(str(path)).astype(int) for path in saved_pictures(folder))
    check.equal("the picture in Studio's look takes its place", np.abs(instead - studio).max(), 0)
    check.equal("home and the plain view are traced as before", (run["home_again"]["traced"], run["plain"]["traced"]), ("done", "done"))


def words_on_screen(state: dict) -> str: return " ".join(" ".join(text.words for text in menu_texts(state)).split())


def files_and_what_is_said(check, root, port):
    folder = make_folder(root, "files", {})
    EXAMPLE.write(folder / "cameras")
    shipped = simulate(folder, port, [
        "key 5", "wait 0.2", "click-on Settings", "wait 0.2", "state at_start", *pick_camera(EXAMPLE.name), "state picked",
        *pick_camera(PLAIN), "state back", *pick_camera(EXAMPLE.name), "click-on Picture quality: Traced", "wait 0.3", "state traced", "quit",
    ], ["--style", "studio"])
    check.ran_clean(shipped)
    at_start, picked, back = (shipped[name] for name in ("at_start", "picked", "back"))
    check.equal("it starts with the view there was before", at_start["wrist_camera"], PLAIN)
    view = [number(at_start, "view_width"), numbers(at_start, "window")[1]]
    check.equal("... which fills the view", numbers(at_start, "picture"), [0, 0, *view])
    check("the example is called one in the menu", f"{EXAMPLE.name} (example)" in words_on_screen(picked), words_on_screen(picked))
    check("... with what is published, worked out and guessed", all(
        word in words_on_screen(picked) for word in ("Published", "Worked out", "Guessed")
    ), words_on_screen(picked))
    check("... and that Studio leaves its blur out", "blur shows only in Traced" in words_on_screen(picked)
          and "blur shows only in Traced" not in words_on_screen(back) + words_on_screen(shipped["traced"]), words_on_screen(picked))
    check("... and its exposure and noise", "exposure and noise show only in Traced" in words_on_screen(picked)
          and "exposure and noise show only in Traced" not in words_on_screen(back) + words_on_screen(shipped["traced"]), words_on_screen(picked))
    check("... and in the view itself", "example camera" in picked["texts"] and "example camera" not in back["texts"])
    check.equal("the plain view comes back", numbers(back, "picture"), [0, 0, *view])

    with_everything = EXAMPLE.blurred(EXAMPLE.name, EXAMPLE.blur + FOLLOWS_LIGHT + NOISE)
    with_everything.write(folder / "with-everything")
    good = (folder / "with-everything" / f"{EXAMPLE.name}.xml").read_text()
    taken = simulate(folder, port, ["click-on Settings", "wait 0.2", "state said", "quit"], ["--style", "studio", "--wrist-cameras", folder / "with-everything"])
    check("the file is fine before the test breaks it", "left out" not in words_on_screen(taken["said"]), words_on_screen(taken["said"]))
    broken = {
        "no number": good.replace('fx="1170.54"', 'fx="wide"'), "a name that is not known": good.replace("<picture ", '<picture colour="1" '),
        "no lens": good.replace("<lens ", "<glass "), "a middle outside": good.replace('cx="959.5"', 'cx="5000"'),
        "a comma in a number": good.replace('k1="-0.132518"', 'k1="-0,132518"'), "a unit": good.replace('z="0.01"', 'z="10mm"'),
        "a misspelled attribute": good.replace('example="yes"', 'example="yes" nmae="x"'),
        "an element that is not known": good.replace("<picture ", "<blur/><picture "),
        "only a space for a number": good.replace('k1="-0.132518"', 'k1=" "'),
        "something in the lens": good.replace('k4="0.0"/>', 'k4="0.0"><blur/></lens>'),
        "a note with a name": good.replace("<note>", '<note by="me">'),
        "two lenses": good.replace("<place ", '<lens model="pinhole" fx="999" fy="999" cx="900" cy="500"/><place '),
        "a picture of no size": re.sub(r'width="[^"]+"', 'width="0"', good), "cut off": good[:200],
        "an aperture without its focal length": re.sub(r' focal_length_mm="[^"]+"', "", good),
        "an aperture of no size": re.sub(r'f_number="[^"]+"', 'f_number="0"', good),
        "sharp behind the lens": re.sub(r'sharp_at_metres="[^"]+"', 'sharp_at_metres="-1"', good),
        "sharp beyond all numbers": re.sub(r'sharp_at_metres="[^"]+"', 'sharp_at_metres="1e100"', good),
        "a shutter open for no time to speak of": re.sub(r'open_seconds="[^"]+"', 'open_seconds="1e-60"', good),
        "a shutter that never opens": re.sub(r'open_seconds="[^"]+"', 'open_seconds="0"', good),
        "a shutter in milliseconds": re.sub(r'open_seconds="[^"]+"', 'open_seconds="16.7"', good),
        "an exposure of no known mode": good.replace('mode="automatic"', 'mode="clever"'),
        "a fixed exposure with a range": good.replace('mode="automatic"', 'mode="fixed" times="1"'),
        "a range that is upside down": re.sub(r'least_times="[^"]+"', 'least_times="30"', good),
        "an aim beyond white": re.sub(r'aims_at_grey="[^"]+"', 'aims_at_grey="255"', good),
        "an exposure that settles in no time": re.sub(r'settles_in_seconds="[^"]+"', 'settles_in_seconds="0"', good),
        "two exposures": good.replace("<exposure ", '<exposure mode="fixed" times="1"/><exposure '),
        "noise without electrons": re.sub(r' electrons_at_white="[^"]+"', "", good),
        "noise of less than nothing": re.sub(r'own_electrons="[^"]+"', 'own_electrons="-1"', good),
        "a gain of nothing": re.sub(r'gain="[^"]+"', 'gain="0"', good),
        "half a seed": re.sub(r'seed="[^"]+"', 'seed="0.5"', good),
        "two shutters": good.replace("<shutter ", '<shutter open_seconds="0.01"/><shutter '),
        "another model": good.replace('"fisheye"', '"mirror"'), "a lens that folds back": good.replace('k1="-0.132518"', 'k1="-0.9"'),
    }
    for n, (what, text) in enumerate(broken.items()):
        check(f"{what}: the test did break the file", text != good)
        cameras = folder / f"broken{n}"
        cameras.mkdir()
        (cameras / "camera.xml").write_text(text)
        run = simulate(folder, port, ["click-on Settings", "wait 0.2", "state said", "quit"], ["--style", "studio", "--wrist-cameras", cameras])
        check.ran_clean(run)
        check(f"{what}: the menu says that the file is left out", "camera.xml is left out" in words_on_screen(run["said"]),
              words_on_screen(run["said"]))
        check.equal(f"{what}: the plain view is there", run["said"]["wrist_camera"], PLAIN)
    none = simulate(folder, port, ["click-on Settings", "wait 0.2", "state said", "quit"], ["--style", "studio", "--wrist-cameras", folder / "nowhere"])
    check("without files there is nothing to choose", "Wrist camera" not in words_on_screen(none["said"]), words_on_screen(none["said"]))
    unknown = simulate(folder, port, ["quit"], ["--wrist-camera", "My camera"])
    check("a name that no file has is an error that lists the names", unknown.code == 1 and EXAMPLE.name in unknown.err, unknown.err)


def in_linear_light(picture: np.ndarray) -> np.ndarray: return (picture.astype(float) / 255) ** 2.2


def through_an_opening(picture: np.ndarray, pixels_across: float) -> np.ndarray:
    fine, reach = 8, math.ceil(pixels_across / 2) + 1
    down, across = np.mgrid[-reach:reach + 1:1 / fine, -reach:reach + 1:1 / fine] + 0.5 / fine - 0.5
    disc = (np.hypot(down, across) < pixels_across / 2).astype(float)
    kernel = disc.reshape(2 * reach + 1, fine, 2 * reach + 1, fine).sum((1, 3))
    return 255 * cv2.filter2D(in_linear_light(picture), -1, kernel / kernel.sum()) ** (1 / 2.2)


def a_ball_out_of_focus_is_as_wide_as_the_file_says(check, root, port):
    metres_across, sharp_at = 0.0028 / 2.3, 0.05
    sharp = Camera("Sharp", "pinhole", (1920, 1080), (1200.0, 1200.0), (959.5, 539.5), (0.0, 0.0, 0.0, 0.0), CLEAR_OF_THE_ARM)
    soft = sharp.blurred("Soft", f'<aperture f_number="2.3" focal_length_mm="2.8" sharp_at_metres="{sharp_at}"/>')
    folder, before, _ = world_with_points(root, "soft", port, sharp)
    soft.write(folder / "cameras")
    check.ran_clean(before)
    scene = [*open_and_wait("points"), "untick Physics", POSE, "key 5", "click-on Settings", "wait 0.3"]
    pictures = {}
    for what, environment in (("finished", {}), ("quick", dict(SO101_FAIL_METAL="r1+"))):
        wait = [WAIT_UNTIL_TRACED] if what == "finished" else ["wait 2"]
        own = make_folder(root, f"soft-{what}", {})
        run = simulate(folder, port, [
            *scene, *wait, "state sharp", *SAVE_PICTURE, *pick_camera(soft.name), *wait, "state soft", *SAVE_PICTURE, "quit",
        ], ["--style", "traced", "--size", 1800, 1000, "--trace-samples", 256, "--screenshots", own / "shots", *start_with(sharp, folder)],
            environment=environment)
        check.ran_clean(run)
        check.equal(f"{what}: that is the kind of picture", run["soft"]["traced"], "done" if what == "finished" else "refining")
        pictures[what] = [cv2.imread(str(path)) for path in saved_pictures(own)]
    for what, (clear, blurred) in pictures.items():
        height, width = clear.shape[:2]
        formula = sharp.focal[0] * width / sharp.size[0] * metres_across * abs(1 / METRES_AWAY - 1 / sharp_at)
        around = int(0.012 / METRES_AWAY * sharp.focal[0] * width / sharp.size[0])
        middle = slice(height // 2 - around, height // 2 + around), slice(width // 2 - around, width // 2 + around)
        off = {}
        for times in (0, 0.5, 0.75, 1, 1.33, 2):
            wanted = through_an_opening(clear, times * formula) if times else clear.astype(float)
            off[times] = float(np.sqrt(((wanted - blurred)[middle] ** 2).mean()))
        check.equal(f"{what}: of all openings the file's own fits best", min(off, key=off.get), 1)
        check(f"{what}: ... and fits well", off[1] < 0.5 * off[0], off)


SETTLES_SECONDS = 0.15
AIM = 110
MOST_LEVELS_LEFT_ALONE = 4
MOST_LEVELS_APART = 2 * MOST_LEVELS_LEFT_ALONE
FOLLOWS_LIGHT = f'<exposure mode="automatic" least_times="0.05" most_times="20" aims_at_grey="{AIM}" settles_in_seconds="{SETTLES_SECONDS}"/>'
NOISE = '<noise electrons_at_white="1500" own_electrons="8" gain="1" seed="3"/>'
WITH_SENSOR = EXAMPLE.blurred("With a sensor", FOLLOWS_LIGHT + NOISE)
SLOW_EYE = EXAMPLE.blurred("Slow eye", FOLLOWS_LIGHT.replace(f'seconds="{SETTLES_SECONDS}"', 'seconds="0.5"'))
HARDLY_FOLLOWS = EXAMPLE.blurred("Hardly follows", FOLLOWS_LIGHT.replace(f'seconds="{SETTLES_SECONDS}"', 'seconds="60"'))
VERY_NOISY = EXAMPLE.blurred("Very noisy", FOLLOWS_LIGHT + NOISE.replace('"1500"', '"100"'))
fixed_exposure = lambda times: EXAMPLE.blurred(f"Fixed at {times}", f'<exposure mode="fixed" times="{times}"/>')
OTHER_LIGHTS = "Studio", "Desk lamp", "Room"


def without_bars(picture: np.ndarray) -> np.ndarray:
    height, width = picture.shape[:2]
    shown = round(width * EXAMPLE.size[1] / EXAMPLE.size[0])
    bar = max(0, (height - shown) // 2 + 1)
    return picture[bar:height - bar]


def patches_of(picture: np.ndarray) -> np.ndarray: return cv2.resize(picture.astype(np.float32), (16, 9), interpolation=cv2.INTER_AREA)


def patches(picture: pathlib.Path) -> np.ndarray: return patches_of(cv2.imread(str(picture)))


def grey_of(picture: pathlib.Path) -> float: return float(cv2.imread(str(picture), cv2.IMREAD_GRAYSCALE).mean())


def patches_off(a: np.ndarray, b: np.ndarray) -> float: return float(np.abs(a - b).mean())


def world_with_two_arms(root, name: str) -> pathlib.Path:
    block = part_xml("block", "box", (0.05, 0.05, 0.05), (0.2, 0.0, 0.03), anchored=True)
    folder = make_world(root, name, {ONE: ("",), TWO: ("",)}, things=[block])
    for camera in (WITH_SENSOR, SLOW_EYE): camera.write(folder / "cameras")
    return folder


def exposure_is_right_in_any_order(check, root, port):
    folder, cameras = world_with_two_arms(root, "light-orders"), (WITH_SENSOR.name, SLOW_EYE.name)
    actions = ["next light", "next camera", "key for the wrist", "key for home", "play or pause"]
    order = every_order_of_three(len(actions), random.Random(ORDERS))
    light = camera = arm = 0
    wrist, paused, holds_old_light = True, False, False
    begin = [*open_and_wait("arms"), "click-on Settings", "wait 0.2"]
    to_wrist_of = lambda arm: ["key 5", "wait 0.2"] * (arm + 1)
    steps, taken = [*begin, *to_wrist_of(0), "click-on Play physics", "wait-for physics playing 30", "wait 2.5"], []
    for action in (actions[n] for n in order):
        if action == "next light":
            light = (light + 1) % len(OTHER_LIGHTS)
            steps += pick_light(OTHER_LIGHTS[light])
            holds_old_light = holds_old_light or wrist and paused
        elif action == "next camera":
            camera = 1 - camera
            steps += pick_camera(f"{cameras[camera]} (example)")
        elif action == "key for the wrist":
            arm, wrist = 1 - arm if wrist else arm, True
            steps += ["key 5", WAIT_FOR_CAMERA]
        elif action == "key for home":
            wrist = False
            steps += ["key 1", WAIT_FOR_CAMERA]
        else:
            paused = not paused
            steps.append("key space")
        if action in ("next camera", "key for the wrist", "key for home") or not paused: holds_old_light = False
        taken.append((light, arm, wrist, holds_old_light))
        settles = 1.2 if wrist and not paused and action in ("next light", "play or pause") and camera == 1 else 0.5
        steps += [f"wait {settles}", f"state {len(taken)}", "key p", "wait 0.15"]
    args = ["--style", "traced", "--size", 1000, 860, "--trace-samples", 8]
    run = simulate(folder, port, [*steps, "quit"], [*args, *start_with(WITH_SENSOR, folder)], timeout=420)
    check.ran_clean(run)
    seen = [patches(path) for path in saved_pictures(folder)]
    check.equal("there is a picture for each action", len(seen), len(taken))

    def taken_afresh(config: tuple) -> np.ndarray:
        light, arm = config
        own = make_folder(root, f"fresh-light-{light}-{arm}", {})
        run = simulate(folder, free_port(), [
            *begin, *pick_light(OTHER_LIGHTS[light]), *to_wrist_of(arm), "click-on Play physics", "wait-for physics playing 30", "wait 2.5", "key p",
            "wait 0.5", "quit",
        ], [*args, "--screenshots", own / "shots", *start_with(WITH_SENSOR, folder)])
        check.ran_clean(run)
        return patches(saved_pictures(own)[0])

    kinds = list(itertools.product(range(len(OTHER_LIGHTS)), range(2)))
    with ThreadPoolExecutor(3) as several:
        afresh = dict(zip(kinds, several.map(taken_afresh, kinds)))
    off = {n: patches_off(picture, afresh[light, arm]) for n, (picture, (light, arm, wrist, _)) in enumerate(zip(seen, taken), 1) if wrist}
    held = {n: value for n, value in off.items() if taken[n - 1][3]}
    settled = {n: value for n, value in off.items() if n not in held}
    wrong = {n: (round(value, 1), taken[n - 1]) for n, value in settled.items() if value > MOST_LEVELS_APART}
    check("in every order, the picture is as bright as that of a program just started", not wrong, wrong)
    check("only other light in a pause leaves it as it was exposed, until the pause ends or the view starts anew", held and max(held.values()) > 10, held)


def a_paused_picture_keeps_its_noise(check, root, port):
    folder = make_folder(root, "still", {})
    for camera in (WITH_SENSOR, HARDLY_FOLLOWS.blurred("Hardly follows, with noise", HARDLY_FOLLOWS.blur + NOISE)): camera.write(folder / "cameras")
    run = simulate(folder, port, [
        "untick Physics", POSE, "key 5", "click-on Settings", "wait 1", WAIT_UNTIL_TRACED, *SAVE_PICTURE, "wait 1", *SAVE_PICTURE,
        "pose 0 -40 30 40 20 0.51", "wait 0.5", POSE, "wait 1", WAIT_UNTIL_TRACED, *SAVE_PICTURE,
        "tick Physics", "click-on Play physics", "wait-for physics playing 30", "wait 2.5", *SAVE_PICTURE, *SAVE_PICTURE,
        *pick_camera("Hardly follows, with noise (example)"), "wait 1", "state picked",
        "click-on View", "click-on Light: Desk lamp", "wait 0.5", "key space", "wait-for physics paused 5", WAIT_UNTIL_TRACED, *SAVE_PICTURE, "wait 1", *SAVE_PICTURE,
        "key 1", WAIT_FOR_CAMERA, "key 5", WAIT_FOR_CAMERA, "wait 0.5", WAIT_UNTIL_TRACED, *SAVE_PICTURE, "quit",
    ], ["--style", "traced", "--size", 1000, 860, "--trace-samples", 32, *start_with(WITH_SENSOR, folder)])
    check.ran_clean(run)
    first, later, moved_since, playing, still_playing, paused, still_paused, anew = (cv2.imread(str(path)).astype(float) for path in saved_pictures(folder))
    check("as long as nothing moves the picture stays the same", np.array_equal(first, later), np.abs(first - later).max())
    differs = float((first - moved_since).std())
    check("another picture of the same thing has other noise", 1.5 < differs < 12, differs)
    differs = float((playing - still_playing).std())
    check("while physics plays, the noise goes on even if nothing moves", 1.5 < differs < 12, differs)
    check("the slow camera is picked", "Hardly follows, with noise" in words_on_screen(run["picked"]), words_on_screen(run["picked"]))
    check("the pause came while the exposure was on its way", paused.mean() < anew.mean() - 6, (paused.mean(), anew.mean()))
    check("a picture in a pause stays the same, even then", np.array_equal(paused, still_paused), np.abs(paused - still_paused).max())


def noise_goes_on_only_while_something_plays(check, root, port):
    still = at_even_speed([(1, [0, *HAND_OVER_TABLE]), (9, [0, *HAND_OVER_TABLE])])
    folder = make_world(root, "something-plays", {ONE: ("recording", "still")}, {"still": still})
    WITH_SENSOR.write(folder / "cameras")
    twice = ["key p", "wait 0.5", "key p", "wait 0.5"]
    run = simulate(folder, port, [
        *open_and_wait("arms"), f"click-on {ONE}", "key 5", WAIT_FOR_CAMERA, *PLAY_WITHOUT_PHYSICS, "wait 1",
        "click-on Workspace", "wait 0.1", "click-on Record the world", "wait 0.6", "state records", *twice, "click-on Stop and save the world", "wait 0.4",
        "click-on Reset", "wait 0.3", "click-on Play physics", "wait 1", "state plays", *twice, "wait-for jobs_going 0 15", "wait 0.5", WAIT_UNTIL_TRACED, "state over", *twice, "quit",
    ], ["--style", "traced", "--size", 1000, 860, "--trace-samples", 32, *start_with(WITH_SENSOR, folder)])
    check.ran_clean(run)
    check("the recording plays at first and then is over, without physics",
          [(run[name]["physics"], run[name]["jobs_going"]) for name in ("records", "plays", "over")] == [("off", "1"), ("off", "1"), ("off", "0")])
    pictures = [cv2.imread(str(path)).astype(float) for path in saved_pictures(folder)]
    changes = [float((a - b).std()) for a, b in zip(pictures[::2], pictures[1::2])]
    check("the noise goes on while a recording plays, also while the world is recorded", min(changes[:2]) > 1.5, changes)
    check("the picture is finished and stands still when the recording is over", changes[2] == 0, changes)


def a_fixed_exposure_stays_as_it_is(check, root, port):
    folder, times = make_folder(root, "fixed", {}), (0.25, 1, 4)
    usual = EXAMPLE.blurred("Usual", "")
    for camera in (usual, *map(fixed_exposure, times)): camera.write(folder / "cameras")
    each = lambda name: [*pick_camera(f"{name} (example)"), "wait 1", WAIT_UNTIL_TRACED, *SAVE_PICTURE]
    names = [usual.name, *(fixed_exposure(time).name for time in times)]
    in_all = [step for name in names for step in each(name)]
    run = simulate(folder, port, ["untick Physics", POSE, "key 5", "click-on Settings", "wait 0.5", *in_all, *pick_light("Desk lamp"), *in_all, "quit"],
                   ["--style", "traced", "--size", 1000, 860, "--trace-samples", 32, *start_with(usual, folder)], timeout=240)
    check.ran_clean(run)
    pictures = [cv2.imread(str(path)).astype(float) for path in saved_pictures(folder)]
    for light, (without, low, one, high) in {"Studio": pictures[:4], "Desk lamp": pictures[4:]}.items():
        check(f"{light}: an exposure of 1 gives the same picture as none", np.array_equal(without, one), np.abs(without - one).max())
        check(f"{light}: a lower one is darker and a higher one brighter", low.mean() + 20 < one.mean() < high.mean() - 20, (low.mean(), one.mean(), high.mean()))
    fell = [float(studio.mean() - lamp.mean()) for studio, lamp in zip(pictures[:4], pictures[4:])]
    check("it doesn't make up for less light", min(fell) > 8, fell)


def a_jump_or_the_end_of_a_replay_starts_the_exposure_anew(check, root, port):
    folder = make_world(root, "anew", {ONE: ("recording", "swings")}, {"swings": at_even_speed(swings(6))})
    HARDLY_FOLLOWS.write(folder / "cameras")
    picture = ["wait 0.8", "key p", "wait 0.3"]
    run = simulate(folder, port, [
        *open_and_wait("arms"), f"click-on {ONE}", "key 5", "wait 0.5", "click-on Workspace", "wait 0.1", "click-on Record the world", "wait 5",
        "click-on Stop and save the world", "wait 0.4", "click-on Reset", "wait 0.3",
        "click-on Workspace", "wait 0.1", "click-on take-01", "wait 0.1", "click-on Replay", "wait-for recorded_world replay 10", "wait 2",
        "key space", "click-on View", "wait 0.1", "click-on Light: Desk lamp", *picture, "state dim", "seek 0.1", *picture, "state jumped",
        "click-on Light: Studio", *picture, "click-on Reset", "wait-for recorded_world none 10", *picture, "state ended", "quit",
    ], ["--style", "traced", "--size", 1000, 860, "--trace-samples", 8, *start_with(HARDLY_FOLLOWS, folder)], timeout=240)
    check.ran_clean(run)
    seconds = [number(run[state], "physics_seconds") for state in ("dim", "jumped")]
    check("the replay jumped back", seconds[1] < 1 < seconds[0], seconds)
    dim, jumped, bright, ended = (grey_of(path) for path in saved_pictures(folder))
    check("other light in a pause leaves it as it was", dim < jumped - 15 and bright > ended + 10, (dim, jumped, bright, ended))
    check("after a jump it is right at once", abs(jumped - AIM) < 15, jumped)
    check("back in the own world it is right at once", run["ended"]["picture"] == run["dim"]["picture"] and abs(ended - AIM) < 15, ended)


def frames_of(film: pathlib.Path) -> list:
    video, frames = cv2.VideoCapture(str(film)), []
    while (read := video.read())[0]: frames.append(without_bars(read[1]).astype(float))
    return frames


def films_of_one_recording_are_equally_bright(check, root, port):
    white = part_xml("white", "box", (0.3, 0.12, 0.002), (0.2, 0.15, 0.03), anchored=True).replace('strength="0.65" brightness="0.8"', 'strength="0" brightness="1"')
    folder = make_world(root, "filmed-twice", {ONE: ("recording", "swings")}, {"swings": at_even_speed(swings(6))}, things=[white])
    write_scene(folder, "still", [white])
    for camera in (WITH_SENSOR, VERY_NOISY): camera.write(folder / "cameras")
    record = lambda seconds: [
        "key 5", "wait 0.5", "click-on Workspace", "wait 0.1", "click-on Record the world", f"wait {seconds}", "click-on Stop and save the world", "wait 0.4",
        "click-on Reset", "wait 0.3",
    ]
    film = lambda take: ["click-on Workspace", "wait 0.1", f"click-on {take}", "wait 0.1", "click-on Save as video", "wait-for recorded_world film 10",
                         "wait-for recorded_world none 100", "wait 1"]
    for camera, steps in (
        (WITH_SENSOR, [*open_and_wait("arms"), f"click-on {ONE}", *record(1.6), *film("take-01"), *film("take-01")]),
        (VERY_NOISY, [*open_and_wait("still"), *record(0.6), *film("take-01")]),
    ):
        args = ["--style", "traced", "--size", 800, 500, "--trace-samples", 8, *start_with(camera, folder)]
        check.ran_clean(simulate(folder, port, [*steps, "quit"], args, timeout=200))
    shown = [frames_of(path) for path in sorted((folder / "videos").glob("*.mp4"), key=lambda film: film.stat().st_mtime)]
    check.equal("there are three films, and two are equally long", (len(shown), len(shown[0]) == len(shown[1])), (3, True))
    *films, still = [np.array([patches_of(frame).mean() for frame in frames]) for frames in shown]
    check("there is something to see", min(len(films[0]), 3 * len(still)) > 60, (len(films[0]), len(still)))
    apart = np.abs(films[0] - films[1])
    check("each picture is as bright in one as in the other", apart.max() < MOST_LEVELS_LEFT_ALONE, apart.round(2))
    changes = [float(np.abs(a - b).mean()) for a, b in zip(shown[2], shown[2][1:])]
    check("the noise goes on in a film in which nothing moves", min(changes) > 1, np.round(changes, 2))
    check("they are as bright as the file says", np.abs(films[0] - AIM).max() < 12, (films[0].min(), films[0].max()))
    check("where nothing moves, it begins as bright as it ends", np.abs(still - still[-1]).max() < 1.5, still[::6].round(1))
    check("none begins with a jump", max(np.abs(np.diff(film[:20])).max() for film in films) < 1.5, films[0][:20].round(1))


HAND_OVER_TABLE = -30, 20, 80, 0, 0.5
SWING_SECONDS = 1.5


def swings(seconds: int) -> list:
    way = [(1, [-35, *HAND_OVER_TABLE])]
    return [*way, *[(SWING_SECONDS, [35 if n % 2 == 0 else -35, *HAND_OVER_TABLE]) for n in range(round(seconds / SWING_SECONDS))]]


def at_even_speed(way: list) -> list:
    samples, began = [(1000.0, to_radians(way[0][1]))], 1000.0
    for (_, before), (seconds, to) in zip(way, way[1:]):
        before, goal = to_radians(before), to_radians(to)
        samples += [
            (began + k / 120, [a + k / (seconds * 120) * (b - a) for a, b in zip(before, goal)]) for k in range(1, round(seconds * 120) + 1)
        ]
        began += seconds
    return samples


def how_sharp(picture: pathlib.Path) -> float:
    grey = cv2.GaussianBlur(cv2.imread(str(picture), cv2.IMREAD_GRAYSCALE).astype(float), (0, 0), 1.5)
    above_the_fingers = grey[:grey.shape[0] // 3]
    return float(np.abs(np.diff(above_the_fingers, axis=1)).mean())


def only_what_moves_smears_in_any_order(check, root, port):
    cubes = [
        part_xml(f"cube{metres}-{n}", "box", (0.012, 0.012, 0.012), (metres * math.cos(turn), metres * math.sin(turn), 0.03), anchored=True)
        for metres in (0.2, 0.24, 0.28, 0.32) for n, turn in enumerate(np.radians(np.arange(-70, 71, 7)))
    ]
    folder = make_world(root, "swings", {ONE: ("recording", "swings")}, {"swings": at_even_speed(swings(60))}, things=cubes)
    still = Camera("Quick shutter", "pinhole", (1280, 720), (800.0, 800.0), (639.5, 359.5), (0.0, 0.0, 0.0, 0.0), EXAMPLE.place)
    slow = still.blurred("Slow shutter", '<shutter open_seconds="0.15"/>')
    for camera in (still, slow): camera.write(folder / "cameras")
    actions = ["play or pause", "next camera", "wrist or home"]
    order = every_order_of_three(len(actions), random.Random(ORDERS))
    steps = [*open_and_wait("arms"), "untick Physics", "click-on Settings", "key 5", "wait 1"]
    plays, slow_shutter, wrist, taken = False, False, True, []
    for action in (actions[n] for n in order):
        if action == "play or pause":
            plays = not plays
            steps.append("key space")
        elif action == "next camera":
            slow_shutter = not slow_shutter
            steps += pick_camera(slow.name if slow_shutter else still.name)
        else:
            wrist = not wrist
            steps += [f"key {5 if wrist else 1}", WAIT_FOR_CAMERA]
        taken.append((plays, slow_shutter, wrist))
        steps += ["wait 0.4", f"state {len(taken)}", "key p", "wait 0.3"]
    run = simulate(folder, port, [*steps, "quit"], ["--style", "traced", "--size", 1000, 640, *start_with(still, folder)], timeout=300)
    check.ran_clean(run)
    sharpness = [how_sharp(path) for path in saved_pictures(folder)]
    check.equal("there is a picture for each action", len(sharpness), len(taken))

    def turns_round(at: int) -> bool:
        from_state_to_picture = 0.25
        return not 0.03 < (number(run[str(at)], "jobs_at") + from_state_to_picture) % SWING_SECONDS < SWING_SECONDS - 0.15

    seen = {(kind, smears): [] for kind in ("wrist", "home") for smears in (True, False)}
    for n, (sharp, (plays, slow_shutter, wrist)) in enumerate(zip(sharpness, taken), 1):
        if not (plays and turns_round(n)): seen["wrist" if wrist else "home", plays and slow_shutter].append(sharp)
    smeared, clear = seen["wrist", True], seen["wrist", False]
    check("all kinds were seen", min(map(len, seen.values())) > 1, seen)
    check("with a slow shutter all smears while the arm moves, and only then", max(smeared) < 0.7 * min(clear), (smeared, clear))
    check("the view from home stays as sharp", min(seen["home", True]) > 0.95 * min(seen["home", False]), seen)


SCENARIOS = [
    in_any_order, points_of_the_example, points_of_a_lens_off_centre, points_of_a_barrel, points_before_the_picture_is_finished,
    points_from_an_arm_that_stands_loose, the_ball_of_the_gripper, two_arms_leave_no_trail, films_show_no_mix_of_two_arms,
    files_and_what_is_said, pictures_taken_before_the_lens_is_ready, other_views_go_on_without_the_lens,
    a_ball_out_of_focus_is_as_wide_as_the_file_says, only_what_moves_smears_in_any_order, exposure_is_right_in_any_order,
    a_paused_picture_keeps_its_noise, noise_goes_on_only_while_something_plays, a_fixed_exposure_stays_as_it_is, a_jump_or_the_end_of_a_replay_starts_the_exposure_anew, films_of_one_recording_are_equally_bright,
]


if __name__ == "__main__":
    sys.exit(run_in_turns([chosen_scenarios(SCENARIOS)], "wrist-camera"))
