#!/usr/bin/env python3

import itertools
import math
import pathlib
import sys
import xml.etree.ElementTree

import cv2
import numpy as np

from camera import Eye, camera_in_gripper_axes, largest_difference
from menu_state import number, numbers
from menu_steps import WAIT_FOR_CAMERA
from scene_files import FLOOR_METRES, open_and_wait, part_xml, write_scene
from simulator_run import HERE, chosen_scenarios, make_folder, run_in_turns, simulate
from test_traced import WAIT_UNTIL_TRACED, environment_variables

OWN_CAMERAS = HERE / "wrist_cameras"
EXAMPLE_FILE = OWN_CAMERAS / "innomaker-u20cam-1080p-s1.xml"
CLEAR_OF_THE_ARM = {
    "x": 0.03, "y": -0.16, "z": 0.02, "look_x": 0.05, "look_y": -1.0, "look_z": -0.1, "up_x": 0.1, "up_y": 0, "up_z": -1,
}
POSE = "pose 0 -40 30 40 20 0.5"


class Camera:
    def __init__(self, name, model, size, focal, middle, bending, place, example="no"):
        self.name, self.model, self.size, self.focal, self.middle = name, model, size, focal, middle
        self.bending, self.place, self.example = bending, place, example

    def write(self, folder: pathlib.Path) -> None:
        folder.mkdir(exist_ok=True)
        numbers_of = lambda names, values: " ".join(f'{name}="{float(value)!r}"' for name, value in zip(names, values))
        (folder / f"{self.name}.xml").write_text(
            f'<wrist_camera name="{self.name}" example="{self.example}"><note>Made up for a test.</note>'
            f'<picture {numbers_of(("width", "height"), self.size)}/>'
            f'<lens model="{self.model}" {numbers_of(("fx", "fy", "cx", "cy"), (*self.focal, *self.middle))} '
            f'{numbers_of(("k1", "k2", "k3", "k4"), self.bending)}/>'
            f'<place {numbers_of(self.place, self.place.values())}/></wrist_camera>\n'
        )

    def at(self, place: dict):
        return Camera(self.name, self.model, self.size, self.focal, self.middle, self.bending, place, self.example)

    def matrix(self) -> np.ndarray:
        return np.array([[self.focal[0], 0, self.middle[0]], [0, self.focal[1], self.middle[1]], [0, 0, 1.0]])

    def shares(self, in_camera: np.ndarray) -> np.ndarray:
        points, still = np.asarray(in_camera, float).reshape(-1, 1, 3), np.zeros(3)
        if self.model == "fisheye":
            pixels, _ = cv2.fisheye.projectPoints(points, still, still, self.matrix(), np.array(self.bending, float))
        else:
            k1, k2, k3, k4 = self.bending
            pixels, _ = cv2.projectPoints(points, still, still, self.matrix(), np.array([k1, k2, 0, 0, k3, k4, 0, 0]))
        return (pixels.reshape(-1, 2) + 0.5) / np.array(self.size, float)

    def way_through(self, share) -> np.ndarray:
        pixel = (np.array(share, float) * self.size - 0.5).reshape(1, 1, 2)
        if self.model == "fisheye":
            x, y = cv2.fisheye.undistortPoints(pixel, self.matrix(), np.array(self.bending, float)).ravel()
        else:
            k1, k2, k3, k4 = self.bending
            most = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 500, 1e-12)
            x, y = cv2.undistortPointsIter(
                pixel, self.matrix(), np.array([k1, k2, 0, 0, k3, k4, 0, 0]), None, None, most,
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
        root.get("example"),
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


def world_with_points(root, name: str, port, camera: Camera, more=()) -> tuple:
    folder = make_folder(root, name, {})
    camera.write(folder / "cameras")
    write_scene(folder, "empty", [])
    before = simulate(folder, port, [
        *open_and_wait("empty"), "untick Physics", POSE, "key 5", "wait 0.3", "state before", "quit",
    ], ["--style", "studio", *start_with(camera, folder)])
    in_camera = METRES_AWAY * np.array([camera.way_through(share) for share in GRID])
    places = in_room(before["before"], in_camera)
    write_scene(folder, "points", [*(magenta_ball(f"p{n}", place) for n, place in enumerate(places)), *more])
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

    opened = [*open_and_wait("points"), "untick Physics", POSE, "key 5", "click-on View", "wait 0.3"]
    run = simulate(folder, port, [
        *opened, "click-on Style: Studio", "wait 0.4", "state studio", "shot studio", *SAVE_PICTURE,
        "resize 900 900", "wait 0.6", "state small", "shot small", *SAVE_PICTURE,
        "resize 1800 1000", "click-on Style: Traced", "wait 0.3", WAIT_UNTIL_TRACED, "state finished", "shot finished", *SAVE_PICTURE,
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
        with environment_variables(SO101_FAIL_METAL="r1+"):
            run = simulate(folder, port, [
                *open_and_wait("points"), "untick Physics", POSE, "key 5", "wait 1.5", "state early", *SAVE_PICTURE,
                "quit",
            ], ["--style", "traced", "--size", 1800, 1000, *start_with(camera, folder)])
        check.ran_clean(run)
        state = run["early"]
        check.equal(f"{camera.name}: this is no finished picture", state["traced"], "refining")
        off = pixels_off(camera, in_camera_axes(state, places), saved_pictures(folder)[0])
        says_points_are_right(check, camera.name, off)


TOGETHER = [points_of_the_example, points_of_a_lens_off_centre, points_of_a_barrel]
ALONE_AS_THE_CHIP_FAILS = [points_before_the_picture_is_finished]
SCENARIOS = [*TOGETHER, *ALONE_AS_THE_CHIP_FAILS]


if __name__ == "__main__":
    chosen = chosen_scenarios(SCENARIOS)
    sys.exit(run_in_turns([[s for s in chosen if s in turn] for turn in (TOGETHER, ALONE_AS_THE_CHIP_FAILS)], "wrist-camera"))
