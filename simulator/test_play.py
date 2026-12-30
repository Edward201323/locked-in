#!/usr/bin/env python3
"""Physics in the real program: Play, Pause, Step and Reset, and how the parts of a scene move then. Needs no arm; about two minutes.

    python simulator/test_play.py             # everything
    python simulator/test_play.py moon ice    # only the scenarios whose name contains one of these
    python simulator/test_play.py -v          # list every check

Works like test_menu.py, and borrows its folders and --do runner. The scenes are written here as files, so that every size is known, and opened from
the menu. `state` tells where each part is on screen (places=, exact) next to where it was placed (parts=).
"""
import math
import os
import pathlib
import re
import struct
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_menu as M  # noqa: E402

os.environ["SO101_HIDDEN"] = "1"
FLOOR = -0.032400259705825822  # metres, as every new scene has it
EARTH, MOON = 9.8, 1.6
PICTURE = 1 / 60  # seconds
STEP = 1 / 240  # seconds the physics goes on at once
MATERIALS = {"Plastic": (620, 0.4, 0.3), "Wood": (700, 0.45, 0.4), "Metal": (7850, 0.35, 0.5), "Rubber": (1100, 0.9, 0.75), "Ice": (917, 0.03, 0.05)}
TABLE_TOP = 0.03  # metres above the floor


class Place:
    """Where a part is on screen: its middle in metres and its axes in the room."""

    def __init__(self, text: str):
        self.words = text
        middle, turn = text.split(":")
        self.x, self.y, self.z = (float(word) / 100 for word in middle.split())
        numbers = [float(word) for word in turn.split()]
        self.rows = [numbers[0:3], numbers[3:6], numbers[6:9]]

    def __eq__(self, other): return self.words == other.words

    def __repr__(self): return f"({self.x:.4f}, {self.y:.4f}, {self.z:.4f})"

    def of(self, x: float, y: float, z: float) -> tuple:
        """Where a point of the part is in the room."""
        return tuple(at + row[0] * x + row[1] * y + row[2] * z for at, row in zip((self.x, self.y, self.z), self.rows))

    def upright(self) -> float:
        """How many degrees its own z axis leans."""
        return math.degrees(math.acos(max(-1, min(1, self.rows[2][2]))))

    def from_(self, other) -> float:
        return math.dist((self.x, self.y, self.z), (other.x, other.y, other.z))


def places(state: dict) -> dict:
    return {name: Place(rest) for name, _, rest in (text.partition(":") for text in state["places"].split("|"))}


def seconds(state: dict) -> float:
    return M.number(state, "physics_seconds")


def part(name, shape, size, at, turn=(0, 0, 0), material="Plastic", anchored=False, file=None) -> str:
    """A part of a scene file. `at` is its place on the ground and how high its lowest point is above the floor."""
    density, friction, bounce = MATERIALS[material]
    yes = lambda so: "true" if so else "false"
    return (f'<part name="{name}" shape="{shape}" x="{at[0]!r}" y="{at[1]!r}" up="{at[2]!r}" turn_x="{turn[0]!r}" turn_y="{turn[1]!r}" turn_z="{turn[2]!r}" ' + (f'file="{file}" ' if file else "") +
            f'width="{size[0]!r}" depth="{size[1]!r}" height="{size[2]!r}" keep_proportions="false" painted="true" hue="0.58" strength="0.65" brightness="0.8" '
            f'anchored="{yes(anchored)}" density="{density}" friction="{friction}" bounce="{bounce}" look="{material}"/>')


TABLE = part("table", "table", (0.52, 0.40, TABLE_TOP), (0.09, 0.0, 0.0), material="Wood", anchored=True)
ARM = '<part name="SO-101" shape="so101" x="0" y="0" up="0.03" turn_x="0" turn_y="0" turn_z="0" follows_arm="true"/>'


def write_scene(folder: pathlib.Path, name: str, parts: list, gravity=EARTH, usual=(ARM, TABLE)) -> pathlib.Path:
    file = folder / "scenes" / name / "scene.xml"
    file.parent.mkdir(parents=True, exist_ok=True)
    file.write_text(f'<scene version="3" floor="{FLOOR!r}" gravity="{gravity!r}">\n<view x="0.9" y="-1.1" z="0.6" heading="126" pitch="-22" table_grid="false"/>\n' + "\n".join([*usual, *parts]) + "\n</scene>\n")
    return file


def open_scene(name: str) -> list[str]:
    return ["wait 0.2", *M.open_world(name), "wait-for gliding 0 5"]


def moved_parts(a: dict, b: dict) -> list:
    """The names of the parts that are not in the same place to the last digit."""
    return [name for name, place in places(a).items() if place != places(b)[name]]


def buttons(c, root, port):
    """Play, Pause, Step, Reset, the clock beside them and the speed of time."""
    folder = M.make_folder(root, "buttons", {})
    write_scene(folder, "drop", [part("ball", "ball", (0.04,) * 3, (0.2, 0.1, 5.0))])
    speeds = {"¼×": 0.25, "½×": 0.5, "1×": 1, "2×": 2}
    run = M.simulate(folder, port, [
        *open_scene("drop"), "state start", "step", "wait 0.1", "state step_0", "click-on Step", "wait 0.1", "state step_1", "wait 0.2", "state step_1_later", "click-on Step", "wait 0.1", "state step_2",
        "click-on Play physics", "wait 0.1", "state playing", "wait 0.2", "state playing_on", "click-on Pause physics", "wait 0.1", "state paused", "wait 0.3", "state paused_later",
        "click-on Step", "wait 0.1", "state step_after_pause", "click-on Reset", "wait 0.1", "state reset",
        *(step for name, at in speeds.items() for step in ("click-on Speed", f"click-on {name}", "click-on Play physics", "wait 0.1", f"state {at}_a", "wait 0.6", f"state {at}_b", "click-on Reset", "wait 0.1")),
        "quit"], M.STUDIO)
    c.ran_clean(run)
    height = lambda name: places(run[name])["ball"].z
    c("before Play nothing runs, and the clock says so", run["start"]["physics"] == "off" and run["start"]["following"] == "Idle" and "Play physics" in M.controls(run["start"]), M.texts(run["start"])[:6])
    for n in (1, 2):
        c.near(f"Step {n} goes on by a sixtieth of a second", seconds(run[f"step_{n}"]) - seconds(run["step_0"]), n * PICTURE, 1e-9)
        c(f"... and stays paused", run[f"step_{n}"]["physics"] == "paused" and "Play physics" in M.controls(run[f"step_{n}"]), run[f"step_{n}"]["physics"])
    c("... for good", not moved_parts(run["step_1"], run["step_1_later"]) and seconds(run["step_1_later"]) == seconds(run["step_1"]), (height("step_1"), height("step_1_later")))
    c("each Step moves what falls", height("start") > height("step_1") > height("step_2"), [height(name) for name in ("start", "step_1", "step_2")])
    c("while it runs the button says Pause", run["playing"]["physics"] == "playing" and M.says(run["playing"], "Pause") and "Play physics" not in M.controls(run["playing"]), M.texts(run["playing"])[:6])
    for name, words in (("playing_on", "Playing"), ("paused", "Paused")):
        clock = re.fullmatch(words + r" (\d+\.\d\d) s", run[name]["following"])
        c(f"{name}: the clock over the view shows the seconds", clock and abs(float(clock[1]) - seconds(run[name])) < 0.05 and M.says_in_view(run[name], clock[0]), (run[name]["following"], seconds(run[name])))
    c("Pause holds it", run["paused"]["physics"] == "paused" and seconds(run["paused_later"]) == seconds(run["paused"]) >= seconds(run["playing_on"]) and not moved_parts(run["paused"], run["paused_later"]), (seconds(run["paused"]), seconds(run["paused_later"])))
    c.near("Step goes on from there by one more", seconds(run["step_after_pause"]) - seconds(run["paused"]), PICTURE, 1e-7)
    for name in ("start", "playing", "reset"): c(f"{name}: there is no Step", "Step" not in M.controls(run[name]) and not M.says(run[name], "Step"), M.controls(run[name])[:4])
    c("Step is there while it is paused, between Play and Reset", all(M.controls(run[name])[:4] == ["Reset", "Keep", "Step", "Play physics"] for name in ("paused", "step_1", "step_after_pause")), M.controls(run["paused"])[:4])
    where = lambda name: [(text.left, text.top) for text in M.texts(run[name]) if text.words == "Reset"]
    c("Reset stays in its place meanwhile", len(where("start")) == 1 and all(where(name) == where("start") for name in ("playing", "paused", "reset")), [where(name) for name in ("start", "playing", "paused", "reset")])
    c("nothing on Home says Stop", not any("Stop" in text.words for name in ("start", "playing", "paused") for text in M.texts(run[name])), M.texts(run["playing"])[:6])
    c("Reset puts the part back to the last digit, and the clock to zero", run["reset"]["physics"] == "off" and seconds(run["reset"]) == 0 and not moved_parts(run["start"], run["reset"]), (run["start"]["places"], run["reset"]["places"]))
    for name, speed in speeds.items():
        a, b = run[f"{speed}_a"], run[f"{speed}_b"]
        c.near(f"at {name} time goes {speed} times as fast", M.between(a, b, "physics_seconds") / M.between(a, b), speed, 0.05 * speed)


def ball_from_30_cm(c, root, port):
    """A ball dropped from 30 cm lands when the formula says, on the Earth and on the Moon."""
    radius, height = 0.02, 0.30
    for name, gravity in (("Earth", EARTH), ("Moon", MOON)):
        folder = M.make_folder(root, f"ball-{name}", {})
        write_scene(folder, "drop", [part("ball", "ball", (2 * radius,) * 3, (0.2, 0.1, TABLE_TOP + height), material="Plastic")], gravity)
        lands = math.sqrt(2 * height / gravity)
        pictures = math.ceil(lands / PICTURE) + 2
        run = M.simulate(folder, port, [*open_scene("drop"), *(step for n in range(1, pictures + 1) for step in ("step", "wait 0.05", f"state {n}")), "click-on Reset", "click-on Play physics", "wait 0.1",
                                        "state played", "quit"], M.STUDIO)
        c.ran_clean(run)
        above = [places(run[str(n)])["ball"].z - FLOOR - TABLE_TOP - radius for n in range(1, pictures + 1)]
        fell = [a - b for a, b in zip([height, *above], above)]
        landed = next((n for n in range(2, pictures + 1) if fell[n - 1] < fell[n - 2]), 0)  # In free fall it falls further in each picture than in the one before.
        c(f"{name}: it lands within one picture of {lands:.3f} s", abs(landed * PICTURE - lands) <= PICTURE, (landed * PICTURE, above))
        falling = [(n * PICTURE, high) for n, high in enumerate(above, 1) if n * PICTURE < lands - PICTURE]
        off = max(abs(high - (height - gravity * t * t / 2)) / (gravity * t * STEP) for t, high in falling)
        c(f"{name}: until then it is never further from the formula than it falls in one step", off <= 1, off)
        c(f"{name}: it does not sink into the table", min(above) > -0.0005, min(above))
        t, high = seconds(run["played"]), places(run["played"])["ball"].z - FLOOR - TABLE_TOP - radius
        if t < lands: c.near(f"{name}: played, it is where the formula has it at that time", high, height - gravity * t * t / 2, gravity * t * STEP)


def ice_and_rubber(c, root, port):
    """On the same steep anchored plate ice slides, as fast as the formula says, and rubber stays."""
    folder = M.make_folder(root, "ice", {})
    lean = 25
    slope = math.radians(lean)
    long, thick, block = 0.30, 0.02, 0.03
    # Both lie on the plate: a block's middle is this far up along the plate's normal from the plate's middle.
    lowest_of = lambda wide, high: wide / 2 * math.sin(slope) + high / 2 * math.cos(slope)
    plate_up = 0.15
    plate_middle = plate_up + lowest_of(long, thick)
    away = thick / 2 + block / 2 + 0.0001
    along = -0.08
    x = 0.12 + along * math.cos(slope) + away * math.sin(slope)
    up = plate_middle - along * math.sin(slope) + away * math.cos(slope) - lowest_of(block, block)
    write_scene(folder, "slope", [part("plate", "box", (long, 0.2, thick), (0.12, 0.0, plate_up), (0, lean, 0), "Wood", anchored=True),
                                  part("ice", "box", (block,) * 3, (x, -0.05, up), (0, lean, 0), "Ice"), part("rubber", "box", (block,) * 3, (x, 0.05, up), (0, lean, 0), "Rubber")])
    run = M.simulate(folder, port, [*open_scene("slope"), "state start", *["step"] * 18, "wait 0.1", "state sliding", "click-on Play physics", "wait 1.5", "state later", "quit"], M.STUDIO)
    c.ran_clean(run)
    start, sliding, later = (places(run[name]) for name in ("start", "sliding", "later"))
    t = seconds(run["sliding"])
    rubs = math.sqrt(MATERIALS["Ice"][1] * MATERIALS["Wood"][1])
    wanted = EARTH * (math.sin(slope) - rubs * math.cos(slope)) * t * t / 2
    c.near("ice slides as far as the formula says", sliding["ice"].from_(start["ice"]), wanted, 0.05 * wanted)
    c("... and off the plate", later["ice"].z < start["ice"].z - 0.1, (start["ice"], later["ice"]))
    c("rubber stays", later["rubber"].from_(start["rubber"]) < 0.001, (start["rubber"], later["rubber"]))
    c("the plate has not moved at all", later["plate"] == start["plate"], later["plate"])


def tall_box_tips(c, root, port):
    """A tall box on a tilted plate tips over at the angle whose tangent is its width over its height."""
    folder = M.make_folder(root, "tall", {})
    wide, high, thick = 0.02, 0.10, 0.02
    tips_at = math.degrees(math.atan(wide / high))
    parts = []
    for n, lean in enumerate((tips_at - 1, tips_at + 1)):
        slope = math.radians(lean)
        lowest_of = lambda across, tall: across / 2 * math.sin(slope) + tall / 2 * math.cos(slope)
        plate_up, y = 0.1, -0.1 + 0.2 * n
        away = thick / 2 + high / 2 + 0.0001
        up = plate_up + lowest_of(0.1, thick) + away * math.cos(slope) - lowest_of(wide, high)
        parts += [part(f"plate-{n}", "box", (0.1, 0.1, thick), (0.2, y, plate_up), (0, lean, 0), "Rubber", anchored=True), part(f"tall-{n}", "box", (wide, 0.04, high), (0.2 + away * math.sin(slope), y, up), (0, lean, 0), "Rubber")]
    write_scene(folder, "tilted", parts)
    run = M.simulate(folder, port, [*open_scene("tilted"), "state start", "click-on Play physics", "wait 2.5", "state later", "quit"], M.STUDIO)
    c.ran_clean(run)
    start, later = places(run["start"]), places(run["later"])
    c(f"one degree under {tips_at:.1f} it stands", later["tall-0"].from_(start["tall-0"]) < 0.002 and abs(later["tall-0"].upright() - start["tall-0"].upright()) < 0.5, (later["tall-0"], later["tall-0"].upright()))
    c(f"one degree over it tips", later["tall-1"].upright() > 60, (later["tall-1"], later["tall-1"].upright()))


def anchored_in_the_air(c, root, port):
    """An anchored part hangs in the air and carries what falls on it."""
    folder = M.make_folder(root, "anchored", {})
    shelf_up, thick = 0.2, 0.02
    write_scene(folder, "shelf", [part("shelf", "box", (0.12, 0.12, thick), (0.2, 0.18, shelf_up), anchored=True), part("box", "box", (0.04,) * 3, (0.2, 0.18, 0.3), material="Metal"),
                                  part("can", "cylinder", (0.03, 0.03, 0.05), (0.24, 0.22, 0.3))])  # Beside the arm.
    run = M.simulate(folder, port, [*open_scene("shelf"), "state start", "click-on Play physics", "wait 2.5", "state later", "quit"], M.STUDIO)
    c.ran_clean(run)
    start, later = places(run["start"]), places(run["later"])
    c("the shelf is where it was, to the last digit", later["shelf"] == start["shelf"], later["shelf"])
    for name, high in (("box", 0.04), ("can", 0.05)):
        c.near(f"the {name} lies on it", later[name].z - FLOOR, shelf_up + thick + high / 2, 0.0005)


def stop_and_undo(c, root, port):
    """After Stop the scene and its undo steps are as if nothing had run. What is saved is the scene as it was placed, also while it runs."""
    folder = M.make_folder(root, "undo", {})
    run = M.simulate(folder, port, [
        "wait 0.2", *M.table_with(**M.SLAB), *M.from_toolbox("Box", "Ball", "Cylinder"), "click-on box-1", *M.typed("Part up", "20"), *M.made_of("Rubber"), *M.typed("Turn about Y", "30"),
        *M.save_as("before"), "state before", "click-on Play physics", "wait 0.6", "state playing", *M.save_as("playing"), "state saved_playing", "click-on Pause physics", "wait 0.1", *M.save_as("paused"), "state paused",
        "click-on Reset", "wait 0.1", "state reset", *M.save_as("after"), "key cmd-z", "wait 0.1", "state undone", "key cmd-z", "wait 0.1", "state undone_twice", "quit"], M.STUDIO)
    c.ran_clean(run)
    written = {name: (folder / "scenes" / name / "scene.xml").read_bytes() for name in ("before", "playing", "paused", "after")}
    c("things moved while it ran", "box-1" in moved_parts(run["before"], run["playing"]), run["playing"]["places"])
    for name in ("playing", "paused", "after"):
        c(f"the scene saved {name} is byte for byte the one from before Play", written[name] == written["before"], len(written[name]))
        state = run["reset" if name == "after" else "saved_playing" if name == "playing" else name]
        c(f"... and {name} there is nothing left to save", state["scene_unsaved"] == "0", state["scene_unsaved"])
    c("Reset puts every part back, to the last digit", not moved_parts(run["before"], run["reset"]) and run["reset"]["parts"] == run["before"]["parts"], moved_parts(run["before"], run["reset"]))
    c("there are as many steps to undo as before", run["reset"]["undo_steps"] == run["before"]["undo_steps"] != "0", (run["before"]["undo_steps"], run["reset"]["undo_steps"]))
    turned = lambda name: M.things(run[name])["box-1"].turns[1]
    c("undo takes back the last edit", (turned("reset"), turned("undone")) == (30, 0) and M.materials(run["undone"])["box-1"].material == "Rubber", (turned("reset"), turned("undone")))
    c("... and then the one before", M.materials(run["undone_twice"])["box-1"].material != "Rubber", run["undone_twice"]["materials"])


def a_change_resets_it(c, root, port):
    """While physics is on, playing or paused, a change of the world resets it first and is then made, in one step to undo: the world is as if it had been
    changed before Play. Camera, light and pictures leave physics alone, and a thing is only dragged if it was picked before."""
    shelf = [part("shelf", "box", (0.1, 0.1, 0.02), (0.2, 0.1, 0.2), anchored=True), part("box", "box", (0.04,) * 3, (0.2, -0.1, 0.12))]
    tries = {
        "typing a place": M.typed("Part X", "3"), "Anchor": ["click-on Anchor"], "Copy": ["click-on Copy"], "Delete": ["click-on Delete"], "Put down": ["click-on Put down"], "+ Box": M.BOX,
        "the delete key": ["key delete"], "a color": ["click-on Red"], "a material": ["click-on Material", "wait 0.1", "click-on Rubber"], "the mass": ["slide Mass 0.9"],
        "a tile of the Toolbox": ["click-on Toolbox", "wait 0.1", "click-on Ball", "key enter", "click-on Home"], "gravity": ["click-on Gravity like on", "wait 0.1", "click-on Moon"], "Undo": ["click-on Undo"], "cmd-z": ["key cmd-z"],
    }
    while_on = {"Anchor": ["click-on Anchored"]}
    only_when_off = ("Copy", "Delete", "Put down")
    modes = lambda name: ("off",) if name in only_when_off else ("off", "playing", "paused")
    kept = ("parts", "gravity", "materials", "undo_steps", "scene", "scene_unsaved")
    color_aside = lambda state, name: dict(state, parts=[part.split(":")[:5] for part in state["parts"].split("|")]) if name in ("+ Box", "a tile of the Toolbox") else state
    for size in ((1280, 800), (900, 600)):
        folder = M.make_folder(root, f"changed-{size[0]}", {})
        write_scene(folder, "shelf", shelf)
        steps = [*open_scene("shelf"), "click-on box", "wait 0.1", *M.typed("Part Y", "-9"), "wait 0.1", "state start"]
        for name, tried in tries.items():
            back = M.typed("Part Y", "-9") if name in ("Undo", "cmd-z") else ["click-on Undo"]
            for mode in modes(name):
                steps += [] if mode == "off" else ["click-on Play physics", "wait 0.25"]
                steps += ["click-on Pause physics", "wait 0.1"] if mode == "paused" else []
                steps += [f"state {mode} before {name}", *(tried if mode == "off" else while_on.get(name, tried)), "wait 0.1", f"state {mode} {name}", *back, "wait 0.1", f"state {mode} after {name}", "click-on box", "wait 0.1"]
        steps += [step for page in ("Toolbox", "World", "View", "Home") for step in (f"click-on {page}", "click-on Play physics", "wait 0.1", f"state page {page}", "click-on Reset")]
        steps += ["click-on Workspace", "click-on Play physics", "wait 0.4", "dragpart shelf 60 -30", "wait 1.2", "state not_picked", "click-on shelf", "wait 0.1", "dragpart shelf 60 -30", "wait 1.2", "state picked", "click-on Undo", "wait 0.1",
                  "click-on Play physics", "wait 0.4", "key 3", "wait 0.8", "click-on View", "click-on Daylight", "wait 0.1", "key p", "wait 0.3", "state looked", "click-on Home", "click-on Reset", "wait 0.1", "state end", "quit"]
        run = M.simulate(folder, port, steps, M.STUDIO + ["--size", *size], timeout=240)
        c.ran_clean(run)
        what, start = f"{size[0]} x {size[1]}", run["start"]
        for name in tries:
            plain = color_aside(run[f"off {name}"], name)
            begun = color_aside(start, name)
            c(f"{what}: without physics {name} changes the world", any(plain[key] != begun[key] for key in kept if key != "undo_steps"), {key: plain[key] for key in kept})
            if name in ("+ Box", "a tile of the Toolbox"): c(f"{what}: {name} adds one thing", len(plain["parts"]) == len(begun["parts"]) + 1, plain["parts"])
            for mode in modes(name)[1:]:
                before, state, after = (run[f"{mode}{when} {name}"] for when in (" before", "", " after"))
                state = color_aside(state, name)
                c(f"{what}, {mode}: things had moved before {name}", before["physics"] == mode and "box" in moved_parts(start, before), before["physics"])
                c(f"{what}, {mode}: {name} resets it and does the same as without physics", state["physics"] == "off" and all(state[key] == plain[key] for key in kept), {key: (plain[key], state[key]) for key in kept if state[key] != plain[key]} or state["physics"])
                c(f"{what}, {mode}: ... and one step takes it back", all(after[key] == start[key] for key in ("parts", "gravity", "materials")) and not moved_parts(start, after), {key: (start[key], after[key]) for key in kept if after[key] != start[key]})
        for mode in ("off", "playing", "paused"):
            at_it = [button for button in ("Grab", "Copy", "Delete", "Anchor", "Put down") if button in M.controls(run[f"{mode} before typing a place"])]
            c(f"{what}, {mode}: what stands beside the thing", at_it == (["Grab", "Copy", "Delete", "Anchor", "Put down"] if mode == "off" else ["Grab"]), at_it)
        for page in ("Home", "Toolbox", "World", "View"): M.is_tidy(c, f"{what}, {page}", run[f"page {page}"])
        c(f"{what}: a drag that begins on a thing that was not picked changes nothing", run["not_picked"]["physics"] == "playing" and run["not_picked"]["parts"] == start["parts"], (run["not_picked"]["physics"], run["not_picked"]["parts"]))
        c(f"{what}: ... and one that was picked is moved, after a Reset", run["picked"]["physics"] == "off" and run["picked"]["parts"] != start["parts"], (run["picked"]["physics"], run["picked"]["parts"]))
        looked = run["looked"]
        c(f"{what}: the camera, the light and pictures leave it alone", looked["physics"] == "playing" and looked["eye"] != start["eye"] and looked["light"] == "Daylight" != start["light"] and len(list((folder / "shots").glob("*.png"))) == 1, (looked["physics"], looked["eye"], looked["light"]))
        c(f"{what}: after Reset all is as it was", all(run["end"][key] == start[key] for key in (*kept, "places")), run["end"]["parts"])


def beside_a_recording(c, root, port):
    """Physics and a recording of an arm play at once. Play begins both, Pause holds both, and Reset puts all back."""
    folder = M.make_folder(root, "recording", {"wave": M.wave(20)})
    write_scene(folder, "drop", [part("box", "box", (0.04,) * 3, (0.2, 0.1, 0.4))])
    M.give_recordings_to(folder, "drop")
    for size in ((1280, 800), (900, 600)):
        run = M.simulate(folder, port, [
            *open_scene("drop"), *M.PICK_ARM, *M.plays("wave"), "state start", "click-on Play physics", "wait 0.5", *(step for page in ("Toolbox", "World", "Home") for step in (f"click-on {page}", "wait 0.1", f"state {page}")), "click-on Pause physics", "wait 0.1", "state paused",
            "wait 0.5", "state paused_later", "click-on Play physics", "wait 0.5", "state goes_on", "click-on Reset", "wait 0.1", "state reset", "quit"], M.STUDIO + ["--size", *size])
        c.ran_clean(run)
        what, at = f"{size[0]} x {size[1]}", lambda name: M.number(run[name], "jobs_at")
        for page in ("Home", "Toolbox", "World", "paused"):
            words = [text.words for text in M.texts(run[page])]
            c(f"{what}, {page}: both are at work, and one Reset is there for both", run[page]["jobs_on"] == "1" and run[page]["physics"] == ("paused" if page == "paused" else "playing") and words.count("Reset") == 1 and "Stop" not in words, words[:12])
            M.is_tidy(c, f"{what}, {page}", run[page])
        c(f"{what}: it says what plays", run["Home"]["following"].startswith("Playing "), run["Home"]["following"])
        c(f"{what}: Pause holds the recording and the things", at("paused") == at("paused_later") > 0.5 and not moved_parts(run["paused"], run["paused_later"]), (at("paused"), at("paused_later")))
        c(f"{what}: Play goes on with both", at("goes_on") > at("paused") + 0.3 and run["goes_on"]["physics"] == "playing", (at("paused"), at("goes_on")))
        c(f"{what}: Reset ends both and puts all back", (run["reset"]["physics"], run["reset"]["jobs_on"]) == ("off", "0") and not moved_parts(run["start"], run["reset"]) and run["reset"]["arm_pose"] == run["start"]["arm_pose"], (run["reset"]["physics"], run["reset"]["jobs_on"]))


HEAP = [part(f"heap-{n}", shape, size, (0.14 + 0.013 * (n % 3), -0.06 + 0.011 * (n % 4), 0.06 + 0.055 * n), (11 * n, 17 * n, 23 * n), material)
        for n, (shape, size, material) in enumerate([("box", (0.04, 0.04, 0.04), "Wood"), ("cylinder", (0.03, 0.03, 0.05), "Plastic"), ("box", (0.06, 0.03, 0.02), "Metal"), ("ball", (0.03,) * 3, "Rubber"),
                                                     ("box", (0.03, 0.05, 0.03), "Rubber"), ("box", (0.05, 0.05, 0.02), "Wood"), ("box", (0.04, 0.04, 0.04), "Ice"), ("box", (0.05, 0.02, 0.04), "Plastic")])]


def the_same_end(c, root, port):
    """Runs of one scene end the same to the last digit, also at half the speed of time and after a Reset."""
    folder = M.make_folder(root, "same", {})
    write_scene(folder, "heap", HEAP)
    ends = {}
    # The arm gives way a little where the heap hits it, and the cylinder rolls off the table and 4 m across the floor. It stands after 12 s.
    for name, speed, first, wait in (("once", "1×", [], 14), ("again", "1×", ["click-on Play physics", "wait 1", "click-on Reset"], 14), ("at half the speed", "½×", [], 28)):
        run = M.simulate(folder, port, [*open_scene("heap"), "state start", "click-on Speed", f"click-on {speed}", *first, "click-on Play physics", f"wait {wait}", "state a", "wait 0.3", "state b", "quit"], M.STUDIO)
        c.ran_clean(run)
        c(f"{name}: all has come to rest", not moved_parts(run["a"], run["b"]) and seconds(run["b"]) > seconds(run["a"]) > 8, (moved_parts(run["a"], run["b"]), seconds(run["a"])))
        c(f"{name}: ... after it fell", len(moved_parts(run["start"], run["a"])) == len(HEAP), moved_parts(run["start"], run["a"]))
        ends[name] = run["a"]
    for name in ("again", "at half the speed"):
        c(f"{name} it ends as it did once", not moved_parts(ends["once"], ends[name]), moved_parts(ends["once"], ends[name]))


def sharp_at_rest(c, root, port):
    """The Traced picture is a quick one while things fall, and gets finished once all has come to rest, with physics still on."""
    folder = M.make_folder(root, "sharp", {})
    write_scene(folder, "few", [part("a", "box", (0.05,) * 3, (0.2, 0.0, 0.8), (10, 0, 0), "Wood"), part("b", "cylinder", (0.04, 0.04, 0.05), (0.2, 0.12, 0.8))])
    run = M.simulate(folder, port, [*open_scene("few"), "wait-for traced done 60", "click-on Play physics", "wait 0.05", "state falling", "wait 3", "wait-for traced done 60", "state rest", "wait 0.5", "state still", "quit"],
                     ["--trace-samples", 24], timeout=200)
    c.ran_clean(run)
    c("while things fall the picture is of the moment", run["falling"]["traced"] == "moving", run["falling"]["traced"])
    c("once all is at rest it gets finished", run["rest"]["traced"] == "done" == run["still"]["traced"], (run["rest"]["traced"], run["still"]["traced"]))
    c("... and stays, while the clock goes on", run["rest"]["traces_started"] == run["still"]["traces_started"] and seconds(run["still"]) > seconds(run["rest"]) and run["still"]["physics"] == "playing", (run["rest"]["traces_started"], run["still"]["traces_started"]))


def write_stl(file: pathlib.Path, boxes: list) -> None:
    """Boxes, each as its lowest and its highest corner, in metres."""
    triangles = []
    for low, high in boxes:
        corner = lambda n: tuple((low, high)[n >> axis & 1][axis] for axis in range(3))
        for a, b, c, d in ((0, 4, 6, 2), (1, 3, 7, 5), (0, 1, 5, 4), (2, 6, 7, 3), (0, 2, 3, 1), (4, 5, 7, 6)):
            triangles += [(corner(a), corner(b), corner(c)), (corner(a), corner(c), corner(d))]
    file.write_bytes(bytes(80) + struct.pack("<I", len(triangles)) + b"".join(struct.pack("<12fH", 0, 0, 0, *(number for point in triangle for number in point), 0) for triangle in triangles))


# An L that lies on its long arm. Its middle, in its own axes, is that of the box around it.
L_SIZE, L_THICK = (0.08, 0.03, 0.08), 0.02
L_BOXES = [((-0.04, -0.015, -0.04), (0.04, 0.015, -0.04 + L_THICK)), ((-0.04, -0.015, -0.04 + L_THICK), (-0.04 + L_THICK, 0.015, 0.04))]
L_CENTRE = -0.04 + (0.0016 * 0.04 + 0.0012 * 0.01) / 0.0028  # Each arm's area times how far its middle is from the corner. It is the same in x and z.
L_HULL_CENTRE = -0.04 + (0.0064 * 0.04 - 0.0018 * 0.06) / 0.0046  # A square without a triangle.


def l_at_the_edge(c, root, port):
    """An L tips over the table's edge when its own center of mass is past it, and stays when it is not, though the center of its hull says the opposite."""
    folder = M.make_folder(root, "edge", {})
    edge = 0.09 + 0.26
    between = (L_CENTRE + L_HULL_CENTRE) / 2  # The table's edge is under this place of the L.
    write_scene(folder, "edge", [part("stays", "stl", L_SIZE, (edge - between, -0.08, TABLE_TOP), material="Rubber", file="l.stl"), part("tips", "stl", L_SIZE, (edge + between, 0.08, TABLE_TOP), (0, 0, 180), "Rubber", file="l.stl")])
    write_stl(folder / "scenes" / "edge" / "l.stl", L_BOXES)
    run = M.simulate(folder, port, [*open_scene("edge"), "state start", "click-on Play physics", "wait 2", "state later", "quit"], M.STUDIO)
    c.ran_clean(run)
    start, later = places(run["start"]), places(run["later"])
    past = {name: tuple(start[name].of(at, 0, 0)[0] - edge for at in (L_CENTRE, L_HULL_CENTRE)) for name in ("stays", "tips")}
    c("the two centers are on different sides of the edge", past["stays"][0] < -0.002 and past["stays"][1] > 0.002 and past["tips"][0] > 0.002 and past["tips"][1] < -0.002, past)
    c("with its own center over the table it stays", later["stays"].from_(start["stays"]) < 0.001, (start["stays"], later["stays"]))
    c("with its own center past the edge it falls", later["tips"].z < FLOOR + 0.05, later["tips"])


def thrown_l(c, root, port):
    """In free flight the own center of mass of an L goes along the formula's parabola while the L turns. The center of its hull does not."""
    folder = M.make_folder(root, "thrown", {})
    write_scene(folder, "thrown", [part("peg", "box", (0.02, 0.1, 0.02), (0.2, 0.0, 1.0), anchored=True), part("l", "stl", L_SIZE, (0.17, 0.0, 1.2), material="Rubber", file="l.stl")])
    write_stl(folder / "scenes" / "thrown" / "l.stl", L_BOXES)
    pictures = 35
    run = M.simulate(folder, port, [*open_scene("thrown"), *(step for n in range(1, pictures + 1) for step in ("step", "wait 0.05", f"state {n}")), "quit"], M.STUDIO)
    c.ran_clean(run)
    flight = [places(run[str(n)])["l"] for n in range(pictures - 10, pictures + 1)]
    c("it flies free by then, under the peg and above the table", all(FLOOR + TABLE_TOP + 0.06 < at.z < FLOOR + 1.0 - 0.06 for at in flight), flight)
    turned = [math.dist(a.rows[0], b.rows[0]) for a, b in zip(flight, flight[1:])]
    c("... and turns", min(turned) > 0.1, turned)

    def off_the_parabola(centre: float) -> float:
        way = [at.of(centre, 0, centre) for at in flight]
        falls = (0, 0, -EARTH * PICTURE ** 2)
        return max(math.dist([p - 2 * q + r for p, q, r in zip(*three)], falls) for three in zip(way, way[1:], way[2:]))

    c("its own center of mass falls as a point would", off_the_parabola(L_CENTRE) < 1e-6, off_the_parabola(L_CENTRE))
    c("... and the center of its hull swings around it", off_the_parabola(L_HULL_CENTRE) > 1e-5, off_the_parabola(L_HULL_CENTRE))


def box_from_a_file(c, root, port):
    """A box from an STL file weighs, falls, tips and lies as a plain box of the same size, also stretched and turned."""
    folder = M.make_folder(root, "file-box", {})
    looks = {"plain": ((0.04, 0.03, 0.05), (0, 0, 0), 0.03), "stretched": ((0.09, 0.02, 0.04), (0, 0, 0), 0.03), "turned": ((0.03, 0.05, 0.08), (0, 24, 10), 0.03)}
    parts = [part(f"{name} {shape}", shape, size, (0.30 - 0.12 * n, y, up), turn, "Wood", file="box.stl" if shape == "stl" else None)
             for n, (name, (size, turn, up)) in enumerate(looks.items()) for shape, y in (("box", -0.1), ("stl", 0.1))]
    write_scene(folder, "boxes", parts)
    write_stl(folder / "scenes" / "boxes" / "box.stl", [((-0.02, -0.015, -0.025), (0.02, 0.015, 0.025))])
    run = M.simulate(folder, port, [*open_scene("boxes"), "state start", *["step"] * 12, "wait 0.1", "state falling", "click-on Play physics", "wait 2", "state later", "quit"], M.STUDIO)
    c.ran_clean(run)
    weights = {name: made.mass for name, made in M.materials(run["start"]).items()}
    for name in looks:
        c.near(f"{name}: it weighs the same", weights[f"{name} stl"] / weights[f"{name} box"], 1, 1e-5)
        for when in ("falling", "later"):
            at = places(run[when])
            plain, file = at[f"{name} box"], at[f"{name} stl"]
            apart = math.dist((plain.x, plain.y + 0.2, plain.z), (file.x, file.y, file.z))
            c(f"{name}, {when}: it is where the plain box is", apart < 0.001 and max(math.dist(a, b) for a, b in zip(plain.rows, file.rows)) < 0.02, (plain, file, apart))
    c("the turned ones fell over", all(places(run["later"])[f"turned {shape}"].from_(places(run["start"])[f"turned {shape}"]) > 0.005 for shape in ("box", "stl")), places(run["later"]))


def ball_into_a_cup(c, root, port):
    """A cup and a bin from the Toolbox hold what falls into them. A ball can also be put into them before Play, and a saved scene has them again."""
    folder = M.make_folder(root, "cup", {})
    wall, radius = 0.0025, 0.02
    run = M.simulate(folder, port, [
        "wait 0.2", *M.table_with(**M.SLAB), *M.from_toolbox("Cup", "Ball", "Bin", "Ball"), "click-on cup-1", *M.typed("Part X", "25"), *M.typed("Part Y", "-12"), "click-on bin-1", *M.typed("Part X", "10"), *M.typed("Part Y", "-14"), *M.typed("Part height", "7"), *M.made_of("Wood"),
        *(step for ball, x, y in (("ball-1", "25.5", "-12.3"), ("ball-2", "12", "-13")) for step in (f"click-on {ball}", *M.typed("Part up", "20"), *M.typed("Part X", x), *M.typed("Part Y", y))),
        "wait 0.1", "state above", "click-on Play physics", "wait 0.05", "state begun", "wait 2", "state fallen", "shot fallen", "click-on Reset", "wait 0.1", "state reset",
        "click-on ball-1", "click-on Put down", "click-on ball-2", "click-on Put down", "wait 0.1", "state put_in", *M.save_as("cups"), "click-on Play physics", "wait 1", "state at_rest", "click-on Reset", "wait 0.1",
        *M.NEW, "wait 0.2", "state new", *open_scene("cups"), "state opened", "quit"], M.STUDIO)
    c.ran_clean(run)
    shapes = {name: thing.shape for name, thing in M.things(run["above"]).items()}
    c("the Toolbox gives a cup and a bin", (shapes["cup-1"], shapes["bin-1"]) == ("cup", "bin"), shapes)
    c("Play begins at once", run["begun"]["physics"] == "playing", run["begun"]["physics"])
    for ball, vessel in (("ball-1", "cup-1"), ("ball-2", "bin-1")):
        size = [side / 100 for side in M.things(run["above"])[vessel].size]
        for name in ("fallen", "put_in", "at_rest"):
            now, around = places(run[name])[ball], places(run[name])[vessel]
            c.near(f"{name}: {ball} is on the floor of {vessel}", now.z - (around.z - size[2] / 2), wall + radius, 0.0005)
            c(f"... and between its walls", abs(now.x - around.x) < size[0] / 2 - wall - radius + 0.0005 and abs(now.y - around.y) < size[1] / 2 - wall - radius + 0.0005, (now, around))
        c(f"{vessel} does not go anywhere", places(run["fallen"])[vessel].from_(places(run["above"])[vessel]) < 0.0005, (places(run["above"])[vessel], places(run["fallen"])[vessel]))
        c(f"what was put into {vessel} stays as it was put", places(run["at_rest"])[ball].from_(places(run["put_in"])[ball]) < 0.0005, (places(run["put_in"])[ball], places(run["at_rest"])[ball]))
    c("Reset puts all of them back, to the last digit", not moved_parts(run["above"], run["reset"]) and run["reset"]["parts"] == run["above"]["parts"], moved_parts(run["above"], run["reset"]))
    c("nothing is said to be inside something else", not any(run[name]["inside_each_other"] for name in ("above", "put_in", "opened")) and run["put_in"]["status_is_warning"] == "0", (run["put_in"]["inside_each_other"], run["put_in"]["status"]))
    c("a saved scene has them again", "cup-1" not in M.things(run["new"]) and all(run["opened"][key] == run["put_in"][key] for key in ("parts", "materials", "places")), (run["opened"]["parts"], run["put_in"]["parts"]))


def put_in_the_middle(source: pathlib.Path, target: pathlib.Path) -> tuple:
    """Copies an STL file so that its middle is at the origin, as the files of scenes have it. Returns its size in metres."""
    data = source.read_bytes()
    triangles = list(struct.iter_unpack("<12fH", data[84:]))
    ends = [(min(t[k] for t in triangles for k in (3 + axis, 6 + axis, 9 + axis)), max(t[k] for t in triangles for k in (3 + axis, 6 + axis, 9 + axis))) for axis in range(3)]
    middle = [(low + high) / 2 for low, high in ends] * 3
    target.write_bytes(data[:84] + b"".join(struct.pack("<12fH", *t[:3], *(at - off for at, off in zip(t[3:12], middle)), 0) for t in triangles))
    return tuple(high - low for low, high in ends)


def waits_for_big_files(c, root, port):
    """Files with many triangles take seconds until it is known where they are hollow. The window goes on meanwhile, and Play begins by itself then."""
    folder = M.make_folder(root, "waits", {})
    scene = folder / "scenes" / "files"
    scene.mkdir(parents=True)
    names = ("under_arm_so101_v1", "upper_arm_so101_v1", "moving_jaw_so101_v1", "base_so101_v2", "wrist_roll_pitch_so101_v2")
    sizes = [put_in_the_middle(HERE / "model" / "assets" / f"{name}.stl", scene / f"{n}.stl") for n, name in enumerate(names)]
    write_scene(folder, "files", [part(f"file-{n}", "stl", size, (0.3 - 0.15 * n, 0.45, 0.2), file=f"{n}.stl") for n, size in enumerate(sizes)])
    run = M.simulate(folder, port, [
        *open_scene("files"), *M.BOX, "click-on file-0", "wait 0.1", "click-on Appearance", "click-on Transform", "wait 0.1", "state opened", "click-on Play physics", "wait 0.1", "state waiting", "wait 1", "state waiting_on", "key delete", "wait 0.1", "state changed", "click-on Undo", "wait 0.1", "click-on Play physics", "wait 0.1",
        "close", "wait 0.2", "state leaving", "click-on Cancel", "wait 0.1", "state stays",
        "click-on Cancel Play", "wait 0.1", "state called_off", "quit"], M.STUDIO, timeout=200)
    c.ran_clean(run)
    dropped = M.simulate(folder, port, [
        *open_scene("files"), f"drop {scene / '0.stl'}|{scene / '1.stl'}", "wait 0.1", "click-on Play physics", "wait 0.1", "state files", "click-on Cancel", "wait 0.1", "state no_files", "quit"], M.STUDIO, timeout=200)
    c.ran_clean(dropped)
    run.states.update(dropped.states)
    waited = M.simulate(folder, port, [
        *open_scene("files"), "click-on Play physics", "wait 0.05", "state waiting_again", "wait-for physics playing 90", "state begun", "wait 1", "state later", "click-on Reset", "wait 0.1",
        "click-on file-0", "wait 0.1", "wheel 1000 600 -400", "wait 0.2", "state ready", "wait 1", "state ready_on", "click-on Play physics", "wait 0.05", "state again", "quit"], M.STUDIO, timeout=200)
    c.ran_clean(waited)
    opened, waiting, begun = run["opened"], run["waiting"], waited["begun"]
    says = lambda name, words, of=run: words in " ".join(text.words for text in M.texts(of[name]))
    c("right after opening the pieces are not there yet, and the part says so", opened["pieces"].count("|") < 4 and says("opened", "Where it is hollow is still being worked out."), (opened["pieces"], M.texts(opened)[-12:]))
    cancels = lambda name: sorted(text.words for text in M.texts(run[name]) if "Cancel" in text.words)
    c("Play waits, says for what, and its button calls that off", waiting["physics"] == "waiting" and says("waiting", "is hollow. Physics begins by itself then.") and cancels("waiting") == ["Cancel"] and not moved_parts(opened, waiting), (waiting["physics"], M.texts(waiting)[:8]))
    M.is_tidy(c, "while it waits", waiting)
    c("... a change calls it off too, and is made", run["changed"]["physics"] == "off" and set(M.things(opened)) - set(M.things(run["changed"])) == {"file-0"}, (run["changed"]["physics"], run["changed"]["parts"]))
    for name, after, what, there in (("leaving", "stays", "whether to leave", ["Cancel"]), ("files", "no_files", "what files are", ["Cancel", "Cancel Play"])):
        c(f"while it asks {what} too, what cancels it is not taken for the other", run[name]["physics"] == "waiting" and cancels(name) == there, cancels(name))
        M.is_tidy(c, f"while it asks {what} too", run[name])
        c("... and Cancel is for the question", run[after]["physics"] == "waiting" and cancels(after) == ["Cancel"], (run[after]["physics"], cancels(after)))
    c("called off, all is as before", run["called_off"]["physics"] == "off" and run["called_off"]["parts"] == opened["parts"] and not moved_parts(opened, run["called_off"]), run["called_off"]["physics"])
    c("once the pieces are there it begins by itself", waited["waiting_again"]["physics"] == "waiting" and begun["pieces"].count("|") == 4 and seconds(begun) < 0.3, (waited["waiting_again"]["physics"], begun["pieces"], seconds(begun)))
    counts = [int(text.split(":")[1]) for text in begun["pieces"].split("|")]
    c("... with 40 pieces at most", max(counts) <= 40 and min(counts) > 1, counts)
    c("... and all fall", len(moved_parts(waited["waiting_again"], waited["later"])) >= 5, moved_parts(waited["waiting_again"], waited["later"]))
    c("a part says how far its hollows are off", says("ready", "mm beside what you see.", waited), M.texts(waited["ready"])[-12:])
    c("the next time it begins at once", waited["again"]["physics"] == "playing", waited["again"]["physics"])
    pictures = {name: M.between(of[a], of[b], "frames") / M.between(of[a], of[b]) for name, of, a, b in (("while it waits", run, "waiting", "waiting_on"), ("later", waited, "ready", "ready_on"))}
    c("the window does not stand still while it waits", pictures["while it waits"] > 0.5 * pictures["later"], pictures)  # Alone on the Mac it is 0.97.


def standing_robot(c, root, port):
    """An SO-101 that does not follow the sliders holds still, and things land on it. The one that follows them gives way a little and stays up."""
    folder = M.make_folder(root, "robot", {})
    robot = '<part name="other" shape="so101" x="0" y="0.6" up="0" turn_x="0" turn_y="0" turn_z="0" follows_arm="false" joints="0 0 0 0 0 0 0"/>'
    above = lambda name, y: part(name, "box", (0.12, 0.12, 0.02), (0.0, y, 0.5), material="Wood")
    write_scene(folder, "robot", [robot, above("on the other", 0.6), above("on the arm", 0.0)])
    run = M.simulate(folder, port, [*open_scene("robot"), "state start", "click-on Play physics", "wait 3", "state later", "quit"], M.STUDIO)
    c.ran_clean(run)
    start, later = places(run["start"]), places(run["later"])
    c("the robot has not moved", later["other"] == start["other"], later["other"])
    aside = {name: math.hypot(later[name].x - start[name].x, later[name].y - start[name].y) for name in ("on the other", "on the arm")}
    c("a plate that falls on it is turned aside", aside["on the other"] > 0.1, (aside, later["on the other"]))
    c("so is one that falls on the arm", aside["on the arm"] > 0.05, (aside, later["on the arm"]))
    sag = [abs(math.degrees(a - b)) for a, b in zip(M.numbers(run["later"], "arm_pose")[:5], M.numbers(run["later"], "led_pose"))]
    c("... which stays up", 0.3 < max(sag) < 3, sag)


def without_the_arm(c, root, port):
    """Physics plays in a scene without the arm, whether it is opened so or the arm is deleted, and also with nothing left at all. Where the arm stood nothing is in the way."""
    folder = M.make_folder(root, "no-arm", {})
    radius = 0.02
    ball = part("ball", "ball", (2 * radius,) * 3, (0.0, 0.0, 0.3))
    heap = [part(f"box-{n}", "box", (0.04,) * 3, (0.2 + 0.005 * n, -0.1, 0.03 + 0.05 * n), material="Wood") for n in range(3)]
    write_scene(folder, "with", [*heap])
    write_scene(folder, "without", [ball, *heap], usual=(TABLE,))
    write_scene(folder, "nothing", [], usual=())
    play = ["click-on Play physics", "wait 2"]
    run = M.simulate(folder, port, [
        *open_scene("without"), "state start", *play, "state later", "click-on Workspace", "wait 0.1", "click-on Add SO-101", "wait 0.1", "state added", "click-on Undo", "wait 0.1", "state reset",
        *open_scene("with"), *M.DELETE_ARM, "state deleted", *play, "state deleted_later", "key cmd-z", "wait 0.1", "state undone", *play, "state undone_later", "click-on Reset",
        *open_scene("nothing"), "state empty", *play, "state empty_later", "click-on Reset", "wait 0.1", "state empty_reset", "quit"], M.STUDIO)
    c.ran_clean(run)
    start, later = places(run["start"]), places(run["later"])
    c.near("a ball that is let go where the arm stood lands on the table", later["ball"].z - FLOOR, TABLE_TOP + radius, 0.001)
    c("... and the boxes on the table, one on the other", all(TABLE_TOP < later[f"box-{n}"].z - FLOOR < start[f"box-{n}"].z - FLOOR + 0.001 for n in range(3)), later)
    c("while it plays the arm can be added, which resets it", M.followers(run["added"]) == ["SO-101"] and run["added"]["physics"] == "off" and all(places(run["added"])[name] == start[name] for name in start), (run["added"]["parts"], run["added"]["physics"]))
    c("... and undone all is back", places(run["reset"]) == start and M.followers(run["reset"]) == [], run["reset"]["places"])
    c("after the arm is deleted physics plays as well", run["deleted_later"]["physics"] == "playing" and seconds(run["deleted_later"]) > 1 and "SO-101" not in places(run["deleted_later"]), run["deleted_later"]["places"])
    c("while it plays one Undo brings it back, after a Reset", M.followers(run["undone"]) == ["SO-101"] and run["undone"]["physics"] == "off", (run["undone"]["parts"], run["undone"]["physics"]))
    c("... and its motors hold it again", max(abs(load) for load in M.numbers(run["undone_later"], "motor_loads")) > 1 and not M.numbers(run["deleted_later"], "motor_loads"), run["undone_later"]["motor_loads"])
    c("with nothing in the scene the clock goes all the same", run["empty"]["parts"] == "" and seconds(run["empty_later"]) > 1 and run["empty_reset"]["physics"] == "off", (run["empty"]["parts"], run["empty_later"]["physics_seconds"]))


def parts_inside_each_other(c, root, port):
    """A scene whose parts are inside each other throws nothing about."""
    folder = M.make_folder(root, "inside", {})
    inside = [part("a", "box", (0.05,) * 3, (0.18, 0.0, 0.03)), part("b", "box", (0.05,) * 3, (0.20, 0.01, 0.04)), part("in the table", "box", (0.04,) * 3, (0.2, 0.12, 0.01), material="Metal"),
              part("c", "ball", (0.05,) * 3, (0.2, -0.12, 0.03)), part("d", "ball", (0.05,) * 3, (0.2, -0.12, 0.03)), part("under the floor", "box", (0.04,) * 3, (0.6, 0.3, 0.0), (45, 0, 0))]
    write_scene(folder, "inside", inside)
    run = M.simulate(folder, port, [*open_scene("inside"), "state start", "click-on Play physics", *(step for n in range(8) for step in ("wait 0.05", f"state {n}")), "wait 2", "state end", "quit"], M.STUDIO)
    c.ran_clean(run)
    start = places(run["start"])
    states = [run[str(n)] for n in range(8)] + [run["end"]]
    for name in ("a", "b", "in the table", "c", "d", "under the floor"):
        way = [places(state)[name].from_(start[name]) for state in states]
        highest = max(places(state)[name].z - start[name].z for state in states)
        # Two balls in the very same place can only get apart by a whole ball.
        c(f"{name} is not thrown", max(way) < 0.15 and highest < 0.0505, (way, highest))
    fastest = max(places(b)[name].from_(places(a)[name]) / M.between(a, b, "physics_seconds") for a, b in zip(states, states[1:]) for name in start)
    c("nothing gets faster than it could by falling", fastest < 1, fastest)


SCENARIOS = [buttons, ball_from_30_cm, ice_and_rubber, tall_box_tips, anchored_in_the_air, stop_and_undo, a_change_resets_it, beside_a_recording, the_same_end, sharp_at_rest, l_at_the_edge, thrown_l, box_from_a_file, ball_into_a_cup, waits_for_big_files,
             standing_robot, without_the_arm, parts_inside_each_other]
ALONE = (buttons, waits_for_big_files)  # They measure how fast time goes and how many pictures there are in a second.


if __name__ == "__main__":
    sys.exit(M.run_in_turns([M.for_this_turn(M.named_in_the_command(SCENARIOS), ALONE)], "physics"))
