import os
import pathlib
import re
import time

from camera import all_close
from menu_state import (
    added_parts, check_tidy, controls, largest_difference, menu_says, menu_texts, number, table_top_cm, things,
)
from menu_steps import (
    ADD_BOX, FOCUS_SCENE_NAME, GO_TO_WORLD_PAGE, NEW_WORLD, WAIT_FOR_CAMERA, WAIT_FOR_FILES, add_from_toolbox,
    open_world, save_as, set_table, type_in,
)
from pictures import between_chips_and_message, highlighted_labels, png_pixels
from scene_files import wedge_triangles
from simulator_run import STL_BYTES_PER_TRIANGLE, STL_HEADER_BYTES, STUDIO_STYLE, make_folder, simulate, write_stl


GRAVITY_CHOICES = {"Space": 0, "Moon": 1.6, "Earth": 9.8, "Jupiter": 24.8}


def world(check, root, port):
    folder = make_folder(root, "world", {})
    others = ["2×", "½×", "¼×"]
    gravities, speeds = "click-on Gravity like on", "click-on Speed"
    for size in ((1280, 800), (900, 600)):
        look = lambda name: ["wait 0.1", f"shot {name}", "wait 0.2", f"state {name}"]
        run = simulate(folder, port, [
            "wait 0.3", "click-on World", speeds, "wait 0.1", "state page_top",
            speeds, gravities, *look("start"),
            *(
                step
                for place in GRAVITY_CHOICES
                for step in (f"click-on {place}", "wait 0.1", f"state {place}_closed", gravities, *look(place))
            ),
            "slide Gravity 0.5", *look("half"), "slide Gravity 0", "state least",
            "slide Gravity 1", "state most",
            gravities, "key cmd-z", "state undone_1",
            "key cmd-z", "state undone_2",
            "key cmd-z", "state undone_3",
            *(step for label in others for step in (speeds, f"click-on {label}")), "wait 0.2", "state others",
            "quit",
        ], STUDIO_STYLE + ["--size", *size])
        check.ran_clean(run)
        what = f"{size[0]} x {size[1]}"
        gravity = lambda name: number(run[name], "gravity")
        shows = lambda name, metres: sum(text.words == f"{metres:.1f} m/s²" for text in menu_texts(run[name])) == (
            2
            if metres in GRAVITY_CHOICES.values()
            else 1
        )
        check(
            f"{what}: a scene begins with the gravity of the Earth",
            gravity("start") == 9.8 and shows("start", 9.8) and run["start"]["scene_unsaved"] == "0",
            run["start"]["gravity"],
        )
        check.equal(
            f"{what}: ... and shows that",
            highlighted_labels(folder / "start.png", run["start"], GRAVITY_CHOICES),
            ["Earth"],
        )
        for place, metres in GRAVITY_CHOICES.items():
            check(
                f"{what}: {place} has its gravity",
                gravity(place) == metres and shows(place, metres),
                run[place]["gravity"],
            )
            check.equal(
                f"{what}: ... and is the one that is lit",
                highlighted_labels(folder / f"{place}.png", run[place], GRAVITY_CHOICES),
                [place],
            )
            check(
                f"{what}: ... and stands beside Play once the list is closed",
                menu_says(run[f"{place}_closed"], place) and "Gravity" not in controls(run[f"{place}_closed"]),
                menu_texts(run[f"{place}_closed"])[:6],
            )
        check.equal(f"{what}: another gravity makes it a scene to save", run["Moon"]["scene_unsaved"], "1")
        check(
            f"{what}: the slider goes from 0 to 25 in steps of 0.1",
            (
                (gravity("least"), gravity("most")) == (0, 25)
                and abs(gravity("half") - 12.5) < 0.6
                and all_close([gravity("half") * 10], [round(gravity("half") * 10)], 1e-6)
            ),
            [gravity(name) for name in ("least", "half", "most")],
        )
        check.equal(
            f"{what}: with a gravity that no place has, none is lit",
            highlighted_labels(folder / "half.png", run["half"], GRAVITY_CHOICES),
            [],
        )
        check.equal(
            f"{what}: each drag of the slider is one step to undo",
            [gravity(f"undone_{n}") for n in (1, 2, 3)],
            [0, gravity("half"), 24.8],
        )
        check(
            f"{what}: the speed of time can be picked, and there is no graph",
            (
                set(others) <= set(controls(run["page_top"]))
                and not {"Graph", "Height"} & set(controls(run["page_top"]))
                and not menu_says(run["start"], "Not ready yet")
            ),
            menu_texts(run["start"]),
        )
        same = [
            key
            for key in run["undone_3"]
            if key in ("page", "shown", "parts", "gravity", "undo_steps", "controls", "source", "status")
        ]
        check(
            f"{what}: the speed of time changes nothing in the scene",
            all(run["others"][key] == run["undone_3"][key] for key in same) and len(same) >= 7,
            {key: run["others"][key] for key in same if run["others"][key] != run["undone_3"][key]},
        )
        check.equal(
            f"{what}: time goes at its usual speed until another is picked",
            (run["start"]["time_speed"], run["others"]["time_speed"]),
            ("1", "0.25"),
        )
        check(
            f"{what}: ... and the one that is picked stands beside Play",
            menu_says(run["start"], "Speed 1×") and menu_says(run["others"], "Speed ¼×"),
            menu_texts(run["others"])[:6],
        )
        for name, state in run.states.items(): check_tidy(check, f"{what}, {name}", state)

    run = simulate(folder, port, [
        "wait 0.3", gravities, "click-on Moon", *save_as("on the moon"), "state saved",
        gravities, "click-on Jupiter", "click-on Toolbox", "key cmd-z", "state undone_on_toolbox",
        "click-on World", gravities, "click-on Jupiter", "click-on Home", "click-on Undo", "state undone_on_home",
        *NEW_WORLD, "state new",
        *open_world("on the moon"), "wait 0.1", "state opened",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "the scene is saved with its gravity",
        (
            run["saved"]["scene_unsaved"] == "0"
            and 'gravity="1.6' in (folder / "scenes" / "on the moon" / "scene.xml").read_text()
        ),
        run["saved"]["scene_unsaved"],
    )
    check(
        "Undo on the Toolbox takes back the gravity",
        number(run["undone_on_toolbox"], "gravity") == 1.6 and run["undone_on_toolbox"]["shown"] == "Toolbox",
        run["undone_on_toolbox"]["gravity"],
    )
    check(
        "... and the button on Home does",
        number(run["undone_on_home"], "gravity") == 1.6 and run["undone_on_home"]["scene_unsaved"] == "0",
        run["undone_on_home"]["gravity"],
    )
    check("a new scene has the gravity of the Earth", number(run["new"], "gravity") == 9.8, run["new"]["gravity"])
    check(
        "... and the saved one has its own again",
        (
            number(run["opened"], "gravity") == 1.6
            and menu_says(run["opened"], "Moon")
            and run["opened"]["scene_unsaved"] == "0"
        ),
        run["opened"]["gravity"],
    )


def longest_frame_ms(log: pathlib.Path) -> float:
    rows = [line.split(",") for line in log.read_text().splitlines()[1:]]
    return max(float(row[1]) for row in rows if float(row[0]) > 1)


def build_files(check, root, port):
    folder = make_folder(root, "build-files", {})
    stls = folder / "stls"
    stls.mkdir()
    write_stl(stls / "wedge.stl", wedge_triangles())
    write_stl(stls / "huge.stl", [], count=40_000_000)
    os.truncate(stls / "huge.stl", STL_HEADER_BYTES + STL_BYTES_PER_TRIANGLE * 40_000_000)
    write_stl(stls / "cut-short.stl", wedge_triangles(), count=9)
    (stls / "empty.stl").touch()
    (stls / "letter.stl").write_text("Dear reader, this is not a mesh. " * 9)
    write_stl(stls / "damaged.stl", [((float("nan"), 0, 0), (1, 0, 0), (0, 1, 0))])
    bad = {
        "huge": (
            "huge.stl is too big: it has 40,000,000 triangles, and a part can have 1,000,000 at most. Make it "
            "simpler in a 3D program first."
        ),
        "cut-short": "cut-short.stl is cut short: it should have 9 triangles, but only 8 are there.",
        "empty": "empty.stl is empty.",
        "letter": "letter.stl is not an STL file, or it is damaged.",
        "damaged": "damaged.stl is damaged: some of its corners are not numbers.",
        "gone": "gone.stl is not there any more.",
    }
    log = folder / "frames.csv"
    dropped = [
        step
        for name in bad
        for step in (f"drop {stls / (name + '.stl')}", "wait 0.1", WAIT_FOR_FILES, f"state {name}")
    ]
    run = simulate(folder, port, [
        "wait 1", f"drop {stls / 'wedge.stl'}", "wait 0.1", WAIT_FOR_FILES, "state wedge",
        *dropped, f"drop {stls / 'wedge.stl'}", "wait 0.1", WAIT_FOR_FILES, "state again",
        "click-on View", f"drop {stls / 'wedge.stl'}", "wait 0.1", WAIT_FOR_FILES, "state elsewhere",
        "quit",
    ], STUDIO_STYLE + ["--frame-log", log])
    check.ran_clean(run)
    part = added_parts(run["wedge"]).get("wedge")
    check(
        "a dropped STL file becomes a part, in millimetres",
        (
            part
            and part.shape == "stl"
            and all_close(part.size, [6, 3, 2], 1e-4)
            and run["wedge"]["status"] == "Added wedge."
        ),
        (run["wedge"]["status"], part),
    )
    check(
        "... on the table and picked",
        (
            part
            and all_close([part.middle[2]], [table_top_cm(run["wedge"]) + 1], 1e-4)
            and run["wedge"]["picked"] == "wedge"
        ),
        part,
    )
    for name, words in bad.items():
        check(
            f"{name}: what is wrong is said",
            (run[name]["status"], run[name]["status_is_warning"]) == (words, "1"),
            run[name]["status"],
        )
        check.equal(f"{name}: ... and the scene is as it was", run[name]["parts"], run["wedge"]["parts"])
    check(
        "afterwards a good file is taken as before",
        list(added_parts(run["again"])) == ["wedge", "wedge-2"],
        run["again"]["parts"],
    )
    check(
        "a file dropped on another page is added too, and Home opens",
        len(added_parts(run["elsewhere"])) == 3 and run["elsewhere"]["shown"] == "Home",
        (run["elsewhere"]["shown"], run["elsewhere"]["parts"]),
    )
    check(
        "the window never waits for a file",
        longest_frame_ms(log) < 400,
        f"{longest_frame_ms(log):.0f} ms in one frame",
    )


def build_limits(check, root, port):
    folder = make_folder(root, "build-limits", {})
    small = wedge_triangles(1.5, 1.5, 1.5)
    field = [
        tuple((x + 2 * column, y + 2 * row, z) for x, y, z in triangle)
        for row in range(30)
        for column in range(30)
        for triangle in small
    ]
    write_stl(folder / "big.stl", field, times=125)
    write_stl(folder / "stacked.stl", wedge_triangles(), times=112_500)
    big, copy, log = f"drop {folder / 'big.stl'}", "click-on Copy", folder / "frames.csv"
    run = simulate(folder, port, [
        "wait 1",
        f"drop {folder / 'stacked.stl'}",
        "wait 0.1",
        WAIT_FOR_FILES,
        "wait 1",
        "state stacked",
        "click-on Delete",
        big,
        "wait 0.1",
        WAIT_FOR_FILES,
        copy,
        copy,
        "state three",
        copy,
        "state fourth_copy",
        big,
        "wait 0.1",
        WAIT_FOR_FILES,
        "state fourth_file",
        *ADD_BOX,
        "state box",
        "click-on Undo",
        "click-on Undo",
        copy,
        "state room_again",
        "quit",
    ], STUDIO_STYLE + ["--frame-log", log])
    seconds_to_close = time.time() - (folder / "states" / "room_again.txt").stat().st_mtime
    check(
        "it closes soon, though it is still working out the shapes of big parts",
        seconds_to_close < 10,
        f"{seconds_to_close:.1f} s",
    )
    check.ran_clean(run)
    check(
        "a file of triangles that all lie in one place becomes a part",
        list(added_parts(run["stacked"])) == ["stacked"],
        run["stacked"]["parts"],
    )
    three = added_parts(run["three"])
    check(
        "a big file fits three times",
        len(three) == 3 and run["three"]["status_is_warning"] == "0",
        run["three"]["parts"],
    )
    check(
        "a fourth copy is refused, and why is said",
        (
            len(added_parts(run["fourth_copy"])) == 3
            and run["fourth_copy"]["status"].startswith("Another big")
            and "too big together" in run["fourth_copy"]["status"]
        ),
        run["fourth_copy"]["status"],
    )
    check(
        "... and so is the file once more",
        (
            len(added_parts(run["fourth_file"])) == 3
            and run["fourth_file"]["status"] == "big does not fit: the STL parts in this world are too big together."
        ),
        run["fourth_file"]["status"],
    )
    check("a shape still fits", len(added_parts(run["box"])) == 4, run["box"]["parts"])
    check(
        "with one taken away there is room for a copy again",
        len(added_parts(run["room_again"])) == 3 and run["room_again"]["status_is_warning"] == "0",
        (run["room_again"]["parts"], run["room_again"]["status"]),
    )
    check(
        "the window does not stand still for any of it",
        longest_frame_ms(log) < 400,
        f"{longest_frame_ms(log):.0f} ms in one frame",
    )


def build_scenes(check, root, port):
    folder = make_folder(root, "build-scenes", {})
    write_stl(folder / "wedge.stl", wedge_triangles())
    of_scene = ("parts", "floor_cm", "eye", "heading_deg", "pitch_deg", "table_grid", "grids")
    seen = lambda state: [state[key] for key in of_scene]
    build = [
        *set_table(width=75, depth=40, height=9, x=15), *add_from_toolbox("Table"),
        *(
            step
            for field, value in (("height", 3), ("width", 52), ("depth", 40))
            for step in type_in(f"Part {field}", str(value))
        ),
        *type_in("Turn about Z", "20"), "click-on Orange", *add_from_toolbox("SO-101"), *type_in("Turn about Z", "-15"),
        *ADD_BOX, *type_in("Part width", "7.77"), *type_in("Turn about Z", "33"), "click-on Purple",
        *add_from_toolbox("Ball", "Cylinder"), *type_in("Turn about X", "90"), f"drop {folder / 'wedge.stl'}",
        "wait 0.1", WAIT_FOR_FILES, *type_in("Turn about Y", "-25"), "click-on Copy",
    ]
    run = simulate(folder, port, [
        "wait 0.3", *build, "key g", "drag 60 400 130 380", "wait 1.6", "drag 60 400 60 400", "wait 1.6", "state built",
        "shot built", *save_as("my bench"), "state saved",
        *ADD_BOX, "state changed",
        "click-on Undo", "state changed_back",
        *NEW_WORLD, "state new",
        "key 1", WAIT_FOR_CAMERA, *GO_TO_WORLD_PAGE, "wait 0.1", "state choosing",
        "click-on Home", *open_world("my bench"), WAIT_FOR_CAMERA, "state opened",
        "wait 0.3", "shot opened", *NEW_WORLD, *add_from_toolbox("Ball"), "click-on World", FOCUS_SCENE_NAME,
        "wait 0.1", "type ^my bench", "click-on Save", "state name_taken",
        "click-on Home", "click-on Undo", "click-on Undo", "state undone_to_opened",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    built, saved, opened = run["built"], run["saved"], run["opened"]
    check(
        "what was built is not saved yet",
        (built["scene_unsaved"], built["scene"]) == ("1", ""),
        built["scene_unsaved"],
    )
    check(
        "Save saves it under the name typed",
        (saved["scene_unsaved"], saved["scene"], saved["status"]) == ("0", "my bench", "Saved my bench."),
        saved["status"],
    )
    files = sorted(p.name for p in (folder / "scenes" / "my bench").iterdir())
    check(
        "... with the STL file in it once, though two parts have it",
        len(files) == 2 and files[1] == "scene.xml" and files[0].endswith(".stl"),
        files,
    )
    check(
        "a change makes it unsaved, and undoing that saved again",
        (run["changed"]["scene_unsaved"], run["changed_back"]["scene_unsaved"]) == ("1", "0"),
        run["changed_back"]["scene_unsaved"],
    )
    check(
        "New leaves only the arm and the table",
        list(things(run["new"])) == ["SO-101", "table"] and run["new"]["scene"] == "",
        run["new"]["parts"],
    )
    check("Open lists the scenes there are", "my bench" in controls(run["choosing"]), run["choosing"]["controls"])
    check(
        "opened, every part, table and robot, the grid and the view are as they were saved",
        seen(opened) == seen(built),
        list(zip(seen(opened), seen(built))),
    )
    check(
        "... and it is known as saved",
        (opened["scene"], opened["scene_unsaved"], opened["status"]) == ("my bench", "0", "Opened my bench."),
        opened["status"],
    )
    width, height, first = png_pixels(folder / "built.png")
    second = png_pixels(folder / "opened.png")[2]
    view = 3 * (width * 840 // 1280)
    rows = between_chips_and_message(height)
    differing = sum(
        1
        for a, b in zip(first[rows], second[rows])
        for x in range(0, view, 3)
        if largest_difference(a[x:x + 3], b[x:x + 3]) > 2
    )
    check("... and the picture is the same", differing == 0, f"{differing} pixels differ")
    taken = run["name_taken"]
    check(
        "another scene is not written over",
        taken["status"].startswith("There is already a world called my bench.") and taken["scene_unsaved"] == "1",
        taken["status"],
    )
    check(
        "undo goes back to the scene that was open",
        run["undone_to_opened"]["parts"] == opened["parts"] and run["undone_to_opened"]["scene"] == "my bench",
        run["undone_to_opened"]["scene"],
    )

    scenes = folder / "scenes"
    text = (scenes / "my bench" / "scene.xml").read_text()
    for name, broken in {
        "cut": text[:400],
        "newer": text.replace('version="3"', 'version="7"'),
        "no file": text.replace(files[0], "lost.stl"),
        "wrong": text.replace('hue="0.', 'hue="-0.'),
    }.items():
        (scenes / name).mkdir()
        (scenes / name / "scene.xml").write_text(broken)
    words = {
        "cut": "its scene.xml is damaged.",
        "newer": "it was saved by a newer version of the simulator.",
        "no file": "lost.stl is not there any more.",
        "wrong": "is missing or wrong.",
    }
    for style in ("studio", "traced"):
        opened_anew = ["wait 0.5", *open_world("my bench"), WAIT_FOR_CAMERA, "state opened"]
        tries = [step for name in words for step in (*open_world(name), f"state {name}")]
        run = simulate(
            folder,
            port,
            opened_anew + (tries if style == "studio" else ["wait-for traced done 20"]) + ["state end", "quit"],
            ["--style", style],
        )
        check.ran_clean(run)
        check(
            f"{style}: opened in a new run of the program it is the same",
            seen(run["opened"]) == seen(built),
            list(zip(seen(run["opened"]), seen(built))),
        )
        if style == "traced":
            continue
        for name, why in words.items():
            said = run[name]
            check(
                f"a scene that is broken ({name}) is not opened, and the reason is said",
                (
                    said["status"].startswith(f"Could not open {name}: ")
                    and said["status"].endswith(why)
                    and said["status_is_warning"] == "1"
                ),
                said["status"],
            )
            check(
                f"... and the scene that was open stays ({name})",
                said["parts"] == run["opened"]["parts"] and said["scene"] == "my bench",
                said["scene"],
            )

    run = simulate(folder, port, [
        "wait 0.4", *open_world("my bench"), "state opened",
        *open_world("my bench"), "state again",
        "click-on Undo", "wait 0.1", "state undone",
        *NEW_WORLD, *ADD_BOX, *type_in("Part X", "24.8"), *save_as("one box"), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "opening the scene that is open is one step",
        number(run["again"], "undo_steps") == number(run["opened"], "undo_steps") + 1,
        run["again"]["undo_steps"],
    )
    undone = run["undone"]
    check(
        "... and after its Undo the scene still counts as saved",
        (undone["scene"], undone["scene_unsaved"], undone["undo_steps"], undone["parts"]) == (
            "my bench",
            "0",
            run["opened"]["undo_steps"],
            run["opened"]["parts"],
        ),
        (undone["scene_unsaved"], undone["undo_steps"]),
    )

    file = scenes / "one box" / "scene.xml"
    x, width = 0.2477409103746701, 0.0412345678901
    assert all(metres * 100 / 100 != metres for metres in (x, width))
    before, box = file.read_text().split('<part name="box-1"')
    for side, metres in {"x": x, "width": width}.items():
        box = re.sub(rf'\b{side}="[^"]*"', f'{side}="{metres!r}"', box, count=1)
    file.write_text(f'{before}<part name="box-1"{box}')
    esc = lambda field, name: [f"click-on {field}", "type ^20", "state typing", "key esc", "wait 0.1", f"state {name}"]
    run = simulate(folder, port, [
        "wait 0.4", *open_world("one box"), "click-on box-1", "state opened",
        *esc("Part X", "place"), *esc("Part width", "size"), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check.equal("typing a number makes the scene unsaved", run["typing"]["scene_unsaved"], "1")
    for name in ("place", "size"):
        now = run[name]
        check.equal(
            f"Esc puts the {name} back to the last digit: the scene is saved as before, with nothing more to undo",
            (now["scene_unsaved"], now["undo_steps"], now["parts"]),
            ("0", run["opened"]["undo_steps"], run["opened"]["parts"]),
        )


def build_leaving(check, root, port):
    folder = make_folder(root, "build-leaving", {})
    scene = lambda name: (folder / "scenes" / name / "scene.xml").read_text()
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, *save_as("first"), *add_from_toolbox("Ball"), *save_as("second"), "state second",
        "click-on Undo", "state undone",
        *add_from_toolbox("Cylinder"), "click-on Save", "wait 0.1", WAIT_FOR_FILES, "state saved_again",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "undo after saving under another name keeps that name",
        (
            run["undone"]["scene"],
            run["undone"]["scene_unsaved"],
            list(added_parts(run["undone"])),
        ) == ("second", "1", ["box-1"]),
        run["undone"]["scene"],
    )
    check(
        "... so that the next Save goes there",
        run["saved_again"]["status"] == "Saved second." and "cylinder-1" in scene("second"),
        run["saved_again"]["status"],
    )
    check(
        "... and leaves the first scene alone",
        "box-1" in scene("first") and "cylinder-1" not in scene("first") and "ball-1" not in scene("first"),
        scene("first"),
    )

    (folder / "scenes" / "half").mkdir()
    (folder / "scenes" / "half" / "wedge.stl").touch()
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, *GO_TO_WORLD_PAGE, "wait 0.1", "state choosing",
        "click-on Home", *save_as("half"), "state saved_half",
        "quit",
    ], STUDIO_STYLE)
    check(
        "a folder without a scene in it is not offered to open",
        "half" not in controls(run["choosing"]) and "first" in controls(run["choosing"]),
        run["choosing"]["controls"],
    )
    check(
        "... and its name can still be used",
        run["saved_half"]["status"] == "Saved half." and "box-1" in scene("half"),
        run["saved_half"]["status"],
    )

    open_first = [*GO_TO_WORLD_PAGE, "wait 0.1", "click-on first", "click-on Open"]
    run = simulate(folder, port, [
        "wait 0.3", *add_from_toolbox("Ball"), *NEW_WORLD, "state asked_new",
        "click-on Cancel", "state cancelled",
        *NEW_WORLD, "key esc", "state escaped",
        *open_first, "state asked_open",
        "click-on Do not save", "wait 0.1", WAIT_FOR_FILES, "state opened",
        "click-on Home", "click-on Undo", "state undone",
        *open_first, "click-on Save it first", "wait 0.1", WAIT_FOR_FILES, "wait 0.1", WAIT_FOR_FILES,
        "state saved_and_opened",
        "click-on Home", *NEW_WORLD, "state new",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "New asks first when something is not saved",
        (
            {"Save it first", "Do not save", "Cancel"} <= set(controls(run["asked_new"]))
            and "ball-1" in added_parts(run["asked_new"])
            and "start a new one?" in run["asked_new"]["status"]
        ),
        run["asked_new"]["status"],
    )
    check(
        "... Cancel and Esc go on",
        all("ball-1" in added_parts(run[name]) and "+ Box" in controls(run[name]) for name in ("cancelled", "escaped")),
        run["escaped"]["controls"],
    )
    check("Open asks too", "open first?" in run["asked_open"]["status"], run["asked_open"]["status"])
    check(
        "... without saving it opens the other one",
        list(added_parts(run["opened"])) == ["box-1"] and run["opened"]["scene"] == "first",
        run["opened"]["parts"],
    )
    check(
        "... and undo still brings the unsaved one back",
        list(added_parts(run["undone"])) == ["ball-1"] and run["undone"]["scene"] == "",
        (run["undone"]["parts"], run["undone"]["scene"]),
    )
    check(
        "... and saving first does both",
        run["saved_and_opened"]["scene"] == "first" and "ball-1" in scene("world-01"),
        run["saved_and_opened"]["scene"],
    )
    check(
        "with nothing unsaved New does not ask",
        added_parts(run["new"]) == {} and run["new"]["scene"] == "",
        run["new"]["parts"],
    )


def build_quit(check, root, port):
    folder = make_folder(root, "build-quit", {})
    scenes = folder / "scenes"
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, "click-on View", "close", "wait 0.2", "state asked",
        "click-on Cancel", "wait 0.2", "state stayed",
        "click-on SO-101", "close", "wait 0.2", "state asked_on_arm",
        "click-on Cancel", "close", "wait 0.2", "click-on Save and quit", "wait 5", "state still_there",
    ], STUDIO_STYLE)
    check(
        "closing the window asks, whatever page is open",
        {"Save and quit", "Quit without saving", "Cancel"} <= set(controls(run["asked"])),
        run["asked"]["controls"],
    )
    check(
        "... with nothing else to press on that page",
        (
            not {"Shoulder pan", "Play physics", "+ Box"} & set(controls(run["asked_on_arm"]))
            and "Save and quit" in controls(run["asked_on_arm"])
        ),
        run["asked_on_arm"]["controls"],
    )
    check(
        "Cancel goes on",
        "Save and quit" not in controls(run["stayed"]) and "box-1" in added_parts(run["stayed"]),
        run["stayed"]["controls"],
    )
    check(
        "Save and quit does both",
        run.code == 0 and "still_there" not in run.states and [p.name for p in scenes.iterdir()] == ["world-01"],
        (run.code, list(run.states)),
    )
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, "close", "wait 0.2", "click-on Quit without saving", "wait 5", "state after",
    ], STUDIO_STYLE)
    check(
        "Quit without saving only quits",
        run.code == 0 and "after" not in run.states and [p.name for p in scenes.iterdir()] == ["world-01"],
        (run.code, list(run.states)),
    )
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, "click-on Undo", "close", "wait 5", "state after",
    ], STUDIO_STYLE)
    check(
        "with nothing unsaved it quits at once",
        run.code == 0 and "after" not in run.states,
        (run.code, list(run.states)),
    )
