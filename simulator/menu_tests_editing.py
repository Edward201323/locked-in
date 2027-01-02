import colorsys
import math
import re
import shutil

from camera import FIELD_OF_VIEW_DEGREES, Eye, add, all_close, cross, dot, turned_axes
from menu_state import (
    added_parts, check_nothing_overlaps, check_tidy, controls, explorer_rows, handles_on_screen, labels_in_section,
    largest_difference, materials, menu_says, menu_texts, number, numbers, table_size_and_place, table_top_cm, things,
    toolbox_tiles,
)
from menu_steps import (
    ADD_BOX, FOCUS_PART_NAME, FOCUS_SEARCH, FOCUS_TOOLBOX_SEARCH, HOME_PAGE_LABELS, JOINT_NAMES, LOOK_FROM,
    LOW_LEGLESS_TABLE, NEW_WORLD, RECORDING_LABELS, WAIT_FOR_CAMERA, WAIT_FOR_FILES, add_from_toolbox, labels_with_rail,
    open_world, play_on_real_arm, set_material, set_table, type_in,
)
from pictures import between_chips_and_message, png_pixels
from scene_files import wedge_triangles
from simulator_run import STUDIO_STYLE, make_folder, simulate, wave_samples, write_stl


def build_parts(check, root, port):
    folder = make_folder(root, "build-parts", {})
    run = simulate(folder, port, [
        "wait 0.3", "wait 0.1", "state empty",
        *set_table(**LOW_LEGLESS_TABLE), *ADD_BOX, *add_from_toolbox("Ball", "Cylinder"), "state added",
        "click-on box-1", "state chosen",
        *type_in("Part Y", "-17"), *type_in("Part width", "12"), *type_in("Part height", "2.5"), "state resized",
        "click-on Keep proportions", *type_in("Part width", "6"), "state in_proportion",
        *type_in("Part X", "3"), *type_in("Part Y", "-15.5"), *type_in("Part up", "7"), "state placed",
        *type_in("Part X", "70"), "state in_the_air",
        "click-on Put down", "state on_floor",
        "click-on Undo", "click-on Undo", "click-on Turn about X", "type ^90", "key tab", "type ^20", "key tab",
        "type ^-45", "key enter", "state turned",
        "click-on Green", "state green",
        "click-on More colors", "slide Hue 0.5", "slide Strength 1", "slide Brightness 0", "state own_color",
        "click-on Copy", "state copied",
        "click-on Copy", "state copied_again",
        "key delete", "state deleted",
        "key cmd-z", "state undone",
        FOCUS_PART_NAME, "wait 0.1", "type ^left wall", "key enter", "state named",
        "click-on Part width", "type ^900", "state too_wide",
        "type ^-", "state no_number",
        "key esc", "state left_alone",
        "click-on ball-1", "dragpart ball-1 -120 -30", "wait 1.6", "state dragged",
        "key cmd-z", "state dragged_back",
        "drag 60 400 60 400", "wait 1.6", "state clicked_beside",
        "dragpart cylinder-1 0 0", "wait 1.6", "state clicked_part",
        "drag 60 400 160 400", "wait 1.6", "state camera_turned",
        "click-on View", "key delete", "state elsewhere",
        "dragpart ball-1 60 0", "wait 1.6", "state dragged_elsewhere",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    empty, added = run["empty"], run["added"]
    check(
        "the page begins with the arm and the table, and nothing else",
        empty["controls"] == labels_with_rail(HOME_PAGE_LABELS) and list(things(empty)) == ["SO-101", "table"],
        empty["controls"],
    )
    check(
        "a new scene has nothing to save or undo",
        (empty["scene_unsaved"], empty["undo_steps"], empty["scene"]) == ("0", "0", ""),
        empty["scene_unsaved"],
    )
    now = added_parts(added)
    check(
        "+ Box and the Toolbox add their shapes",
        [(p.name, p.shape) for p in now.values()] == [("box-1", "box"), ("ball-1", "ball"), ("cylinder-1", "cylinder")],
        added["parts"],
    )
    check(
        "... each in a colour and a place of its own",
        len({tuple(p.color) for p in now.values()}) == 3 and len({tuple(p.place) for p in now.values()}) == 3,
        added["parts"],
    )
    top = table_top_cm(added)
    check(
        "... standing on the table",
        all(all_close([p.middle[2]], [top + p.size[2] / 2], 1e-4) for p in now.values()),
        added["parts"],
    )
    check(
        "the newest is the one picked, with its own fields",
        (
            added["picked"] == "cylinder-1"
            and {
                "Copy", "Delete", "Part width", "Turn about Z", "Material", "More colors", "Mass",
            } <= set(controls(added))
        ),
        added["controls"],
    )
    check.equal("clicking a part in the list picks it", run["chosen"]["picked"], "box-1")

    box = lambda name, part="box-1": added_parts(run[name])[part]
    check("a size is typed in for each side", all_close(box("resized").size, [12, 4, 2.5]), box("resized").size)
    check(
        "... and the part still stands on the table",
        all_close([box("resized").middle[2]], [top + 1.25], 1e-4),
        box("resized").middle,
    )
    check(
        "with proportions kept the other sides follow",
        all_close(box("in_proportion").size, [6, 2, 1.25]),
        box("in_proportion").size,
    )
    check(
        "a place is typed in",
        all_close(box("placed").place, [3, -15.5, 7]) and all_close([box("placed").middle[2]], [top + 4 + 0.625], 1e-4),
        box("placed").middle,
    )
    check(
        "beside the table it stays as high",
        all_close(box("in_the_air").place, [70, -15.5, 7]) and run["in_the_air"]["picked_hangs"] == "1",
        box("in_the_air").place,
    )
    check(
        "... and Put down puts it on the floor",
        all_close([box("on_floor").middle[2]], [top - 3 + 0.625], 1e-3) and run["on_floor"]["picked_hangs"] == "0",
        box("on_floor").middle,
    )
    check(
        "turns are typed in, and Tab goes to the next",
        all_close(box("turned").turns, [90, 20, -45]),
        box("turned").turns,
    )
    check(
        "... and its lowest point stays where it was",
        box("turned").middle[2] > top + 4 + 0.625,
        box("turned").middle,
    )
    check("a swatch colours it", box("green").color != box("turned").color, box("green").color)
    check("... and the sliders do", all_close(box("own_color").color, [0.5, 1, 0], 0.02), box("own_color").color)

    original, copy = box("copied"), box("copied", "box-2")
    looks = lambda part: (part.size, part.turns, part.color, part.shape)
    check(
        "Copy makes one just like it, beside it",
        looks(copy) == looks(original) and copy.place != original.place,
        copy,
    )
    check(
        "... and picks it",
        run["copied"]["picked"] == "box-2" and run["copied_again"]["picked"] == "box-3",
        run["copied_again"]["picked"],
    )
    check(
        "Delete takes the picked one away",
        "box-3" not in added_parts(run["deleted"]) and len(added_parts(run["deleted"])) == 4,
        run["deleted"]["parts"],
    )
    check(
        "... and Cmd-Z brings it back as it was",
        run["undone"]["parts"] == run["copied_again"]["parts"] and run["undone"]["picked"] == "box-3",
        run["undone"]["parts"],
    )
    check(
        "a part can be named",
        "left wall" in added_parts(run["named"]) and run["named"]["picked"] == "left wall",
        run["named"]["parts"],
    )

    check(
        "a size that cannot be is not taken, and the limits are said",
        (
            (run["too_wide"]["status"], run["too_wide"]["status_is_warning"]) == ("Part width can be 0.48 to 100.", "1")
            and run["too_wide"]["parts"] == run["named"]["parts"]
        ),
        run["too_wide"]["status"],
    )
    check(
        "... nor is what is no number",
        run["no_number"]["parts"] == run["named"]["parts"],
        run["no_number"]["status"],
    )
    check(
        "Esc leaves the field as it was",
        run["left_alone"]["parts"] == run["named"]["parts"] and run["left_alone"]["editing"] == "0",
        run["left_alone"]["parts"],
    )

    before, after = box("left_alone", "ball-1"), box("dragged", "ball-1")
    check(
        "a part is dragged with the mouse, and stays on the table",
        after.place != before.place and after.place[2] == 3 and all_close([after.middle[2]], [before.middle[2]], 1e-6),
        (before.place, after.place),
    )
    heading, eye = math.radians(number(run["dragged"], "heading_deg")), numbers(run["dragged"], "eye")
    moved = [after.middle[i] - before.middle[i] for i in range(2)]
    to_the_right = moved[0] * math.sin(heading) - moved[1] * math.cos(heading)
    ahead = [after.middle[i] - 100 * eye[i] for i in range(3)]
    pitch = math.radians(number(run["dragged"], "pitch_deg"))
    depth = (ahead[0] * math.cos(heading) + ahead[1] * math.sin(heading)) * math.cos(pitch) + ahead[2] * math.sin(pitch)
    check(
        "... as far to the left as the mouse went",
        abs(to_the_right / (-120 * depth * 2 * math.tan(math.radians(FIELD_OF_VIEW_DEGREES / 2)) / 800) - 1) < 0.1,
        (moved, to_the_right, depth),
    )
    check.equal("... which is one step to undo", run["dragged_back"]["parts"], run["left_alone"]["parts"])
    check.equal("... and does not turn the camera", run["dragged"]["heading_deg"], run["left_alone"]["heading_deg"])
    check.equal("a click beside the parts picks none", run["clicked_beside"]["picked"], "")
    check(
        "a click on a part picks it, and leaves it where it is",
        run["clicked_part"]["picked"] == "cylinder-1" and run["clicked_part"]["parts"] == run["dragged_back"]["parts"],
        run["clicked_part"]["picked"],
    )
    check(
        "dragging beside the parts turns the camera, and the part stays picked",
        (
            run["camera_turned"]["heading_deg"] != run["clicked_part"]["heading_deg"]
            and run["camera_turned"]["picked"] == "cylinder-1"
        ),
        (run["camera_turned"]["heading_deg"], run["camera_turned"]["picked"]),
    )
    check(
        "on another page neither Delete nor the mouse changes a part",
        run["elsewhere"]["parts"] == run["dragged_elsewhere"]["parts"] == run["dragged_back"]["parts"],
        run["dragged_elsewhere"]["parts"],
    )


def home_tools(check, root, port):
    folder = make_folder(root, "home-tools", {})
    drag = lambda across, name: [f"dragpart box-1 {across} 0", "wait 1.6", f"state {name}"]
    picking = [
        step
        for tool in ("Select", "Scale", "Rotate")
        for step in (
            "key 1",
            WAIT_FOR_CAMERA,
            "click-on Workspace",
            f"click-on {tool}",
            *drag(0, tool + "_clicked"),
            "click-on Workspace",
            *drag(90, tool + "_dragged"),
        )
    ]
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        *ADD_BOX, *type_in("Part X", "28"), "state built",
        *picking, "key 1", WAIT_FOR_CAMERA, "click-on Move", "click-on Workspace", *drag(90, "moved"), "click-on Undo",
        "state moved_back",
        "dragpart box-1 90 0", "wait 0.6", "state dragging",
        "key esc", "wait 0.1", "state given_up",
        "wait 1.4", "state let_go",
        "click-on Toolbox", *drag(60, "dragged_on_toolbox"), *drag(0, "clicked_on_toolbox"), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    built = run["built"]
    check.equal("Move is the tool to begin with", run["start"]["tool"], "move")
    for tool in ("Select", "Scale", "Rotate"):
        clicked, dragged = run[tool + "_clicked"], run[tool + "_dragged"]
        check(
            f"{tool}: a click on a part picks it",
            (
                (clicked["tool"], clicked["picked"]) == (tool.lower(), "box-1")
                and clicked["heading_deg"] == built["heading_deg"]
            ),
            (clicked["tool"], clicked["picked"]),
        )
        check(
            f"{tool}: a drag over a part turns the camera, and picks nothing",
            dragged["heading_deg"] != clicked["heading_deg"] and dragged["picked"] == "",
            (dragged["heading_deg"], dragged["picked"]),
        )
        check(
            f"{tool}: ... and the part stays where it is",
            clicked["parts"] == dragged["parts"] == built["parts"],
            dragged["parts"],
        )
    moved = run["moved"]
    check(
        "Move: a drag takes the part along and picks it, and the camera stays",
        (
            moved["parts"] != built["parts"]
            and moved["picked"] == "box-1"
            and moved["heading_deg"] == built["heading_deg"]
        ),
        (moved["parts"], moved["picked"]),
    )
    check.equal("... in one step to undo", run["moved_back"]["parts"], built["parts"])
    check(
        "Esc in the middle of a drag puts the part back",
        (
            run["dragging"]["parts"] != built["parts"]
            and run["given_up"]["parts"] == built["parts"]
            and run["given_up"]["undo_steps"] == run["moved_back"]["undo_steps"]
        ),
        run["given_up"]["parts"],
    )
    check(
        "... and what is left of the drag moves neither it nor the camera",
        (run["let_go"]["parts"], run["let_go"]["heading_deg"]) == (built["parts"], built["heading_deg"]),
        run["let_go"]["heading_deg"],
    )
    check(
        "parts are dragged with the Toolbox open too, and it stays open",
        run["dragged_on_toolbox"]["parts"] != built["parts"] and run["dragged_on_toolbox"]["shown"] == "Toolbox",
        run["dragged_on_toolbox"]["shown"],
    )
    check(
        "... and a click on one shows it on Home",
        (run["clicked_on_toolbox"]["shown"], run["clicked_on_toolbox"]["picked"]) == ("Home", "box-1"),
        run["clicked_on_toolbox"]["shown"],
    )


def pull_side(state: dict, name: str, handle: str, longer: float, carries_arm=False) -> tuple[float, float]:
    part, eye, axis, end = things(state)[name], Eye(state), "xyz".index(handle[1]), 1 if handle[0] == "+" else -1
    axes = turned_axes(part.turns)
    out = [end * v for v in axes[axis]]
    side = add(part.middle, out, part.size[axis] / 2)
    away = longer / 2 * (1 + out[2] * abs(out[2]) * (-1 if carries_arm else 1))
    pressed = handles_on_screen(state)[handle]
    beyond = min(
        (n / 100 for n in range(-3000, 3000)),
        key=lambda cm: math.dist(eye.on_screen(add(side, out, cm)), pressed),
    )
    begin, to = eye.on_screen(add(side, out, beyond)), eye.on_screen(add(side, out, beyond + away))
    return to[0] - begin[0], to[1] - begin[1]


def degrees_between(state: dict, name: str, axis: int, begin, to) -> float:
    part, eye = things(state)[name], Eye(state)
    about = [turned_axes([0, part.turns[1], part.turns[2]])[0], turned_axes([0, 0, part.turns[2]])[1], [0, 0, 1]][axis]
    at = []
    for spot in (begin, to):
        ray = eye.ray(spot)
        far = dot(add(part.middle, eye.at, -1), about) / dot(ray, about)
        at.append(add(add(eye.at, ray, far), part.middle, -1))
    return math.degrees(math.atan2(dot(cross(at[0], at[1]), about), dot(at[0], at[1])))


def scaling(check, root, port):
    folder = make_folder(root, "scaling", {})
    boxes = {
        "upright": [
            *ADD_BOX, *type_in("Part X", "14"), *type_in("Part Y", "-14"), *type_in("Part width", "5"),
            *type_in("Part depth", "4"), *type_in("Part height", "3"),
        ],
        "turned": [
            *ADD_BOX, *type_in("Part X", "14"), *type_in("Part Y", "-14"), *type_in("Part up", "4"),
            *type_in("Turn about X", "20"), *type_in("Turn about Y", "-35"), *type_in("Turn about Z", "50"),
        ],
    }
    for size, how in (((1280, 800), "upright"), ((900, 600), "turned")):
        build = boxes[how]
        what = f"{size[0]} x {size[1]}, {how}"
        shown = [step for view, go in LOOK_FROM.items() for step in (*go, f"state {view}")]
        look = simulate(folder, port, [
            "wait 0.3", *set_table(**LOW_LEGLESS_TABLE), *build, "click-on Scale", *shown, "quit",
        ], STUDIO_STYLE + ["--size", *size])
        check.ran_clean(look)
        tries = [
            (view, handle, (1, -1)[n % 2])
            for view in LOOK_FROM
            for n, handle in enumerate(handles_on_screen(look[view]))
        ]
        check(
            f"{what}: each number has a handle from all sides together, and at least two of them from every one",
            (
                {handle[1] for _, handle, _ in tries} == set("xyz")
                and all(len({handle[1] for handle in handles_on_screen(look[view])}) >= 2 for view in LOOK_FROM)
            ),
            tries,
        )
        steps, last = [], None
        for view, handle, longer in tries:
            right, down = pull_side(look[view], "box-1", handle, longer)
            steps += [
                *(LOOK_FROM[view] if view != last else []), f"draghandle {handle} {right:.2f} {down:.2f}", "wait 1.6",
                f"state {view}{handle}{longer}",
                "click-on Undo", f"state {view}{handle}{longer}_undone",
            ]
            last = view
        run = simulate(folder, port, [
            "wait 0.3", *set_table(**LOW_LEGLESS_TABLE), *build, "click-on Scale", *steps, "quit",
        ], STUDIO_STYLE + ["--size", *size], timeout=300)
        check.ran_clean(run)
        for view, handle, longer in tries:
            before, after, undone = look[view], run[f"{view}{handle}{longer}"], run[f"{view}{handle}{longer}_undone"]
            was, now, axis = added_parts(before)["box-1"], added_parts(after)["box-1"], "xyz".index(handle[1])
            wanted = [side + (longer if i == axis else 0) for i, side in enumerate(was.size)]
            check(
                f"{what}, {view}: {handle} makes that side {longer} cm longer, as far as the mouse goes, and no other",
                all_close(now.size, wanted, 0.11),
                (was.size, now.size),
            )
            check(
                f"{what}, {view}: {handle} leaves the part where it stands",
                all_close(now.place + now.turns, was.place + was.turns, 1e-6),
                (was.place, now.place),
            )
            check(
                f"{what}, {view}: {handle} does not turn the camera",
                all_close(
                    [number(after, k) for k in ("heading_deg", "pitch_deg")],
                    [number(before, k) for k in ("heading_deg", "pitch_deg")],
                    1e-4,
                ),
                after["heading_deg"],
            )
            check(
                f"{what}, {view}: one Undo takes back the drag of {handle}",
                undone["parts"] == before["parts"] and number(after, "undo_steps") == number(undone, "undo_steps") + 1,
                undone["parts"],
            )


def scaling_under_arm(check, root, port):
    folder = make_folder(root, "scaling-under-arm", {})
    longer = {"table": 4, "table lower": -1, "table deeper": 1, "box under the arm": 2, "second table": 4, "box": 3}
    grips = {
        "table": "-z",
        "table lower": "-z",
        "table deeper": "+y",
        "box under the arm": "-z",
        "second table": "+z",
        "box": "+z",
    }
    names = {"box under the arm": "box-2", "second table": "table-2", "box": "box-1"}
    under_arm = [
        "click-on SO-101", *type_in("Part up", "12"), *ADD_BOX, *type_in("Part X", "0"), *type_in("Part Y", "0"),
        *type_in("Part width", "16"), *type_in("Part depth", "16"), "click-on SO-101", "click-on Put down",
        "click-on box-2",
    ]
    picks = {
        "table": ["click-on table"],
        "table lower": [],
        "table deeper": [],
        "second table": [
            *add_from_toolbox("Table"), *type_in("Part height", "3"), *type_in("Part width", "14"),
            *type_in("Part depth", "14"), *type_in("Part Y", "34"), *type_in("Part X", "9"),
        ],
        "box": ["click-on box-1"],
        "box under the arm": under_arm,
    }
    for size in ((1280, 800), (900, 600)):
        def steps(pulls: dict) -> list[str]:
            each = [
                step
                for name, pick in picks.items()
                for step in (*pick, "wait 0.2", f"state {name}", *(pulls[name] if pulls else []))
            ]
            return [
                "wait 0.3", *set_table(**LOW_LEGLESS_TABLE), *ADD_BOX, *type_in("Part X", "20"),
                *type_in("Part Y", "-14"), "click-on Scale", *each, "quit",
            ]

        look = simulate(folder, port, steps({}), STUDIO_STYLE + ["--size", *size])
        check.ran_clean(look)
        pulls = {}
        for name, handle in grips.items():
            right, down = pull_side(look[name], names.get(name, "table"), handle, longer[name], handle == "-z")
            pulls[name] = [
                f"draghandle {handle} {right:.2f} {down:.2f}", "wait 0.7", f"state {name}_held",
                "wait 0.9", f"state {name}_after",
                "click-on Undo", "wait 0.2", f"state {name}_undone",
                f"draghandle {handle} {right:.2f} {down:.2f}", "wait 0.7", "key esc", "wait 0.9",
                f"state {name}_given_up",
            ]
        run = simulate(folder, port, steps(pulls), STUDIO_STYLE + ["--size", *size])
        check.ran_clean(run)
        for name, handle in grips.items():
            what, part = f"{size[0]} x {size[1]}, {name}", names.get(name, "table")
            before, held, after, undone = run[name], run[name + "_held"], run[name + "_after"], run[name + "_undone"]
            was, now, spots = things(before), things(after), handles_on_screen(before)
            carries_arm, axis = handle == "-z" or name == "table deeper", "xyz".index(handle[1])
            check(
                f"{what}: the handle for its height is {'below' if carries_arm else 'on top'}, and only there",
                {spot for spot in spots if spot[1] == "z"} == {"-z" if carries_arm else "+z"},
                before["handles"],
            )
            wanted = [side + (longer[name] if i == axis else 0) for i, side in enumerate(was[part].size)]
            check(
                f"{what}: {handle} makes it {longer[name]} cm longer there, as far as the mouse goes, and nowhere else",
                all_close(now[part].size, wanted, 0.11),
                (was[part].size, now[part].size),
            )
            right, down = pull_side(before, part, handle, longer[name], handle == "-z")
            there = add(spots[handle], (right, down))
            check(
                f"{what}: the handle is where the mouse went",
                math.dist(handles_on_screen(after)[handle], there) < 3,
                (handles_on_screen(after)[handle], there),
            )
            check(
                f"{what}: while it is held no other handle is there",
                list(handles_on_screen(held)) == [handle],
                held["handles"],
            )
            done = (things(held)[part].size[axis] - was[part].size[axis]) / longer[name]
            check(
                f"{what}: ... and it goes along with the side",
                (
                    0.2 < done < 0.95
                    and math.dist(handles_on_screen(held)[handle], add(spots[handle], (right * done, down * done))) < 3
                ),
                (done, handles_on_screen(held)[handle], spots[handle], there),
            )
            check(
                f"{what}: the arm stays where it is on the screen",
                all_close(now["SO-101"].middle, was["SO-101"].middle) and after["eye"] == before["eye"],
                (was["SO-101"].middle, now["SO-101"].middle),
            )
            goes_down = longer[name] if handle == "-z" else 0
            check(
                f"{what}: ... and the floor {'goes the other way' if goes_down else 'stays too'}",
                abs(number(before, "floor_cm") - number(after, "floor_cm") - goes_down) < 0.11,
                (before["floor_cm"], after["floor_cm"]),
            )
            check(
                f"{what}: ... and what stands on it is not inside it",
                not after["inside_each_other"],
                after["inside_each_other"],
            )
            check(
                f"{what}: one Undo brings the size and the floor back",
                (
                    (undone["parts"], undone["floor_cm"]) == (before["parts"], before["floor_cm"])
                    and number(after, "undo_steps") == number(undone, "undo_steps") + 1
                ),
                (undone["parts"], undone["floor_cm"]),
            )
            given_up = run[name + "_given_up"]
            check(
                f"{what}: Esc in the middle of a drag does so too",
                all(given_up[key] == undone[key] for key in ("parts", "floor_cm", "undo_steps")),
                (given_up["parts"], given_up["floor_cm"], given_up["undo_steps"], undone["undo_steps"]),
            )


def turning(check, root, port):
    folder = make_folder(root, "turning", {})
    place = [
        *ADD_BOX, *type_in("Part X", "14"), *type_in("Part Y", "-14"), *type_in("Part up", "6"),
        *type_in("Part width", "5"),
    ]
    boxes = {
        "upright": place,
        "turned": [
            *place, *type_in("Turn about X", "20"), *type_in("Turn about Y", "-35"), *type_in("Turn about Z", "50"),
        ],
    }
    least_facing = 0.25
    for size, how in (((1280, 800), "upright"), ((900, 600), "turned")):
        build = boxes[how]
        what = f"{size[0]} x {size[1]}, {how}"
        shown = [step for view, go in LOOK_FROM.items() for step in (*go, f"state {view}")]
        look = simulate(folder, port, [
            "wait 0.3", *set_table(**LOW_LEGLESS_TABLE), *build, "click-on Rotate", *shown, "quit",
        ], STUDIO_STYLE + ["--size", *size])
        check.ran_clean(look)
        tries = []
        for view in LOOK_FROM:
            spots = handles_on_screen(look[view])
            for axis in "xyz":
                there = [int(name[2:]) for name in spots if name[0] == axis]
                check(f"{what}, {view}: the ring about {axis} can be grabbed", len(there) >= 4, there)
                part, eye = added_parts(look[view])["box-1"], Eye(look[view])
                about = [
                    turned_axes([0, part.turns[1], part.turns[2]])[0],
                    turned_axes([0, 0, part.turns[2]])[1],
                    [0, 0, 1],
                ]["xyz".index(axis)]
                to_part = add(part.middle, eye.at, -1)
                is_seen_from_its_edge = abs(dot(to_part, about)) / math.hypot(*to_part) < least_facing
                if is_seen_from_its_edge: continue
                pairs = [(a, b) for a in there for b in ((a + 45) % 360, (a - 90) % 360) if b in there]
                tries += [(view, axis, *pairs[len(pairs) // 2])] if pairs else []
        check(f"{what}: all three rings are tried", {axis for _, axis, _, _ in tries} == set("xyz"), tries)
        steps, last = [], None
        for view, axis, a, b in tries:
            begin, to = handles_on_screen(look[view])[f"{axis}@{a}"], handles_on_screen(look[view])[f"{axis}@{b}"]
            steps += [
                *(LOOK_FROM[view] if view != last else []),
                f"draghandle {axis}@{a} {to[0] - begin[0]:.2f} {to[1] - begin[1]:.2f}", "wait 1.6",
                f"state {view}{axis}{a}",
                "click-on Undo", f"state {view}{axis}{a}_undone",
            ]
            last = view
        run = simulate(folder, port, [
            "wait 0.3", *set_table(**LOW_LEGLESS_TABLE), *build, "click-on Rotate", *steps, "quit",
        ], STUDIO_STYLE + ["--size", *size], timeout=300)
        check.ran_clean(run)
        for view, axis, a, b in tries:
            before, after, undone = look[view], run[f"{view}{axis}{a}"], run[f"{view}{axis}{a}_undone"]
            was, now, i = added_parts(before)["box-1"], added_parts(after)["box-1"], "xyz".index(axis)
            begin, to = handles_on_screen(before)[f"{axis}@{a}"], handles_on_screen(before)[f"{axis}@{b}"]
            turned = degrees_between(before, "box-1", i, begin, to)
            wanted = [degrees + (turned if k == i else 0) for k, degrees in enumerate(was.turns)]
            check(
                f"{what}, {view}: the ring about {axis} turns by {turned:.0f} degrees with the mouse, and changes "
                "no other number",
                abs(turned) > 40 and all_close(now.turns, wanted, 1.1),
                (was.turns, now.turns),
            )
            check(
                f"{what}, {view}: ... about the middle, with the lowest point as high as before",
                all_close(now.place + now.size, was.place + was.size, 1e-6),
                (was.place, now.place),
            )
            check(
                f"{what}, {view}: ... and not the camera",
                all_close(
                    [number(after, k) for k in ("heading_deg", "pitch_deg")],
                    [number(before, k) for k in ("heading_deg", "pitch_deg")],
                    1e-4,
                ),
                after["heading_deg"],
            )
            check(
                f"{what}, {view}: ... in one step to undo",
                undone["parts"] == before["parts"] and number(after, "undo_steps") == number(undone, "undo_steps") + 1,
                undone["parts"],
            )


def handles_in_use(check, root, port):
    folder = make_folder(root, "handles", {"wave": wave_samples(8)})
    at = lambda x, y: [*type_in("Part X", str(x)), *type_in("Part Y", str(y))]
    size = lambda *sides: [
        step
        for field, side in zip(("Part width", "Part depth", "Part height"), sides)
        for step in type_in(field, str(side))
    ]
    from_top = ["key 4", WAIT_FOR_CAMERA]
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, *at(14, -14), "click-on Select", "click-on box-1", "wait 0.1", "state select",
        "click-on Rotate", "wait 0.1", "state rotate",
        "click-on Scale", "wait 0.1", "state scale",
        "dragpart box-1 90 0", "wait 1.6", "state beside_handles",
        *from_top, *size(6, 4, 2), "click-on Keep proportions", "state apart",
        "draghandle +x 60 0", "wait 1.6", "state together",
        "click-on Undo", "state together_undone",
        "draghandle +x 60 0", "wait 0.4", "state pulling",
        "key esc", "wait 0.1", "state given_up",
        "wait 1.4", "state let_go",
        "click-on Rotate", "draghandle z@0 -30 -60", "wait 0.4", "state swinging",
        "key esc", "wait 0.1", "state given_up_turn",
        "wait 1.4", "draghandle y@0 40 0", "wait 1.6", "state edge_y",
        "click-on Undo", "draghandle x@90 0 40", "wait 1.6", "state edge_x",
        "click-on Undo", *type_in("Turn about Z", "350"), "draghandle z@0 -30 -60", "wait 1.6", "state past_a_turn",
        "key delete", *ADD_BOX, *at(14, -14), *ADD_BOX, *at(20, -14), "click-on box-1", "click-on Scale",
        "draghandle +x 200 0", "wait 1.6", "state stopped",
        "click-on Undo", *size(7.6), "click-on Rotate", "draghandle z@0 -15 -46", "wait 1.6", "state stopped_turn",
        "click-on Undo", *type_in("Turn about Z", "355"), "draghandle z@0 -15 -46", "wait 1.6",
        "state stopped_past_a_turn",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    box = lambda name: added_parts(run[name])["box-1"]
    camera = lambda name: (run[name]["heading_deg"], run[name]["pitch_deg"])
    check(
        "with Select there are no handles",
        handles_on_screen(run["select"]) == {} and "Dragging turns the camera" in run["select"]["status"],
        (run["select"]["handles"], run["select"]["status"]),
    )
    check(
        "Scale has handles, and says what they do",
        (
            set(handles_on_screen(run["scale"])) >= {"+x", "+y", "+z"}
            and "Drag a handle of box-1" in run["scale"]["status"]
        ),
        (run["scale"]["handles"], run["scale"]["status"]),
    )
    check(
        "... but none on the side the part stands on, for that stays where it is",
        "-z" not in handles_on_screen(run["scale"]),
        run["scale"]["handles"],
    )
    check(
        "a drag on the part, but not on a handle, turns the camera",
        camera("beside_handles") != camera("scale") and box("beside_handles") == box("scale"),
        (camera("scale"), camera("beside_handles")),
    )
    check(
        "Rotate has rings, and says what they do",
        (
            {name[0] for name in handles_on_screen(run["rotate"])} == set("xyz")
            and "Drag a ring around box-1" in run["rotate"]["status"]
        ),
        run["rotate"]["status"],
    )
    was, now = box("apart").size, box("together").size
    check(
        "with Keep proportions all the sides go along",
        now[0] > was[0] + 1 and all_close([n / w for n, w in zip(now, was)], [now[0] / was[0]] * 3, 1e-6),
        (was, now),
    )
    check(
        "... and one Undo brings all of them back",
        box("together_undone").size == was,
        run["together_undone"]["parts"],
    )
    check(
        "Esc in the middle of a drag puts the size back",
        box("pulling").size != was and box("given_up").size == was and box("let_go").size == was,
        (box("pulling").size, box("given_up").size),
    )
    check.equal("... and what is left of the drag does not turn the camera", camera("let_go"), camera("apart"))
    check(
        "... and the turn too",
        box("swinging").turns != [0, 0, 0] and box("given_up_turn").turns == [0, 0, 0],
        (box("swinging").turns, box("given_up_turn").turns),
    )
    check(
        "a ring seen from its edge turns the way the mouse goes along it",
        (
            box("edge_y").turns[1] > 15
            and box("edge_y").turns[::2] == [0, 0]
            and box("edge_x").turns[0] > 15
            and box("edge_x").turns[1:] == [0, 0]
        ),
        (box("edge_y").turns, box("edge_x").turns),
    )
    check(
        "a turn past 360 degrees goes on from 0",
        5 < box("past_a_turn").turns[2] < 100 and box("past_a_turn").turns[:2] == [0, 0],
        box("past_a_turn").turns,
    )
    check(
        "a side stops where another part begins",
        (
            7.5 < box("stopped").size[0] < 8.01
            and "in the way" in run["stopped"]["status"]
            and not run["stopped"]["inside_each_other"]
        ),
        (box("stopped").size, run["stopped"]["status"]),
    )
    check(
        "... and so does a turn",
        2 < box("stopped_turn").turns[2] < 12 and not run["stopped_turn"]["inside_each_other"],
        (box("stopped_turn").turns, run["stopped_turn"]["status"]),
    )
    check(
        "... on the way past 360 degrees too",
        2 < box("stopped_past_a_turn").turns[2] < 12 and not run["stopped_past_a_turn"]["inside_each_other"],
        box("stopped_past_a_turn").turns,
    )

    write_stl(folder / "flat.stl", [((0, 0, 0), (60, 0, 0), (60, 40, 0)), ((0, 0, 0), (60, 40, 0), (0, 40, 0))])
    both = lambda name: [
        "click-on Scale", "wait 0.1", f"state {name}_scale",
        "click-on Rotate", "wait 0.1", f"state {name}_rotate",
    ]
    for window in ((1280, 800), (900, 600)):
        run = simulate(folder, port, [
            "wait 0.3", *ADD_BOX, *at(14, -14), *size(0.1, 0.1, 0.1), *both("tiny"), *from_top, *both("tiny_top"),
            "key 2", WAIT_FOR_CAMERA, *both("tiny_front"), "key 1", WAIT_FOR_CAMERA, "click-on Scale",
            "draghandle +z 0 -40", "wait 1.6", "state tiny_grown",
            *size(4, 4, 4), "click-on Rotate", *type_in("Turn about Y", "90"), *both("same_axis"),
            f"drop {folder / 'flat.stl'}", "wait 0.1", WAIT_FOR_FILES, *both("flat"), "click-on SO-101", *both("robot"),
            "click-on Rotate", "draghandle z@0 60 -60", "wait 1.6", "state robot_turned",
            "click-on Undo", *set_table(width=150, depth=100, height=3), *both("large"), "quit",
        ], STUDIO_STYLE + ["--size", *window])
        check.ran_clean(run)
        what = f"{window[0]} x {window[1]}"
        for name in ("tiny_scale", "tiny_top_scale", "tiny_front_scale", "large_scale"):
            spots, wide = handles_on_screen(run[name]), number(run[name], "view_width")
            nearest = min(math.dist(a, b) for i, a in enumerate(spots.values()) for b in list(spots.values())[i + 1:])
            check(f"{what}, {name}: no handle lies on another one", len(spots) >= 4 and nearest >= 20, (nearest, spots))
            check(
                f"{what}, {name}: all of them are in the view",
                all(10 < x < wide - 10 and 10 < y < window[1] - 10 for x, y in spots.values()),
                spots,
            )
        for name in (
            "tiny_rotate", "tiny_top_rotate", "tiny_front_rotate", "same_axis_rotate", "robot_rotate", "large_rotate",
        ):
            count = {axis: sum(spot[0] == axis for spot in handles_on_screen(run[name])) for axis in "xyz"}
            check(f"{what}, {name}: each ring can be grabbed", min(count.values()) >= 4, count)
        check(
            f"{what}: a tiny part grows with the mouse",
            added_parts(run["tiny_grown"])["box-1"].size[2] > 1,
            added_parts(run["tiny_grown"])["box-1"].size,
        )
        check(
            f"{what}: a flat side has no handle, and the others have",
            {name[1] for name in handles_on_screen(run["flat_scale"])} == set("xy"),
            run["flat_scale"]["handles"],
        )
        check(
            f"{what}: an SO-101 has none, and it is said why",
            handles_on_screen(run["robot_scale"]) == {} and "has one size" in run["robot_scale"]["status"],
            (run["robot_scale"]["handles"], run["robot_scale"]["status"]),
        )
        turned = things(run["robot_turned"])["SO-101"].turns
        check(f"{what}: but it can be turned", abs(turned[2]) > 5 and turned[:2] == [0, 0], turned)

    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, *at(14, -14), *play_on_real_arm(), "wait 2", "click-on table", *both("locked"),
        "click-on SO-101", *both("locked_robot"), "click-on box-1", "click-on Scale", "draghandle +z 0 -40", "wait 0.4",
        "state pulling",
        "key esc", "wait 0.1", "state escape",
        "wait 1", "state after",
        "wait-for motors_on 0 15", "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "the table and the robot have no handles while the arm is at work",
        all(
            handles_on_screen(run[name]) == {}
            for name in ("locked_scale", "locked_rotate", "locked_robot_scale", "locked_robot_rotate")
        ),
        run["locked_scale"]["handles"],
    )
    check(
        "Esc in the middle of a drag stops the arm first",
        (
            (
                run["pulling"]["motors_on"],
                run["pulling"]["asked_to_finish"],
                run["escape"]["asked_to_finish"],
            ) == ("1", "0", "1")
            and added_parts(run["escape"])["box-1"].size[2] >= added_parts(run["pulling"])["box-1"].size[2] > 4
        ),
        (run["escape"]["asked_to_finish"], run["escape"]["parts"]),
    )

    typed_then_pressed = lambda up, handle, name: [
        "click-on Part up", f"type ^{up}", f"draghandle {handle}", "wait 0.4", "key esc", "wait 0.1", f"state {name}",
        "wait 1.2",
    ]
    run = simulate(folder, port, [
        "wait 0.3", *set_table(**LOW_LEGLESS_TABLE), *ADD_BOX, *at(14, -14), "state before",
        "click-on Scale", *typed_then_pressed(3.5, "+x 0 0", "scale"), "click-on Rotate",
        *typed_then_pressed(4, "z@0 0 0", "rotate"), "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    for i, (name, up) in enumerate({"scale": 3.5, "rotate": 4}.items()):
        steps = number(run[name], "undo_steps") - number(run["before"], "undo_steps")
        check(
            f"{name}: Esc while a handle is pressed keeps the number that was typed before",
            added_parts(run[name])["box-1"].place[2] == up and steps == i + 1 and run[name]["picked"] == "box-1",
            (added_parts(run[name])["box-1"].place, steps, run[name]["picked"]),
        )


def explorer(check, root, port):
    folder = make_folder(root, "explorer", {})
    whole_tree = ["wheel 1000 330 -40", "wait 0.2"]
    run = simulate(folder, port, [
        "wait 0.3", "state start",
        "click-on SO-101", "state robot",
        "click-on SO-101", "state robot_open",
        *whole_tree, "state robot_open_end",
        "click-on Elbow", "state joint",
        "key delete", "state joint_after_delete",
        "click-on SO-101", "state robot_again",
        "click-on SO-101", "wait 0.1", "state folded",
        *add_from_toolbox("Ball", "SO-101"), "click-on Workspace", "click-on SO-101-2", "click-on SO-101-2",
        "click-on Elbow of SO-101-2", *whole_tree, "state other_joint",
        "click-on SO-101-2", "click-on SO-101-2", FOCUS_SEARCH, "wait 0.1", "type ^BA", "state found",
        "click-on ball-1", "state found_picked",
        FOCUS_SEARCH, "wait 0.1", "type ^elb", "state joints_found",
        "type ^no such thing", "state none",
        "key esc", "state cleared",
        "click-on Transform", "state section_folded",
        "click-on Transform", "click-on Anchor", "state anchored",
        "click-on Undo", "state unanchored",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    start, robot, joint = run["start"], run["robot"], run["joint"]
    check.equal(
        "the tree begins with the scene, the robot and the table",
        explorer_rows(start),
        ["Workspace", "SO-101", "table"],
    )
    check(
        "... and says what the table is and what the robot does",
        menu_says(start, "Holds still") and menu_says(start, "Table"),
        menu_texts(start),
    )
    check(
        "nothing is picked, so below it are the recordings of the world",
        (
            labels_in_section(start, "Recordings of this world") == RECORDING_LABELS.split("|")
            and "Transform" not in controls(start)
        ),
        start["controls"],
    )
    check(
        "a click on a robot picks it",
        robot["picked"] == "SO-101" and explorer_rows(robot) == ["Workspace", "SO-101", "table"],
        explorer_rows(robot),
    )
    check(
        "... another one opens it",
        (
            run["robot_open"]["picked"] == "SO-101"
            and explorer_rows(run["robot_open"])[:2] + explorer_rows(run["robot_open_end"])[-4:] == [
                "Workspace", "SO-101", *JOINT_NAMES[-3:], "table",
            ]
        ),
        (explorer_rows(run["robot_open"]), explorer_rows(run["robot_open_end"])),
    )
    check(
        "... and it shows its own properties",
        (
            {
                "Move",
                *JOINT_NAMES,
                "Appearance",
                "Plain",
                "Transform",
                "Part X",
                "Turn about Z",
                "Real arm",
            } <= set(controls(robot))
            and not {"Part width", "Material", "Mass in grams", "Weight"} & set(controls(robot))
        ),
        robot["controls"],
    )
    check(
        "a joint shows its angle",
        (
            joint["picked"] == "SO-101"
            and "Elbow" in labels_in_section(joint, "Move")
            and any(re.fullmatch(r"-?\d+°", text.words) for text in menu_texts(joint))
        ),
        joint["controls"],
    )
    check(
        "Delete does not take the robot away when a joint is picked",
        "SO-101" in things(run["joint_after_delete"]) and "cannot" not in run["joint_after_delete"]["status"],
        run["joint_after_delete"]["status"],
    )
    check(
        "a click on the robot goes back to all of it",
        "Delete" in controls(run["robot_again"]) and "Delete" not in controls(joint),
        run["robot_again"]["controls"],
    )
    check.equal("... and another one folds it", explorer_rows(run["folded"]), ["Workspace", "SO-101", "table"])
    check(
        "each robot has joints of its own",
        (
            run["other_joint"]["picked"] == "SO-101-2"
            and "Elbow of SO-101-2" in explorer_rows(run["other_joint"])
            and "Elbow" not in explorer_rows(run["other_joint"])
        ),
        explorer_rows(run["other_joint"]),
    )
    check.equal("the search finds by a part of the name, in capitals or not", explorer_rows(run["found"]), ["ball-1"])
    check.equal("... and what it finds can be picked", run["found_picked"]["picked"], "ball-1")
    check(
        "it finds the joints of robots that are not open, and says whose they are",
        (
            explorer_rows(run["joints_found"]) == ["Elbow", "Elbow of SO-101-2"]
            and menu_says(run["joints_found"], "SO-101-2")
        ),
        explorer_rows(run["joints_found"]),
    )
    check(
        "where there is nothing it says so",
        explorer_rows(run["none"]) == [] and menu_says(run["none"], "Nothing by that name."),
        explorer_rows(run["none"]),
    )
    check.equal(
        "Esc empties the search",
        explorer_rows(run["cleared"]),
        ["Workspace", "SO-101", "table", "ball-1", "SO-101-2"],
    )
    check(
        "a section folds, and the others stay",
        (
            "Part X" not in controls(run["section_folded"])
            and {"Transform", "Material", "Weight"} <= set(controls(run["section_folded"]))
        ),
        run["section_folded"]["controls"],
    )
    check("... and opens again", "Part X" in controls(run["anchored"]), run["anchored"]["controls"])
    ball = lambda name: materials(run[name])["ball-1"].is_anchored
    check(
        "Anchor holds a part where it is, and the button becomes Unanchor",
        ball("anchored") and "Unanchor" in controls(run["anchored"]),
        run["anchored"]["controls"],
    )
    check(
        "... and undo lets go of it",
        not ball("unanchored") and "Anchor" in controls(run["unanchored"]),
        run["unanchored"]["controls"],
    )


def toolbox(check, root, port):
    folder = make_folder(root, "toolbox", {})
    shapes, containers, others = ["Box", "Ball", "Cylinder"], ["Cup", "Bin"], ["Table", "SO-101", "STL file"]
    openables = ["Box with lid", "Cabinet with door", "Cabinet with drawer"]
    settable = ["Push button", "Switch", "Knob"]
    for_drawing = ["Pad", "Pencil"]
    added = {
        "Box": "box-1",
        "Ball": "ball-1",
        "Cylinder": "cylinder-1",
        "Cup": "cup-1",
        "Bin": "bin-1",
        "Box with lid": "box-with-lid-1",
        "Cabinet with door": "door-cabinet-1",
        "Cabinet with drawer": "drawer-cabinet-1",
        "Push button": "button-1",
        "Switch": "switch-1",
        "Knob": "knob-1",
        "Pad": "pad-1",
        "Pencil": "pencil-1",
        "Table": "table-2",
        "SO-101": "SO-101-2",
    }
    comes_with = {"pencil-1": ["pencil-stand-1"]}
    look = lambda words, name: [FOCUS_TOOLBOX_SEARCH, "wait 0.1", f"type ^{words}", f"state {name}"]
    for size, wheel in (((1280, 800), "wheel 1000"), ((900, 600), "wheel 640")):
        run = simulate(folder, port, [
            "wait 0.3", "click-on Toolbox", "wait 0.1", "state start",
            f"{wheel} 400 -40", "wait 0.2", "state start_end",
            f"{wheel} 400 40", "wait 0.2",
            *(step for tile in added for step in (f"click-on {tile}", "key enter", "wait 0.1", f"state {added[tile]}")),
            "key cmd-z", "state undone",
            "click-on Home", "state home",
            f"{wheel} 330 40", "wait 0.2", "state home_top",
            f"{wheel} 330 -5", "wait 0.2", "state home_middle",
            f"{wheel} 330 -4", "wait 0.2", "state home_lower",
            "click-on Toolbox", *look(" bA ", "ball"), "click-on Ball", "key enter", "wait 0.1", "state another_ball",
            *look("l", "l"), *look("so-1", "robot"), *look("no such thing", "none"), "click-on Home",
            "click-on Toolbox", "wait 0.1", "state none_later",
            FOCUS_TOOLBOX_SEARCH, "key esc", "state escaped",
            *look("cyl", "cylinder"), *look("<", "emptied"), "quit",
        ], STUDIO_STYLE + ["--size", *size])
        check.ran_clean(run)
        what = f"{size[0]} x {size[1]}"
        start = run["start"]
        check(
            f"{what}: shapes come first, then containers, then what opens, then what can be set, then what draws, then things",
            (
                toolbox_tiles(start) == shapes + containers + openables + settable + for_drawing + others
                and all(
                    menu_says(start, heading) or menu_says(run["start_end"], heading)
                    for heading in ("Shapes", "Containers", "Things that open", "Controls", "Drawing", "Things")
                )
            ),
            start["controls"],
        )
        steps = [number(start, "undo_steps")] + [number(run[name], "undo_steps") for name in added.values()]
        check(
            f"{what}: each tile is one undo step",
            [b - a for a, b in zip(steps, steps[1:])] == [1] * len(added),
            steps,
        )
        for before, name in zip([None, *added.values()], added.values()):
            now = run[name]
            check(
                f"{what}: the tile adds {name}, and picks it",
                (
                    set(things(now)) - set(things(run[before] if before else start)) == {name, *comes_with.get(name, [])}
                    and now["picked"] == name
                    and now["shown"] == "Toolbox"
                ),
                (now["parts"], now["picked"]),
            )
            check.equal(f"{what}: ... and says so", now["toast"], f"Added {name}.")
        check(
            f"{what}: each gets a free place",
            not run["SO-101-2"]["inside_each_other"],
            run["SO-101-2"]["inside_each_other"],
        )
        check(
            f"{what}: the last one is undone from here",
            set(things(run["undone"])) == set(things(run["table-2"])),
            run["undone"]["parts"],
        )
        check(
            f"{what}: Home shows the others",
            {
                "box-1",
                "ball-1",
                "cylinder-1",
                "cup-1",
                "bin-1",
                "table-2",
                *(added[name] for name in openables + settable + for_drawing),
            } <= {row for state in ("home", "home_top", "home_middle", "home_lower") for row in explorer_rows(run[state])},
            [explorer_rows(run[state]) for state in ("home", "home_top", "home_middle", "home_lower")],
        )
        check(
            f"{what}: the search finds a part of the name, in capitals or not and with spaces around it",
            toolbox_tiles(run["ball"]) == ["Ball"] and menu_says(run["ball"], "Shapes"),
            run["ball"]["controls"],
        )
        check(
            f"{what}: ... and hides a heading with nothing under it",
            not menu_says(run["ball"], "Containers") and not menu_says(run["ball"], "Things"),
            menu_texts(run["ball"]),
        )
        check(
            f"{what}: what it finds can be added",
            run["another_ball"]["picked"] == "ball-2" and toolbox_tiles(run["another_ball"]) == ["Ball"],
            run["another_ball"]["picked"],
        )
        check(
            f"{what}: it finds in several groups",
            toolbox_tiles(run["l"]) == ["Ball", "Cylinder", "Box with lid", "Pencil", "Table", "STL file"],
            run["l"]["controls"],
        )
        check(
            f"{what}: ... and in the last alone",
            toolbox_tiles(run["robot"]) == ["SO-101"] and not menu_says(run["robot"], "Shapes"),
            run["robot"]["controls"],
        )
        for name in ("none", "none_later"):
            check(
                f"{what}, {name}: where there is nothing it says so",
                (
                    toolbox_tiles(run[name]) == []
                    and menu_says(run[name], "Nothing by that name.")
                    and not menu_says(run[name], "Shapes")
                ),
                menu_texts(run[name]),
            )
        for name in ("escaped", "emptied"):
            check(
                f"{what}, {name}: all of them are back",
                (
                    toolbox_tiles(run[name]) == shapes + containers + openables + settable + for_drawing + others
                    and menu_says(run[name], "Search the Toolbox")
                ),
                run[name]["controls"],
            )
        for name, state in run.states.items(): check_tidy(check, f"{what}, {name}", state)


def build_colors(check, root, port):
    folder = make_folder(root, "build-colors", {})
    names = ["Red", "Orange", "Yellow", "Green", "Blue", "Purple", "White", "Black"]
    on_the_top = (575, 528)
    steps = [
        "wait 0.5", *ADD_BOX, *type_in("Part X", "21"), *type_in("Part Y", "0"), *type_in("Part width", "9"),
        *type_in("Part depth", "9"),
    ]
    for name in names: steps += [f"click-on {name}", "wait 0.2", f"state {name}", f"shot {name}", "wait 0.1"]
    run = simulate(folder, port, [*steps, "quit"], STUDIO_STYLE)
    check.ran_clean(run)
    size = added_parts(run["Red"])["box-1"].size
    check("the box has the size that was typed in", all_close(size, [9, 9, 4]), size)
    for name in names:
        width, _, rows = png_pixels(folder / f"{name}.png")
        x, y = (at * width // 1280 for at in on_the_top)
        seen = rows[y][3 * x:3 * x + 3]
        picked = [255 * v for v in colorsys.hsv_to_rgb(*added_parts(run[name])["box-1"].color)]
        check(
            f"{name}: lit from above it is that colour, near enough",
            largest_difference(seen, picked) < 50,
            (tuple(seen), picked),
        )


def build_materials(check, root, port):
    folder = make_folder(root, "build-materials", {"wave": wave_samples(20)})
    whole = lambda name: ["wait 0.3", "wait-for traced done 60", f"state {name}", f"shot {name}", "wait 0.2"]
    run = simulate(folder, port, [
        "wait 0.3", *ADD_BOX, "click-on More", "wheel 1000 600 -400", *whole("plastic"), *set_material("Rubber"),
        *whole("rubber"), "slide Friction 0.6", "wait 1", "state smoother",
        "click-on Undo", "click-on Undo", *whole("undone"), *set_material("Metal"), *type_in("Part width", "8"),
        "state bigger",
        "slide Friction 0.6", "state by_hand",
        *set_material("Ice"), "click-on Save", WAIT_FOR_FILES, "state saved",
        *NEW_WORLD, "state new",
        *open_world("world-01"), "state opened",
        "quit",
    ])
    check.ran_clean(run)
    now = lambda name, part="box-1": materials(run[name])[part]
    plastic, rubber, bigger = now("plastic"), now("rubber"), now("bigger")
    check(
        "a new part is of plastic, and is not anchored",
        (
            plastic.material,
            plastic.friction,
            plastic.bounce,
            plastic.density,
            plastic.is_anchored,
        ) == ("Plastic", 0.4, 0.3, 620, False),
        plastic,
    )
    check.near("... and weighs what 4 x 4 x 4 cm of it do", plastic.mass, 0.03968, 1e-7)
    check(
        "the table is of oak, and is anchored, but the robot is not",
        (
            now("plastic", "table").material == "Oak"
            and now("plastic", "table").is_anchored
            and not now("plastic", "SO-101").is_anchored
        ),
        run["plastic"]["materials"],
    )
    check(
        "rubber has its own friction and bounce",
        (rubber.material, rubber.friction, rubber.bounce) == ("Rubber", 0.9, 0.75),
        rubber,
    )
    check.near("... and weighs more", rubber.mass, 0.0704, 1e-7)
    scene = {}
    for name in ("plastic", "rubber", "undone"):
        width, height, rows = png_pixels(folder / f"{name}.png")
        scene[name] = [row[:3 * (width * 840 // 1280)] for row in rows[between_chips_and_message(height)]]
    check(
        "it looks different, so the picture is traced anew",
        (
            int(run["rubber"]["traces_started"]) > int(run["plastic"]["traces_started"])
            and scene["rubber"] != scene["plastic"]
        ),
        run["rubber"]["traces_started"],
    )
    check(
        "with another friction it does not, so the picture stays",
        (
            now("smoother").friction == 0.6
            and run["smoother"]["traces_started"] == run["rubber"]["traces_started"]
            and run["smoother"]["traced"] == "done"
        ),
        run["smoother"]["traces_started"],
    )
    check.equal("undo brings the plastic back", run["undone"]["materials"], run["plastic"]["materials"])
    check("... and the picture it had", scene["undone"] == scene["plastic"], "another picture")
    check.near("a bigger part weighs more", bigger.mass, 1.0048, 1e-6)
    check(
        "the menu shows the material and the mass",
        (
            menu_says(run["plastic"], "Plastic")
            and menu_says(run["plastic"], "39.68 g")
            and menu_says(run["rubber"], "Rubber")
            and menu_says(run["rubber"], "0.90")
            and menu_says(run["rubber"], "70.4 g")
            and menu_says(run["bigger"], "1004.8 g")
        ),
        menu_texts(run["bigger"]),
    )
    by_hand = now("by_hand")
    check(
        "a number of one's own makes it Custom, and changes nothing else",
        (
            by_hand.material == "Custom"
            and menu_says(run["by_hand"], "Custom")
            and (by_hand.friction, by_hand.bounce, by_hand.density) == (0.6, 0.5, 7850)
        ),
        by_hand,
    )
    check(
        "a scene is opened with the materials it was saved with",
        (
            now("saved").material == "Ice"
            and run["opened"]["materials"] == run["saved"]["materials"]
            and "box-1" not in materials(run["new"])
        ),
        run["opened"]["materials"],
    )

    crossed = folder / "scenes" / "crossed"
    shutil.copytree(folder / "scenes" / "world-01", crossed)
    text = (crossed / "scene.xml").read_text()
    box = re.search(r'<part name="box-1".*?/>', text, re.S).group(0)
    (crossed / "scene.xml").write_text(text.replace(box, box + box.replace("box-1", "box-2")))
    run = simulate(folder, port, [
        *open_world("crossed"), "click-on box-2", "wait 0.2", *set_material("Wood"), "state overlapping",
        *play_on_real_arm(), "wait 2.5", "click-on table", *set_material("Metal"), "state at_work",
        "click-on Stop: back to rest", "wait-for motors_on 0 20", "quit"], STUDIO_STYLE)
    check.ran_clean(run)
    check(
        "a part inside another one can be of another material",
        run["overlapping"]["inside_each_other"] == "box-1+box-2" and now("overlapping", "box-2").material == "Wood",
        run["overlapping"]["materials"],
    )
    check(
        "... and so can the table while the arm is at work",
        run["at_work"]["motors_on"] == "1" and now("at_work", "table").material == "Metal",
        run["at_work"]["status"],
    )


def build_fields(check, root, port):
    folder = make_folder(root, "build-fields", {})
    write_stl(folder / "sheet.stl", [
        tuple((x * 200, y * 100, z * 0.01) for x, y, z in triangle)
        for triangle in wedge_triangles(1, 1, 1)
    ])
    write_stl(folder / "slow.stl", wedge_triangles(), times=40000)
    look = simulate(folder, port, [
        "wait 0.3", "click-on table", "click-on Appearance", "wait 0.1", "state look",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(look)
    written = menu_texts(look["look"])
    line = next(text for text in written if text.words == "Size")
    width = next(
        text
        for text in written
        if text.words == "60" and text.left > line.right and abs(text.top - line.top) < 6
    )
    width_field = (round((width.left + width.right) / 2), round((width.top + width.bottom) / 2))
    run = simulate(folder, port, [
        "wait 0.3", "click-on table", "click-on Appearance", "wait 0.1",
        f"drag {width_field[0]} {width_field[1]} {width_field[0] + 40} {width_field[1]}", "wait 1.6",
        "state dragged_number",
        f"click {width_field[0]} {width_field[1]}", "wait 0.2", "state clicked_number",
        "type ^70", "key enter", "state typed_number",
        *ADD_BOX, FOCUS_PART_NAME, "wait 0.1", "type ^left wall", *add_from_toolbox("Ball"), "wait 0.1",
        "state other_picked",
        FOCUS_PART_NAME, "wait 0.1", "type ^moon", "click-on Undo", "wait 0.1", "state undone",
        FOCUS_PART_NAME, "wait 0.1", "type ^moon", "key esc", "wait 0.1", "state escaped",
        "click-on Part X", "click-on left wall", "wait 0.1", "state row_picked",
        "click-on Part X", "dragpart ball-1 0 0", "wait 1.6", "state picked_in_view",
        "type ^3", "key esc", "wait 0.1", "state typed_nowhere",
        "dragpart ball-1 0 0", "wait 1.6", "key delete", "state deleted",
        "click-on Undo", "wait 0.1", "dragpart ball-1 60 0", "wait 0.3", f"drop {folder / 'slow.stl'}", "wait 1.6",
        WAIT_FOR_FILES, "wait 0.1", "state dragged_while_reading",
        f"drop {folder / 'sheet.stl'}", "wait 0.1", WAIT_FOR_FILES, "state sheet",
        *type_in("Part height", "0.5"), "state sheet_height",
        "click-on Keep proportions", *type_in("Part height", "0.5"), "state sheet_thicker",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    table = lambda name: table_size_and_place(run[name])
    check(
        "dragging a number sideways changes it by a millimetre a point",
        all_close(table("dragged_number"), [64, 140, 73, 20, 0], 0.11) and table("dragged_number")[0] > 63,
        table("dragged_number"),
    )
    check.equal("... in one step to undo", run["dragged_number"]["undo_steps"], "1")
    check(
        "a click on it begins typing",
        (
            run["clicked_number"]["editing"] == "1"
            and all_close(table("clicked_number"), table("dragged_number"))
            and all_close(table("typed_number")[:1], [70])
        ),
        table("typed_number"),
    )
    check(
        "the name typed for one part stays with it when another is picked",
        list(added_parts(run["other_picked"])) == ["left wall", "ball-1"],
        run["other_picked"]["parts"],
    )
    check(
        "Undo takes a typed name back at once",
        list(added_parts(run["undone"])) == ["left wall", "ball-1"],
        run["undone"]["parts"],
    )
    check("... and so does Esc", list(added_parts(run["escaped"])) == ["left wall", "ball-1"], run["escaped"]["parts"])
    check.equal(
        "picking another part ends what is typed",
        (run["row_picked"]["picked"], run["row_picked"]["editing"]),
        ("left wall", "0"),
    )
    check.equal(
        "... in the view too",
        (run["picked_in_view"]["picked"], run["picked_in_view"]["editing"]),
        ("ball-1", "0"),
    )
    check.equal("... and changes neither", run["typed_nowhere"]["parts"], run["escaped"]["parts"])
    check(
        "then Delete takes the part away",
        list(added_parts(run["deleted"])) == ["left wall"],
        run["deleted"]["parts"],
    )
    late = added_parts(run["dragged_while_reading"])
    check(
        "a file that is ready while a part is dragged stays where it is put",
        "slow" in late and all_close(late["slow"].place[:2], [round(v) for v in late["slow"].place[:2]]),
        run["dragged_while_reading"]["parts"],
    )
    check(
        "... and the part that is dragged goes with the mouse",
        late["ball-1"].place != added_parts(run["escaped"])["ball-1"].place,
        late["ball-1"].place,
    )
    sheet = lambda name: added_parts(run[name])["sheet"].size
    check(
        "a sheet too thin to keep its proportions at another height stays as it is",
        all_close(sheet("sheet_height"), sheet("sheet")) and sheet("sheet")[2] > 0,
        sheet("sheet_height"),
    )
    check(
        "... and without them can be made thicker",
        all_close(sheet("sheet_thicker"), [20, 10, 0.5], 1e-4),
        sheet("sheet_thicker"),
    )

    esc = lambda name: ["key esc", "wait 0.1", f"state {name}", "wait 1.2"]
    run = simulate(folder, port, [
        "wait 0.3", *set_table(**LOW_LEGLESS_TABLE), "click-on Move", *ADD_BOX, *type_in("Part X", "28"),
        "state before",
        FOCUS_PART_NAME, "wait 0.1", "type ^kept", "dragpart kept 0 0", "wait 0.4", *esc("name_kept"),
        "click-on Part up", "type ^3.5", "dragpart kept 60 0", "wait 0.5", "state dragged",
        *esc("up_kept"), "click-on Part up", "type ^4", "liftpart 0", "wait 0.4", *esc("up_kept_again"),
        "click-on Turn about Y", "type ^4", "type ^0", "key tab", "type ^45", "key enter", "state turned",
        "click-on Undo", "wait 0.1", "state turned_back",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    steps = lambda name: number(run[name], "undo_steps") - number(run["before"], "undo_steps")
    kept = lambda name: added_parts(run[name])["kept"]
    check(
        "Esc while the part is pressed keeps the name that was typed",
        (
            list(added_parts(run["name_kept"])) == ["kept"]
            and steps("name_kept") == 1
            and run["name_kept"]["picked"] == "kept"
        ),
        (run["name_kept"]["parts"], steps("name_kept")),
    )
    check(
        "Esc in a drag gives up the drag, and keeps the number that was typed",
        kept("dragged").place[0] > 29 and all_close(kept("up_kept").place, [28, -12, 3.5]) and steps("up_kept") == 2,
        (kept("dragged").place, kept("up_kept").place, steps("up_kept")),
    )
    check(
        "... and so it is with the arrow that lifts it",
        (
            all_close(kept("up_kept_again").place, [28, -12, 4])
            and steps("up_kept_again") == 3
            and run["up_kept_again"]["picked"] == "kept"
        ),
        (kept("up_kept_again").place, steps("up_kept_again")),
    )
    check(
        "a number typed and typed back is no step to undo",
        kept("turned").turns == [0, 0, 45] and steps("turned") == 4,
        (kept("turned").turns, steps("turned")),
    )
    check(
        "... so one Undo takes back what was typed after it",
        kept("turned_back").turns == [0, 0, 0] and steps("turned_back") == 3,
        (kept("turned_back").turns, steps("turned_back")),
    )


def ring_triangles(outer=30, inner=15, high=60, sides=48):
    rim = lambda i, radius, z: (
        radius * math.cos(2 * math.pi * i / sides),
        radius * math.sin(2 * math.pi * i / sides),
        z,
    )
    triangles = []
    for i in range(sides):
        for a, b, d, e in (
            ((outer, 0), (outer, high), (0, 1), (1, 1)),
            ((inner, high), (inner, 0), (0, 1), (1, 1)),
            ((inner, high), (outer, high), (0, 1), (1, 1)),
            ((outer, 0), (inner, 0), (0, 1), (1, 1)),
        ):
            corners = rim(i, *a), rim(i + 1, *a), rim(i + 1, *b), rim(i, *b)
            triangles += [(corners[0], corners[1], corners[2]), (corners[0], corners[2], corners[3])]
    return triangles


def build_touching(check, root, port):
    folder = make_folder(root, "build-touching", {})
    write_stl(folder / "ring.stl", ring_triangles())
    drag = lambda part, across, down: [f"dragpart {part} {across} {down}", "wait 1.6"]
    run = simulate(folder, port, [
        "wait 0.3", *set_table(**LOW_LEGLESS_TABLE), *ADD_BOX, *type_in("Part X", "22"), *ADD_BOX,
        *type_in("Part X", "30"), *type_in("Part Y", "-8"), *type_in("Part width", "2"), *type_in("Part depth", "16"),
        *type_in("Part height", "8"), "state wall",
        *drag("box-1", 200, 0), "state against",
        *drag("box-1", 60, 0), "state still_against",
        "click-on Undo", "click-on Undo", "state back",
        "click-on box-2", *type_in("Part height", "4"), "click-on box-1", "liftpart 90", "wait 1.6", "state lifted",
        *type_in("Part X", "30"), *type_in("Part Y", "-8"), "click-on Put down", "state on_wall",
        "liftpart -150", "wait 1.6", "state pushed_down",
        "click-on box-2", *type_in("Part height", "7"), "state higher_wall",
        *type_in("Part height", "3"), "state lower_wall",
        "click-on Undo", "click-on Undo", "state wall_undone",
        "click-on box-1", *type_in("Part X", "20"), *type_in("Part up", "3"), "state beside",
        "click-on Part X", "type ^29", "state into_wall",
        "key enter", "state still_beside",
        *type_in("Part X", "26.9"), "state near",
        "click-on Turn about Z", "type ^45", "state no_turn",
        "key esc", "click-on Part width", "type ^5", "state no_size",
        "key esc", "click-on Copy", "state copied",
        "key delete", "click-on box-2", "key delete", "click-on box-1", "key delete", "state cleared",
        f"drop {folder / 'ring.stl'}", "wait 0.1", WAIT_FOR_FILES, *type_in("Part X", "22"), *type_in("Part Y", "-8"),
        *add_from_toolbox("Cylinder"), *type_in("Part width", "2.5"), *type_in("Part depth", "2.5"),
        *type_in("Part up", "20"), *type_in("Part X", "22"), *type_in("Part Y", "-8"), "click-on Put down",
        "state in_ring",
        *drag("cylinder-1", 150, 0), "state held_by_ring",
        *type_in("Part up", "20"), *type_in("Part width", "4"), *type_in("Part depth", "4"), "click-on Put down",
        "state on_ring",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check_nothing_overlaps(check, run)
    box = lambda name, part="box-1": added_parts(run[name])[part]
    check(
        "a box that is dragged against a high wall stops at it",
        all_close([box("against").place[0]], [30 - 1 - 2], 0.01),
        box("against").place,
    )
    check(
        "... and slides along it",
        box("against").place[1] > box("wall").place[1] + 2,
        (box("wall").place, box("against").place),
    )
    check(
        "... for as long as it is dragged",
        (
            all_close([box("still_against").place[0]], [27], 0.01)
            and box("still_against").place[1] > box("against").place[1] + 1
        ),
        box("still_against").place,
    )
    check.equal("... and each drag is one step to undo", run["back"]["parts"], run["wall"]["parts"])
    check(
        "the arrow up lifts a part",
        (
            box("lifted").place[2] > 8
            and all_close(box("lifted").place[:2], box("back").place[:2])
            and run["lifted"]["picked_hangs"] == "1"
        ),
        box("lifted").place,
    )
    check(
        "it can be put on top of another",
        all_close(box("on_wall").place, [30, -8, 7], 0.01) and run["on_wall"]["picked_hangs"] == "0",
        box("on_wall").place,
    )
    check(
        "... and cannot be pushed down into it",
        all_close(box("pushed_down").place, box("on_wall").place, 0.01),
        box("pushed_down").place,
    )
    check(
        "what stands on a part goes up with it",
        all_close([box("higher_wall").place[2]], [10], 0.01),
        box("higher_wall").place,
    )
    check("... and down", all_close([box("lower_wall").place[2]], [6], 0.01), box("lower_wall").place)
    check.equal("... and undo brings both back", run["wall_undone"]["parts"], run["pushed_down"]["parts"])
    in_the_way = "box-1 does not fit there: box-2 is in the way."
    for name, what in (("into_wall", "a place"), ("no_turn", "a turn"), ("no_size", "a size")):
        check(
            f"{what} that does not fit is refused, and why is said",
            (run[name]["status"], run[name]["status_is_warning"]) == (in_the_way, "1"),
            run[name]["status"],
        )
    check(
        "... and the part stays as it was",
        (
            run["still_beside"]["parts"] == run["beside"]["parts"]
            and run["no_turn"]["parts"] == run["no_size"]["parts"] == run["near"]["parts"]
        ),
        (run["still_beside"]["parts"], run["no_size"]["parts"]),
    )
    check("a copy finds a free place", len(added_parts(run["copied"])) == 3, run["copied"]["parts"])
    check(
        "a thin part goes through the hole of a ring onto the table",
        all_close(box("in_ring", "cylinder-1").place, [22, -8, 3], 0.01),
        box("in_ring", "cylinder-1").place,
    )
    moved = math.dist(box("held_by_ring", "cylinder-1").place[:2], [22, -8])
    check("... where it can only move as far as the hole is wide", 0.1 < moved < 0.3, moved)
    check(
        "... and one that is too thick stays on top of it",
        all_close([box("on_ring", "cylinder-1").place[2]], [9], 0.06),
        box("on_ring", "cylinder-1").place,
    )


def build_objects(check, root, port):
    folder = make_folder(root, "build-objects", {})
    box_triangles = lambda low, high: [
        tuple(tuple(high[i] if corner >> i & 1 else low[i] for i in range(3)) for corner in face)
        for face in (
            (0, 6, 4), (0, 2, 6), (1, 5, 7), (1, 7, 3), (0, 5, 1), (0, 4, 5),
            (2, 3, 7), (2, 7, 6), (0, 1, 3), (0, 3, 2), (4, 7, 5), (4, 6, 7),
        )
    ]
    names = {
        "shelf-left": box_triangles((0, 0, 0), (5, 60, 120)),
        "shelf-right": box_triangles((95, 0, 0), (100, 60, 120)),
        "shelf-top": box_triangles((0, 0, 120), (100, 60, 125)),
    }
    for name, triangles in names.items(): write_stl(folder / f"{name}.stl", triangles)
    together = "drop " + "|".join(str(folder / f"{name}.stl") for name in names)
    run = simulate(folder, port, [
        "wait 0.3", "pose 0 0 0 0 0 0", together, "wait 0.1", "state asked",
        "click-on Cancel", "state cancelled",
        together, "wait 0.1", "key esc", "state escaped",
        together, "wait 0.1", "click-on One object", "wait 0.1", WAIT_FOR_FILES, "state one",
        *ADD_BOX, *type_in("Part width", "3"), *type_in("Part depth", "3"), *type_in("Part up", "30"), "state box",
        "click-on shelf", *type_in("Part X", "20"), *type_in("Part Y", "-10"), "click-on box-1",
        *type_in("Part up", "3"), *type_in("Part Y", "-18"), *type_in("Part X", "20"), *type_in("Part Y", "-10"),
        "state in_shelf",
        *[f"click-on Undo"] * 10, "click-on Undo", "state undone",
        together, "wait 0.1", "click-on Separate parts", "wait 0.1", WAIT_FOR_FILES, "state separate",
        "click-on Undo", "state none",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    check_nothing_overlaps(check, run)
    check(
        "several files at once: it asks what they are",
        (
            run["asked"]["files_asked_about"] == "3"
            and {"One object", "Separate parts", "Cancel"} <= set(controls(run["asked"]))
            and "+ Box" not in controls(run["asked"])
        ),
        run["asked"]["controls"],
    )
    check(
        "Cancel and Esc add nothing",
        all(added_parts(run[name]) == {} and "+ Box" in controls(run[name]) for name in ("cancelled", "escaped")),
        run["escaped"]["controls"],
    )
    one = added_parts(run["one"])
    check(
        "as one object they keep the positions they have to each other",
        list(one) == ["shelf"] and all_close(one["shelf"].size, [10, 6, 12.5], 1e-4),
        run["one"]["parts"],
    )
    check(
        "... and what is between them stays free",
        all_close(added_parts(run["in_shelf"])["box-1"].place, [20, -10, 3], 0.01),
        run["in_shelf"]["parts"],
    )
    check("... and it is one step to undo", "shelf" not in things(run["undone"]), run["undone"]["parts"])
    check(
        "as separate parts each has its own place",
        (
            {name: part.size for name, part in added_parts(run["separate"]).items()}
            and list(added_parts(run["separate"])) == list(names)
        ),
        run["separate"]["parts"],
    )
    check("... and that is one step to undo as well", added_parts(run["none"]) == {}, run["none"]["parts"])


def build_overlaps(check, root, port):
    folder = make_folder(root, "build-overlaps", {})
    old = lambda name, shape, x, y, lift: (
        f'<part name="{name}" shape="{shape}" width="0.04" depth="0.04" height="0.04" keep_proportions="false" '
        f'x="{x}" y="{y}" lift="{lift}" '
        'turn_x="0" turn_y="0" turn_z="0" hue="0.3" strength="0.7" brightness="0.8"/>'
    )
    scene = folder / "scenes" / "from before"
    scene.mkdir(parents=True)
    (scene / "scene.xml").write_text(
        '<scene version="1"><table width="0.6" depth="0.5" height="0.05" x="0.09" y="0"/><view x="0.55" y="-0.65" '
        'z="0.36" heading="125" pitch="-25" table_grid="false"/>'
        + old("one", "box", 0.25, -0.1, 0)
        + old("two", "box", 0.27, -0.08, 0)
        + old("three", "ball", 0.2, -0.17, 0)
        + old("low", "box", 0.5, 0.1, 0)
        + old("held", "cylinder", 0, 0, 0.02)
        + "</scene>"
    )
    open_it = [*open_world("from before"), "wait 0.2"]
    run = simulate(folder, port, [
        "wait 0.3", *open_it, "state opened",
        "wheel 1000 330 -40", "wait 0.2", "state opened_end",
        "wheel 1000 330 40", "wait 0.5", "state later",
        "click-on two", "state picked",
        "dragpart two -30 -10", "wait 1.6", "state deeper",
        "click-on Undo", "dragpart two 80 0", "wait 1.6", "state apart",
        "dragpart held 10 70", "wait 1.6", "state all_apart",
        "click-on Save", "wait 0.1", WAIT_FOR_FILES, *NEW_WORLD, *open_it, "state again",
        *NEW_WORLD, *set_table(**LOW_LEGLESS_TABLE), *ADD_BOX, *type_in("Part up", "24"), *type_in("Part X", "38"),
        *type_in("Part Y", "0"), "state before_pose",
        "pose 0 32 -20 0 0 0.3", "wait 0.8", "state hit",
        "dragpart box-1 0 90", "wait 1.6", "state out",
        "quit",
    ], STUDIO_STYLE)
    check.ran_clean(run)
    opened = run["opened"]
    check(
        "a scene from before opens as it was",
        {name: part.place for name, part in things(opened).items()} == {
            "SO-101": [0, 0, 5],
            "table": [9, 0, 0],
            "one": [25, -10, 5],
            "two": [27, -8, 5],
            "three": [20, -17, 5],
            "low": [50, 10, 0],
            "held": [0, 0, 7],
        },
        opened["parts"],
    )
    check.equal("... with what is inside each other marked", opened["inside_each_other"], "SO-101+held|one+two")
    marked = {
        name
        for state in (opened, run["opened_end"])
        for name in explorer_rows(state)
        for row in menu_texts(state)
        if row.words == name
        for text in menu_texts(state)
        if text.words == "overlaps" and abs(text.top - row.top) < 6
    }
    check.equal("... in the tree as well", marked, {"SO-101", "held", "one", "two"})
    check(
        "... and nothing jumps",
        run["later"]["parts"] == run["picked"]["parts"] == opened["parts"],
        run["later"]["parts"],
    )
    overlaps = "SO-101 and held are inside each other. Drag one of them out. One more pair overlaps."
    check(
        "... and it is said",
        run["picked"]["status"] == "Opened from before. " + overlaps and run["picked"]["status_is_warning"] == "1",
        run["picked"]["status"],
    )
    way_out = lambda name: min(
        4 - abs(a - b)
        for a, b in zip(things(run[name])["one"].place[:2], things(run[name])["two"].place[:2])
    )
    check(
        "they cannot be dragged deeper into each other",
        way_out("deeper") <= way_out("opened") + 0.01,
        (way_out("opened"), way_out("deeper")),
    )
    check(
        "... but apart",
        run["apart"]["inside_each_other"] == "SO-101+held" and run["all_apart"]["inside_each_other"] == "",
        (run["apart"]["inside_each_other"], run["all_apart"]["inside_each_other"]),
    )
    check(
        "saved again, it opens the same",
        run["again"]["parts"] == run["all_apart"]["parts"] and run["again"]["scene"] == "from before",
        run["again"]["parts"],
    )
    check(
        "a part that the arm moves into is marked, and stays where it is",
        (
            run["before_pose"]["inside_each_other"] == ""
            and run["hit"]["inside_each_other"] == "SO-101+box-1"
            and run["hit"]["parts"] == run["before_pose"]["parts"]
        ),
        (run["hit"]["inside_each_other"], run["hit"]["parts"]),
    )
    check.equal("... and can be dragged out", run["out"]["inside_each_other"], "")
