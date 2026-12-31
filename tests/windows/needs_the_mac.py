WHY = {
    "pictures": "looks at a picture",
    "speed": "reads how fast it runs",
    "tracing": "asks for the traced view",
    "films": "makes a video",
}

GROUPS = {
    "build": "builds with the Mac's own compiler and Metal, here another build is made",
    "traced view": "needs the graphics chip for almost every check",
    "calibration": "needs LeRobot and a Mac's terminal (termios)",
    "turns": "tests tests/turn.sh, which only runs on the Mac",
}

PARTS = {
    "path tracer": [("metal", ["runs on the graphics chip"]), ("job", ["runs on the graphics chip"])],
}

PICTURE = "looks at a picture"
TRACED = "asks for the traced view"
MADE_FOR_THE_MAC = "tests how the Mac's app is named and built"
FILES_OF_THE_MAC = "tests how the Mac treats files that are locked, open or half written"
SPEED = "reads how fast it runs"
JUST_THEN = "looks for 0.6 s at a list that is read anew every 2 s, and here the recording is in it by then"
TOO_SHORT = "looks 6.5 s after the start at a recording that is over after 6.3 s here"

SCENARIOS = {
    "unit tests: process": "tests how the Mac starts and stops programs",
    "menu: dock_says_branch": MADE_FOR_THE_MAC,
    "menu: build_colors": PICTURE,
    "menu: build_materials": TRACED,
    "alone: build_scenes": TRACED,
    "alone: rendering": PICTURE,
    "alone: styles": TRACED,
    "alone: table_grid": PICTURE,
    "alone: light": PICTURE,
    "alone: video": "makes a video",
    "play physics: sharp_at_rest": TRACED,
    "color and mass: arms_keep_their_colors": PICTURE,
    "placing: in_the_other_look": PICTURE,
    "desk lamp: shadow_falls_where_it_should": PICTURE,
    "desk lamp: highlight_follows": PICTURE,
    "grid: an_old_world": PICTURE,
    "grid: lines_on_a_turned_block": PICTURE,
    "grid: lines_from_the_wrist": PICTURE,
    "recordings: as_a_video": "makes a video",
}

CHECKS = {
    "unit tests: urdf": {"the real arm's meshes and materials": ("expects paths that begin with /, as on the Mac", [r"meshPath\[0\] == '/'"])},
    "unit tests: scenes": {
        "a scene that cannot be saved": (FILES_OF_THE_MAC, [
            r"!saveScene\(path, saved, error\)", r'contains\(error, "Could not save scene"\)', r"filesIn\(path\) == before",
        ]),
        "a scene with anything wrong is not opened": ("opens a file whose name Windows doesn't allow", [r'the file of part <4> & "more" is missing']),
    },
    "unit tests: worlds": {
        "a copy that is called off or fails": (FILES_OF_THE_MAC, [r'worlds / "unreadable"', r"names\(\) == before"]),
        "the one saved last comes first": (FILES_OF_THE_MAC, [r"list\.names\.size\(\) == 5", r'list\.names\[3\] == "old"']),
        "each world that was saved is whole": (FILES_OF_THE_MAC, [r"child > 0", r"copiesSeen > 20 && inTheMiddle > 5 \| 0 copies, 0 unfinished"]),
        "whenever the program is killed while they move": (FILES_OF_THE_MAC, [r"inTheMiddle > 2"]),
        "what cannot be moved stays": (FILES_OF_THE_MAC, [r"Recordings\(loose, locked, error\)", r'everythingIn\(loose\)\.count\("stuck\.txt"\)']),
    },
    "unit tests: normal store": {"a store can be replaced while others read it": (FILES_OF_THE_MAC, [
        r"least == 0 && most <= 2", r"failed == 0", r'\(closed \+ "/normals\.bin"',
    ])},
    "unit tests: touching": {"are quick to check": (SPEED, [r"milliseconds < 30"])},
    "armed recording": {"a whole path that file": ("expects paths that begin with /, as on the Mac", [
        r"file: \['([^']+\\\\streamer\\\\recordings\\\\wave\.txt)', '\1', 'C:\\\\a world\\\\recordings\\\\wave\.txt'\]$",
    ])},
    "menu: tabs": {"in a low window the wheel scrolls the menu": PICTURE},
    "menu: build_table": {"a square table leaves no black holes": PICTURE},
    "menu: command_line": {"--screenshot with samples arriving is of the pose they give": PICTURE},
    "menu: world": {"... and shows that": PICTURE, "... and is the one that is lit": PICTURE},
    "menu: ball_from_the_wrist": {
        "the ball can be seen between the fingers": PICTURE,
        "it is back in the view after that, and away while a video is made": "makes a video",
        "no picture of the saved video has the ball": "makes a video",
    },
    "menu: wrist_view": {
        "... which is lit in the menu": PICTURE,
        "the box is drawn where the wrist's camera sees it": PICTURE,
        "the simulator finished without a failed step": (TRACED, [r"waited in vain for traced=done"]),
    },
    "worlds: those_of_no_world": {"... nor while one is about to be made": (JUST_THEN, [r"\['take-01', 'wave', 'demo'\]"])},
    "arm physics: shows_who_cannot": {"its load is written in red": PICTURE},
    "arm physics: the_arm_is_sent_the_same": {"recording: the arm on screen stood where it was placed, to the last digit, though": (
        TOO_SHORT, [r"^\(\(0\.0000, 0\.0000, -?0\.0000\), \(-?0\.000\d, -?0\.000\d, -?0\.000\d\)\)$"],
    )},
    "several arms: only_one_reaches_the_real_arm_by_recording": {": the motors were on": (TOO_SHORT, [r"^None$"])},
    "touches: off_until_asked": {
        "... and not while it is on": PICTURE,
        "the dot is where they touch, in the color of what holds": PICTURE,
    },
    "touches: colors_on_a_slope": {"the color says so as well": PICTURE},
}

KNOWN_FAULTS = {
    "alone: build_limits": (
        "a fault of the simulator, also in main: it closes only once it has cut a big part into pieces, which can take two minutes",
        "TimeoutExpired",
    ),
}

REPLACED = {
    "simulator/src/process.cpp": "unit tests (process), menu, armed recording",
    "simulator/src/udp.cpp": "unit tests (udp), menu",
    "simulator/src/app/refresh_clock.cpp": "menu and alone",
    "simulator/src/app/choose_files.mm": "nothing tests the Mac's file panel, so try it by hand",
    "simulator/src/trash.mm": "worlds and menu",
    "simulator/src/video.mm": "menu and alone",
    "simulator/src/pathtracer/chip.mm": "path tracer and traced view",
    "simulator/src/pathtracer/denoise.metal": "path tracer and traced view",
    "simulator/src/pathtracer/develop.metal": "path tracer and traced view",
    "simulator/src/pathtracer/metal_exposure.mm": "path tracer and traced view",
    "simulator/src/pathtracer/metal_preview.mm": "path tracer and traced view",
    "simulator/src/pathtracer/motion_scaler.mm": "path tracer and traced view",
    "simulator/src/pathtracer/picture_memory.mm": "path tracer and traced view",
    "simulator/src/pathtracer/preview.metal": "path tracer and traced view",
    "simulator/src/pathtracer/sample_plan.metal": "path tracer and traced view",
    "simulator/src/pathtracer/trace.metal": "path tracer and traced view",
}
