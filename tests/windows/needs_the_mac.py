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
    "speed of touching": WHY["speed"],
}

CHIP = "runs on the graphics chip"
NO_METAL = r"\| there is no Metal on Windows$"
PARTS = {
    "path tracer": [("metal", [CHIP]), ("job", [CHIP]), ("wrist blur", [CHIP]), ("wrist sensor", [CHIP])],
}

PICTURE = "looks at a picture"
TRACED = "asks for the traced view"
MADE_FOR_THE_MAC = "tests how the Mac's app is named and built"
FILES_OF_THE_MAC = "tests how the Mac treats files that are locked, open or half written"
SPEED = "reads how fast it runs"
JUST_THEN = "looks for 0.6 s at a list that is read anew every 2 s, and here the recording is in it by then"

BLURS = "needs the graphics chip, which draws each blurred picture"

SCENARIOS = {
    "unit tests: process": "tests how the Mac starts and stops programs",
    "menu: dock_says_branch": MADE_FOR_THE_MAC,
    "settings: a_slow_start_leaves_time_to_read": "holds the program back with a signal that Windows does not have",
    "menu: build_colors": PICTURE,
    "menu: build_materials": TRACED,
    "menu: grid_on_plastic": PICTURE,
    "alone: build_scenes": TRACED,
    "alone: rendering": PICTURE,
    "alone: styles": TRACED,
    "alone: table_grid": PICTURE,
    "alone: light": PICTURE,
    "alone: video": "makes a video",
    "play physics: sharp_at_rest": TRACED,
    "lens blur: sharp_until_asked": BLURS,
    "lens blur: says_why_it_stays_sharp": BLURS,
    "lens blur: page_stays_in_place": BLURS,
    "lens blur: soft_behind_the_gripper": BLURS,
    "lens blur: focus_goes_with_the_gripper": BLURS,
    "lens blur: sharp_where_it_says": BLURS,
    "lens blur: without_the_ball": BLURS,
    "lens blur: moment_of_the_click": BLURS,
    "lens blur: loose_arm": BLURS,
    "lens blur: other_arm_or_the_middle": BLURS,
    "lens blur: many_clicks": BLURS,
    "lens blur: in_any_order": BLURS,
    "color and mass: arms_keep_their_colors": PICTURE,
    "placing: in_the_other_look": PICTURE,
    "desk lamp: shadow_falls_where_it_should": PICTURE,
    "desk lamp: highlight_follows": PICTURE,
    "cables: seen_but_not_picked": PICTURE,
    "grid: an_old_world": PICTURE,
    "grid: lines_on_a_turned_block": PICTURE,
    "grid: lines_from_the_wrist": PICTURE,
    "letting go: is_seen": PICTURE,
    "drawing: seen_in_both_views": TRACED,
    "recordings: as_a_video": "makes a video",
    "wrist camera: in_any_order": PICTURE,
    "wrist camera: points_of_the_example": PICTURE,
    "wrist camera: points_of_a_lens_off_centre": PICTURE,
    "wrist camera: points_of_a_barrel": PICTURE,
    "wrist camera: points_before_the_picture_is_finished": TRACED,
    "wrist camera: points_from_an_arm_that_stands_loose": PICTURE,
    "wrist camera: the_ball_of_the_gripper": PICTURE,
    "wrist camera: two_arms_leave_no_trail": TRACED,
    "wrist camera: films_show_no_mix_of_two_arms": "makes a video",
    "wrist camera: pictures_taken_before_the_lens_is_ready": TRACED,
    "wrist camera: other_views_go_on_without_the_lens": TRACED,
    "wrist camera: a_ball_out_of_focus_is_as_wide_as_the_file_says": TRACED,
    "wrist camera: only_what_moves_smears_in_any_order": TRACED,
    "wrist camera: exposure_is_right_in_any_order": TRACED,
    "wrist camera: a_paused_picture_keeps_its_noise": TRACED,
    "wrist camera: noise_goes_on_only_while_something_plays": TRACED,
    "wrist camera: a_fixed_exposure_stays_as_it_is": TRACED,
    "wrist camera: a_jump_or_the_end_of_a_replay_starts_the_exposure_anew": TRACED,
    "wrist camera: films_of_one_recording_are_equally_bright": "makes a video",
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
    "path tracer: lens": {
        "a dot out of focus becomes an even disc": (CHIP, [NO_METAL, r"\| chip: f/"]),
        "a sharp edge before a soft background has no halo": (CHIP, [
            # It names no engine, so a second one would be from the processor.
            NO_METAL, (r"worstBesideEdge\(plainlyBlurred\(sharp, 6\), sharp\) > 0\.1$", 1),
        ]),
    },
    "path tracer: wrist camera": {"the processor and the chip draw a dot": (CHIP, [NO_METAL, r"chip: nothing is there", r"\| chip: "])},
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
    "touches: off_until_asked": {
        "... and not while it is on": PICTURE,
        "the dot is where they touch, in the color of what holds": PICTURE,
    },
    "touches: colors_on_a_slope": {"the color says so as well": PICTURE},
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
