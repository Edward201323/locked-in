#!/usr/bin/env python3

import os
import sys

from menu_tests_command_line import command_line, played_from_command_line, tools
from menu_tests_editing import (
    build_colors, build_fields, build_materials, build_objects, build_overlaps, build_parts, build_touching, explorer,
    handles_in_use, home_tools, scaling, scaling_under_arm, toolbox, turning,
)
from menu_tests_pages import (
    dock_says_branch, esc_never_closes, fold_home, home_many_parts, home_tidy, one_stop, pages, select_lets_go,
    stop_before_sliders, stop_keys, tabs,
)
from menu_tests_real_arm import (
    build_with_motors, close_while_driving, drive_the_arm, leaving_with_motors, live_arm, play_on_the_arm,
    play_on_the_arm_to_the_end, pose_on_screen, real_arm_is_off_at_first, stop_before_play_on_arm_has_loaded,
)
from menu_tests_recordings import (
    as_the_real_arm, as_the_real_arm_beside_the_motors, build_and_recordings, call_off_before_the_recorder_has_loaded, long_list,
    playback_on_screen, record_by_hand, record_with_sliders, rename_and_delete,
)
from menu_tests_tables_and_arms import (
    arm_on_screen_may_go, build_arm_in_use, build_robots, build_saved_without_arm, build_stop_keys, build_table,
    build_tables, build_tables_stop_arm, build_while_moving, build_without_arm, pages_without_arm, view_without_arm,
)
from menu_tests_view import (
    ball_from_the_wrist, camera_faster_with_shift, gliding, grid_on_plastic, idle_views_pictures, light, rendering, styles,
    table_grid, video, wrist_view,
)
from menu_tests_worlds import build_files, build_leaving, build_limits, build_quit, build_scenes, world
from simulator_run import chosen_scenarios, only_alone_or_only_shared, run_in_turns

SCENARIOS = [
    tabs,
    pages,
    stop_keys,
    esc_never_closes,
    select_lets_go,
    dock_says_branch,
    stop_before_sliders,
    one_stop,
    home_tools,
    scaling,
    scaling_under_arm,
    turning,
    handles_in_use,
    explorer,
    toolbox,
    world,
    home_many_parts,
    home_tidy,
    build_parts,
    build_colors,
    build_materials,
    build_table,
    build_while_moving,
    build_with_motors,
    build_stop_keys,
    build_and_recordings,
    build_fields,
    build_touching,
    build_tables,
    build_tables_stop_arm,
    build_robots,
    build_without_arm,
    pages_without_arm,
    build_arm_in_use,
    view_without_arm,
    build_saved_without_arm,
    build_objects,
    build_overlaps,
    build_files,
    build_limits,
    build_scenes,
    build_leaving,
    leaving_with_motors,
    as_the_real_arm,
    as_the_real_arm_beside_the_motors,
    build_quit,
    fold_home,
    idle_views_pictures,
    gliding,
    wrist_view,
    ball_from_the_wrist,
    real_arm_is_off_at_first,
    playback_on_screen,
    rename_and_delete,
    long_list,
    call_off_before_the_recorder_has_loaded,
    record_by_hand,
    record_with_sliders,
    pose_on_screen,
    drive_the_arm,
    close_while_driving,
    play_on_the_arm,
    play_on_the_arm_to_the_end,
    stop_before_play_on_arm_has_loaded,
    live_arm,
    command_line,
    rendering,
    styles,
    table_grid,
    grid_on_plastic,
    light,
    video,
    tools,
    camera_faster_with_shift,
    played_from_command_line,
    arm_on_screen_may_go,
]
# Beside these a window in Studio falls under 30 frames a second, and the pretend arm behind the clock.
TRACING = (idle_views_pictures, command_line, build_materials)
# Beside other windows these fail now and then: they time things, or compare pictures pixel by pixel.
ALONE = (build_files, build_limits, video, gliding, rendering, styles, table_grid, light, build_scenes)


def main() -> int:
    if "--show" in sys.argv:
        del os.environ["SO101_HIDDEN"]
    wanted = only_alone_or_only_shared(chosen_scenarios(SCENARIOS), ALONE)
    turns = [
        [s for s in wanted if s in TRACING],
        [s for s in wanted if s not in TRACING + ALONE],
        *([s] for s in wanted if s in ALONE),
    ]
    return run_in_turns(turns, "menu")


if __name__ == "__main__":
    sys.exit(main())
