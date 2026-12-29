cmake_minimum_required(VERSION 3.16)
project(so101_simulator CXX OBJCXX)  # Objective-C++ for the one file that talks to macOS's video encoder

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT APPLE)
  message(FATAL_ERROR "This build uses macOS's own OpenGL 4.1 headers; other systems need a GL loader such as GLAD.")
endif()

find_package(glfw3 3.3 REQUIRED)
find_package(tinyxml2 REQUIRED)
find_package(OpenGL REQUIRED)

get_filename_component(STREAMER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../streamer" ABSOLUTE)
# The Python the streamer's scripts need (the one with LeRobot): whichever
# "python3" is first when this is configured. The simulator puts its folder on
# the PATH of the scripts it starts if it is not there already, which it is
# not when the simulator is started from the Finder as an app.
find_program(SO101_PYTHON python3)
get_filename_component(PYTHON_DIR "${SO101_PYTHON}" DIRECTORY)

# The parts' smooth normals are worked out here, so that the simulator need not do it when it starts (src/normalstore.h).
# They carry the version of the code that made them.
file(GLOB NORMALS_PARTS CONFIGURE_DEPENDS RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}" src/normals/*.cpp src/normals/*.h)
set(NORMALS_SOURCES src/normals.cpp src/stl.cpp ${NORMALS_PARTS})
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${NORMALS_SOURCES})
set(NORMALS_CODE "")
foreach(source IN LISTS NORMALS_SOURCES)
  file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/${source}" code)
  string(APPEND NORMALS_CODE "${code}")
endforeach()
set_source_files_properties(src/normalstore.cpp PROPERTIES COMPILE_DEFINITIONS "NORMALS_CODE=\"${NORMALS_CODE}\"")
file(GLOB PART_FILES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/model/assets/*.stl")
set(NORMALS_FILE "${CMAKE_CURRENT_BINARY_DIR}/normals.bin")
add_executable(make_normals tools/make_normals.cpp src/normalstore.cpp ${NORMALS_SOURCES})
target_include_directories(make_normals PRIVATE src)
target_compile_options(make_normals PRIVATE -Wall -Wextra)
add_custom_command(OUTPUT "${NORMALS_FILE}" COMMAND make_normals "${NORMALS_FILE}" ${PART_FILES}
  DEPENDS make_normals ${PART_FILES} VERBATIM)
add_custom_target(part_normals DEPENDS "${NORMALS_FILE}")

# Each folder in src/styles is one graphics style, and all of its .cpp files are built. To build only some of them:
#   cmake -S simulator -B some/folder -DSO101_STYLES="studio"
set(SO101_STYLES
  studio
  traced
  CACHE STRING "The graphics styles to build")
set(STYLE_SOURCES)
foreach(style IN LISTS SO101_STYLES)
  file(GLOB found CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/styles/${style}/*.cpp")
  if(NOT found)
    # Most likely the build folder remembers the list from when there was such a style.
    message(FATAL_ERROR "There is no graphics style called ${style} in src/styles. To build the ones there are:\n"
      "  cmake -S \"${CMAKE_CURRENT_SOURCE_DIR}\" -B \"${CMAKE_BINARY_DIR}\" -USO101_STYLES")
  endif()
  list(APPEND STYLE_SOURCES ${found})
endforeach()

# The path tracer. Like a style it draws the scene, but it needs neither a window nor OpenGL, so a test can link it as it
# is: target_link_libraries(my_test PRIVATE pathtracer), and include "pathtracer/world.h" and its neighbours. It takes
# its shapes, lamps and materials from the Studio style.
file(GLOB PATHTRACER_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/pathtracer/*.cpp" "${CMAKE_CURRENT_SOURCE_DIR}/src/pathtracer/*.mm")
# Its shaders are compiled by Metal when it starts, so the program has their text in it. The headers are in both languages.
set(SHADER_SOURCE "")
foreach(name metal_compat.h random.h scene_types.h reflection.h lamps.h paper.h patterns.h surfaces.h plastic.h path.h camera_ray.h
    film_curve.h shader_types.h trace.metal denoise.metal sample_plan.metal develop.metal preview.metal)
  set(path "${CMAKE_CURRENT_SOURCE_DIR}/src/pathtracer/${name}")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${path}")
  file(READ "${path}" text)
  string(REPLACE "#pragma once\n" "" text "${text}")
  string(REGEX REPLACE "#include \"[^\n]*\n" "" text "${text}")
  string(APPEND SHADER_SOURCE "${text}")
endforeach()
configure_file("${CMAKE_CURRENT_SOURCE_DIR}/src/pathtracer/shader_source.h.in" "${CMAKE_CURRENT_BINARY_DIR}/made/shader_source.h" @ONLY)
# Studio draws the patterns in materials with the same text. GLSL has no namespaces.
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/src/pathtracer/patterns.h" PATTERNS)
string(REGEX REPLACE "#pragma once\n|#include \"[^\n]*\n|namespace pathtracer {\n|\n}\n$" "" PATTERNS "${PATTERNS}")
configure_file("${CMAKE_CURRENT_SOURCE_DIR}/src/styles/studio/shaders/patterns.h.in" "${CMAKE_CURRENT_BINARY_DIR}/made/patterns_source.h" @ONLY)
set(SHARED_WITH_STUDIO
  "${CMAKE_CURRENT_SOURCE_DIR}/src/styles/studio/geometry.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/styles/studio/light_rig.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/styles/studio/materials.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/styles/studio/screws.cpp"
)
list(REMOVE_ITEM STYLE_SOURCES ${SHARED_WITH_STUDIO})
add_library(pathtracer STATIC ${PATHTRACER_SOURCES} ${SHARED_WITH_STUDIO})
target_include_directories(pathtracer PUBLIC src PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/made")
target_link_libraries(pathtracer PUBLIC "-framework Metal" "-framework MetalFX" "-framework Foundation")
set_source_files_properties(src/pathtracer/chip.mm src/pathtracer/picture_memory.mm src/pathtracer/metal_exposure.mm src/pathtracer/metal_preview.mm
  src/pathtracer/motion_scaler.mm
  PROPERTIES COMPILE_FLAGS "-fobjc-arc")
target_compile_options(pathtracer PRIVATE -Wall -Wextra)

add_executable(simulator
  src/main.cpp
  src/app/arm_cable.cpp
  src/app/arm_collision.cpp
  src/app/arm_in_hand.cpp
  src/app/arm_jobs.cpp
  src/app/recorded_world.cpp
  src/app/world_player.cpp
  src/app/grab.cpp
  src/app/grabber.cpp
  src/app/arm_model.cpp
  src/app/arm_sections.cpp
  src/app/arm_session.cpp
  src/app/arm_session_motion.cpp
  src/app/background_work.cpp
  src/app/captures.cpp
  src/app/choose_files.mm
  src/app/command_checks.cpp
  src/app/default_worlds.cpp
  src/app/explorer.cpp
  src/app/frame_stats.cpp
  src/app/gripper_target.cpp
  src/app/led_arm.cpp
  src/app/home_page.cpp
  src/app/menu.cpp
  src/app/menu_pages.cpp
  src/app/options.cpp
  src/app/overlay.cpp
  src/app/part_handles.cpp
  src/app/part_in_view.cpp
  src/app/part_touches.cpp
  src/app/physics_bar.cpp
  src/app/piece_work.cpp
  src/app/playing.cpp
  src/app/properties.cpp
  src/app/recording_check.cpp
  src/app/recordings_section.cpp
  src/app/recording_list.cpp
  src/app/run_window.cpp
  src/app/scene_editor.cpp
  src/app/scene_editor_placing.cpp
  src/app/scene_editor_worlds.cpp
  src/app/scene_items.cpp
  src/app/scene_list.cpp
  src/app/scene_physics.cpp
  src/app/see_through.cpp
  src/app/state_file.cpp
  src/app/status_text.cpp
  src/app/test_script.cpp
  src/app/thing_buttons.cpp
  src/app/tipping_news.cpp
  src/app/toolbox_page.cpp
  src/app/touches_in_view.cpp
  src/app/trace_to_file.cpp
  src/app/user_input.cpp
  src/app/view_camera.cpp
  src/app/view_of_scene.cpp
  src/app/refresh_clock.cpp
  src/app/window.cpp
  src/app/world_list.cpp
  src/app/world_page.cpp
  src/arm_body.cpp
  src/camera.cpp
  src/icons.cpp
  src/ik.cpp
  src/jointmap.cpp
  src/kinematics.cpp
  src/mesh_list.cpp
  src/normals.cpp
  ${NORMALS_PARTS}
  src/normalstore.cpp
  src/control_mesh.cpp
  src/control_part.cpp
  src/moving_piece.cpp
  src/openable_mesh.cpp
  src/openable_part.cpp
  src/part_file.cpp
  src/part_looks.cpp
  src/part_mesh.cpp
  src/png.cpp
  src/ready_mesh.cpp
  src/robot_model.cpp
  src/scene_file.cpp
  src/scene_layout.cpp
  src/table_form.cpp
  src/table_mesh.cpp
  src/simulated_arm.cpp
  src/solids/part_bodies.cpp
  src/solids/placement.cpp
  src/solids/solid.cpp
  src/solids/touching.cpp
  src/process.cpp
  src/renderer.cpp
  src/selfcollision.cpp
  src/shapes.cpp
  src/stl.cpp
  src/stl_body.cpp
  src/styles/gl_tools.cpp
  src/styles/style.cpp
  src/textedit.cpp
  src/trash.mm
  src/udp.cpp
  src/ui.cpp
  src/urdf.cpp
  src/video.mm
  src/world_files.cpp
  ${STYLE_SOURCES}
)
set_source_files_properties(src/video.mm src/trash.mm src/app/choose_files.mm PROPERTIES COMPILE_FLAGS "-fobjc-arc")
target_include_directories(simulator PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/made")
target_link_libraries(simulator PRIVATE pathtracer physics glfw tinyxml2::tinyxml2 OpenGL::GL
  "-framework AVFoundation" "-framework CoreMedia" "-framework CoreVideo" "-framework Foundation"
  "-framework AppKit" "-framework UniformTypeIdentifiers")
target_compile_options(simulator PRIVATE -Wall -Wextra)
add_dependencies(simulator part_normals)
target_compile_definitions(simulator PRIVATE
  GL_SILENCE_DEPRECATION
  GLFW_INCLUDE_NONE
  DEFAULT_URDF="${CMAKE_CURRENT_SOURCE_DIR}/model/so101_new_calib.urdf"
  DEFAULT_JOINT_MAP="${CMAKE_CURRENT_SOURCE_DIR}/joint_map.txt"
  DEFAULT_FONT="${CMAKE_CURRENT_SOURCE_DIR}/assets/font.pgm"
  DEFAULT_NORMALS="${NORMALS_FILE}"
  DEFAULT_WORLDS="${CMAKE_CURRENT_SOURCE_DIR}/default_worlds"
  DEFAULT_STREAMER_DIR="${STREAMER_DIR}"
  DEFAULT_PYTHON_DIR="${PYTHON_DIR}"
)
add_custom_command(TARGET simulator POST_BUILD
  COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/tools/name_after_branch.sh" "$<TARGET_FILE:simulator>" VERBATIM)

# The simulator as an app that can be double-clicked:
#   cmake --build simulator/build --target app
add_custom_target(app COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/tools/make_app.sh" DEPENDS simulator VERBATIM)

# The unit tests: everything that needs no window, checked without one.
#   cmake --build simulator/build --target simulator_tests && simulator/build/simulator_tests
add_executable(simulator_tests
  tests/unit_tests.cpp
  tests/scene_tests.cpp
  tests/scene_physics_tests.cpp
  tests/loose_scene_tests.cpp
  tests/arm_jobs_tests.cpp
  tests/grab_tests.cpp
  tests/control_part_tests.cpp
  tests/openable_part_tests.cpp
  tests/part_touches_tests.cpp
  tests/placement_tests.cpp
  tests/recorded_tests.cpp
  tests/session_tests.cpp
  tests/touching_tests.cpp
  tests/world_tests.cpp
  tests/table_tests.cpp
  tests/default_world_tests.cpp
  src/app/arm_collision.cpp
  src/app/arm_jobs.cpp
  src/app/recorded_world.cpp
  src/app/grab.cpp
  src/app/arm_model.cpp
  src/app/arm_session.cpp
  src/app/arm_session_motion.cpp
  src/app/led_arm.cpp
  src/app/part_touches.cpp
  src/app/piece_work.cpp
  src/app/recording_check.cpp
  src/app/recording_list.cpp
  src/app/scene_list.cpp
  src/app/scene_physics.cpp
  src/arm_body.cpp
  src/camera.cpp
  src/ik.cpp
  src/jointmap.cpp
  src/kinematics.cpp
  src/mesh_list.cpp
  src/normals.cpp
  ${NORMALS_PARTS}
  src/normalstore.cpp
  src/control_mesh.cpp
  src/control_part.cpp
  src/moving_piece.cpp
  src/openable_mesh.cpp
  src/openable_part.cpp
  src/part_file.cpp
  src/part_looks.cpp
  src/part_mesh.cpp
  src/png.cpp
  src/ready_mesh.cpp
  src/robot_model.cpp
  src/scene_file.cpp
  src/scene_layout.cpp
  src/table_form.cpp
  src/table_mesh.cpp
  src/simulated_arm.cpp
  src/solids/part_bodies.cpp
  src/solids/placement.cpp
  src/solids/solid.cpp
  src/solids/touching.cpp
  src/process.cpp
  src/selfcollision.cpp
  src/shapes.cpp
  src/stl.cpp
  src/stl_body.cpp
  src/udp.cpp
  src/urdf.cpp
  src/world_files.cpp
)
target_include_directories(simulator_tests PRIVATE src)
target_link_libraries(simulator_tests PRIVATE pathtracer physics glfw tinyxml2::tinyxml2)
target_compile_options(simulator_tests PRIVATE -Wall -Wextra)
add_dependencies(simulator_tests part_normals)
# No test finds the scripts that reach the arm by itself: the session's tests have stand-ins of their own.
target_compile_definitions(simulator_tests PRIVATE
  GLFW_INCLUDE_NONE
  TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/model/so101_new_calib.urdf"
  TEST_JOINT_MAP="${CMAKE_CURRENT_SOURCE_DIR}/joint_map.txt"
  TEST_NORMALS="${NORMALS_FILE}"
  TEST_DEFAULT_WORLDS="${CMAKE_CURRENT_SOURCE_DIR}/default_worlds"
  TEST_DEMO="${STREAMER_DIR}/recordings/demo.txt"
  DEFAULT_URDF=""
  DEFAULT_JOINT_MAP=""
  DEFAULT_FONT=""
  DEFAULT_NORMALS=""
  DEFAULT_WORLDS=""
  DEFAULT_STREAMER_DIR="/nowhere"
)

# The path tracer held against exact answers, on the processor and on the graphics chip.
#   cmake --build simulator/build --target pathtracer_tests && simulator/build/pathtracer_tests [words of a test's name]
add_executable(pathtracer_tests
  tests/pathtracer_tests.cpp
  tests/engine_tests.cpp
  tests/job_tests.cpp
  src/mesh_list.cpp
  src/normals.cpp
  ${NORMALS_PARTS}
  src/normalstore.cpp
  src/shapes.cpp
  src/stl.cpp
)
target_link_libraries(pathtracer_tests PRIVATE pathtracer)
target_compile_options(pathtracer_tests PRIVATE -Wall -Wextra)
target_compile_definitions(pathtracer_tests PRIVATE TEST_MESHES="${CMAKE_CURRENT_SOURCE_DIR}/model/assets")

# Rigid bodies: falling, hitting, sliding, rolling and resting. It needs nothing but the standard library.
file(GLOB PHYSICS_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/physics/*.cpp")
add_library(physics STATIC ${PHYSICS_SOURCES})
target_include_directories(physics PUBLIC src)
# The same sums in the same order on every build, or the motion would not be the same to the last bit.
target_compile_options(physics PRIVATE -Wall -Wextra -ffp-contract=off)

# The physics against formulas, without a window or the graphics chip.
#   cmake --build simulator/build --target physics_tests && simulator/build/physics_tests [words of a test's name]
add_executable(physics_tests
  tests/physics_tests.cpp
  tests/arm_tests.cpp
  tests/control_tests.cpp
  tests/hinge_friction_tests.cpp
  tests/hinge_tests.cpp
  tests/hollow_tests.cpp
  tests/loose_tests.cpp
  tests/nearest_tests.cpp
  tests/odd_start_tests.cpp
  tests/opening_tests.cpp
  tests/power_supply_tests.cpp
  tests/real_grip_tests.cpp
  tests/real_run_tests.cpp
  src/app/arm_model.cpp
  src/app/led_arm.cpp
  src/app/part_touches.cpp
  src/arm_body.cpp
  src/jointmap.cpp
  src/kinematics.cpp
  src/normals.cpp
  ${NORMALS_PARTS}
  src/normalstore.cpp
  src/stl.cpp
  src/urdf.cpp
)
target_link_libraries(physics_tests PRIVATE physics tinyxml2::tinyxml2)
target_compile_options(physics_tests PRIVATE -Wall -Wextra)
target_compile_definitions(physics_tests PRIVATE
  TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/model/so101_new_calib.urdf"
  TEST_JOINT_MAP="${CMAKE_CURRENT_SOURCE_DIR}/joint_map.txt"
  TEST_DEMO="${STREAMER_DIR}/recordings/demo.txt"
  TEST_REAL_SAG="${CMAKE_CURRENT_SOURCE_DIR}/tests/real_sag.txt"
  TEST_REAL_RUNS="${CMAKE_CURRENT_SOURCE_DIR}/tests/real_runs.txt"
  TEST_ARM_TORQUES="${CMAKE_CURRENT_SOURCE_DIR}/tests/arm_torques.py"
  TEST_ARM_TIPPING="${CMAKE_CURRENT_SOURCE_DIR}/tests/arm_tipping.py"
  TEST_ARM_WEIGHTS="${CMAKE_CURRENT_SOURCE_DIR}/tests/arm_weights.py"
  TEST_DRAWER_TIPPING="${CMAKE_CURRENT_SOURCE_DIR}/tests/drawer_tipping.py"
  TEST_PYTHON="${SO101_PYTHON}"
)

# Films the physics with the path tracer. Not part of a normal build.
#   cmake --build simulator/build --target physics_film && simulator/build/physics_film videos
add_executable(physics_film EXCLUDE_FROM_ALL
  tools/physics_film.cpp
  src/app/arm_model.cpp
  src/arm_body.cpp
  src/jointmap.cpp
  src/kinematics.cpp
  src/mesh_list.cpp
  src/normals.cpp
  ${NORMALS_PARTS}
  src/normalstore.cpp
  src/png.cpp
  src/ready_mesh.cpp
  src/shapes.cpp
  src/solids/solid.cpp
  src/stl.cpp
  src/stl_body.cpp
  src/urdf.cpp
  src/video.mm
)
target_include_directories(physics_film PRIVATE tests)  # The arm's motion in "open" is one that the tests check.
target_compile_definitions(physics_film PRIVATE
  TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/model/so101_new_calib.urdf"
  TEST_JOINT_MAP="${CMAKE_CURRENT_SOURCE_DIR}/joint_map.txt"
)
target_link_libraries(physics_film PRIVATE physics pathtracer tinyxml2::tinyxml2
  "-framework AVFoundation" "-framework CoreMedia" "-framework CoreVideo" "-framework Foundation")
target_compile_options(physics_film PRIVATE -Wall -Wextra)

# Saves the traced view's pictures of a moving arm beside the finished ones of the same moments. Not part of a normal build.
#   cmake --build simulator/build --target moving_pictures && python3 simulator/tools/moving_report.py --help
add_executable(moving_pictures EXCLUDE_FROM_ALL
  tools/moving_pictures.cpp
  src/app/arm_model.cpp
  src/jointmap.cpp
  src/kinematics.cpp
  src/mesh_list.cpp
  src/normals.cpp
  ${NORMALS_PARTS}
  src/normalstore.cpp
  src/control_mesh.cpp
  src/control_part.cpp
  src/moving_piece.cpp
  src/openable_mesh.cpp
  src/openable_part.cpp
  src/part_looks.cpp
  src/part_mesh.cpp
  src/ready_mesh.cpp
  src/scene_layout.cpp
  src/shapes.cpp
  src/solids/solid.cpp
  src/stl.cpp
  src/stl_body.cpp
  src/table_form.cpp
  src/table_mesh.cpp
  src/urdf.cpp
)
add_dependencies(moving_pictures part_normals)
target_include_directories(moving_pictures PRIVATE src)
target_compile_definitions(moving_pictures PRIVATE
  TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/model/so101_new_calib.urdf"
  TEST_JOINT_MAP="${CMAKE_CURRENT_SOURCE_DIR}/joint_map.txt"
  NORMALS="${NORMALS_FILE}"
  DEMO_RECORDING="${STREAMER_DIR}/recordings/demo.txt"
)
target_link_libraries(moving_pictures PRIVATE physics pathtracer tinyxml2::tinyxml2)
target_compile_options(moving_pictures PRIVATE -Wall -Wextra)
