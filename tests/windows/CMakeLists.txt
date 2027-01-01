cmake_minimum_required(VERSION 3.16)
project(so101_on_windows CXX RC)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CODE "" CACHE PATH "The copy of simulator/ that prepare_code.py made, with CMakeLists.txt, src, tests and tools")
set(TREE "" CACHE PATH "The branch's files, for what the program and its tests read")
set(PRETEND_GL "" CACHE FILEPATH "The OpenGL that prepare_code.py made, which draws nothing")
set(TINYXML2 "" CACHE PATH "The folder with tinyxml2.cpp and tinyxml2.h")
set(PYTHON_PATH "" CACHE STRING "Where it finds its modules, with | between the folders")
set(SO101_PYTHON "" CACHE FILEPATH "The Python that the simulator and its tests start")
set(SIMULATOR "${TREE}/simulator")
set(STREAMER "${TREE}/streamer")
get_filename_component(PYTHON_DIR "${SO101_PYTHON}" DIRECTORY)

file(READ "${CODE}/CMakeLists.txt" MAC_LISTS)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CODE}/CMakeLists.txt")
set(ONLY_ON_A_MAC src/process.cpp src/udp.cpp src/app/refresh_clock.cpp src/app/file_stamp.cpp)
function(sources_on_the_mac target result)
  string(REGEX MATCH "add_executable\\(${target}[ \n][^)]*\\)" listed "${MAC_LISTS}")
  string(REGEX MATCHALL "(src|tests|tools)/[a-z0-9_/]+\\.cpp" found "${listed}")
  if(NOT found)
    message(FATAL_ERROR "simulator/CMakeLists.txt has no list of sources for ${target}")
  endif()
  list(REMOVE_ITEM found ${ONLY_ON_A_MAC})
  list(TRANSFORM found PREPEND "${CODE}/")
  file(GLOB normals CONFIGURE_DEPENDS "${CODE}/src/normals/*.cpp")
  list(APPEND found ${normals} ${ARGN})
  list(REMOVE_DUPLICATES found)
  set(${result} ${found} PARENT_SCOPE)
endfunction()

file(READ "${CODE}/src/pathtracer/patterns.h" PATTERNS)
string(REGEX REPLACE "#pragma once\n|#include \"[^\n]*\n|namespace pathtracer {\n|\n}\n$" "" PATTERNS "${PATTERNS}")
configure_file("${CODE}/src/styles/studio/shaders/patterns.h.in" "${CMAKE_BINARY_DIR}/made/patterns_source.h" @ONLY)

# Without -ffp-contract=off the same scene moves differently from build to build.
add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:-include;${CMAKE_CURRENT_SOURCE_DIR}/mac_headers/forced.h;-ffp-contract=off;-w>")
add_compile_definitions(_USE_MATH_DEFINES GLFW_INCLUDE_NONE NORMALS_CODE="on Windows")
add_link_options(-static)
include_directories("${CMAKE_CURRENT_SOURCE_DIR}/mac_headers" "${CODE}/src" "${CMAKE_BINARY_DIR}/made" "${TINYXML2}")
add_library(tinyxml2 STATIC "${TINYXML2}/tinyxml2.cpp")

file(GLOB PHYSICS CONFIGURE_DEPENDS "${CODE}/src/physics/*.cpp")
add_library(physics STATIC ${PHYSICS})

file(GLOB PATHTRACER CONFIGURE_DEPENDS "${CODE}/src/pathtracer/*.cpp")
file(GLOB STYLES CONFIGURE_DEPENDS "${CODE}/src/styles/studio/*.cpp" "${CODE}/src/styles/traced/*.cpp")
set(SHARED_WITH_STUDIO ${STYLES})
list(FILTER SHARED_WITH_STUDIO INCLUDE REGEX "/(geometry|light_rig|materials|screws)\\.cpp$")
list(REMOVE_ITEM STYLES ${SHARED_WITH_STUDIO})
add_library(pathtracer STATIC ${PATHTRACER} ${SHARED_WITH_STUDIO} "${CODE}/src/camera_lens.cpp" no_metal.cpp)

add_library(windows_parts OBJECT windows_parts.cpp "${PRETEND_GL}" on_windows.rc)
target_compile_definitions(windows_parts PRIVATE PRETEND_PYTHON="${CMAKE_CURRENT_SOURCE_DIR}/pretend_python" PYTHON="${SO101_PYTHON}" PYTHON_PATH="${PYTHON_PATH}")
target_link_libraries(windows_parts PUBLIC ws2_32 winmm)

sources_on_the_mac(make_normals MAKE_NORMALS "${CODE}/src/normals.cpp" "${CODE}/src/stl.cpp")
add_executable(make_normals ${MAKE_NORMALS})
target_link_libraries(make_normals PRIVATE windows_parts)
file(GLOB PART_FILES CONFIGURE_DEPENDS "${SIMULATOR}/model/assets/*.stl")
set(NORMALS_FILE "${CMAKE_BINARY_DIR}/normals.bin")
add_custom_command(OUTPUT "${NORMALS_FILE}" COMMAND make_normals "${NORMALS_FILE}" ${PART_FILES} DEPENDS make_normals ${PART_FILES} VERBATIM)
add_custom_target(part_normals ALL DEPENDS "${NORMALS_FILE}")

sources_on_the_mac(simulator SIMULATOR_SOURCES)
add_executable(simulator ${SIMULATOR_SOURCES} ${STYLES})
target_link_libraries(simulator PRIVATE windows_parts pathtracer physics tinyxml2)
target_compile_definitions(simulator PRIVATE
  DEFAULT_URDF="${SIMULATOR}/model/so101_new_calib.urdf"
  DEFAULT_JOINT_MAP="${SIMULATOR}/joint_map.txt"
  DEFAULT_CALIBRATION="${STREAMER}/reference_calibration.txt"
  DEFAULT_FONT="${SIMULATOR}/assets/font.pgm"
  DEFAULT_NORMALS="${NORMALS_FILE}"
  DEFAULT_WORLDS="${SIMULATOR}/default_worlds"
  DEFAULT_WRIST_CAMERAS="${SIMULATOR}/wrist_cameras"
  DEFAULT_ROOM_PHOTO="${SIMULATOR}/assets/small_empty_room_1_white_2k.hdr"
  DEFAULT_STREAMER_DIR="${STREAMER}"
  DEFAULT_PYTHON_DIR="${PYTHON_DIR}")

set(WHAT_TESTS_READ
  TEST_URDF="${SIMULATOR}/model/so101_new_calib.urdf"
  TEST_JOINT_MAP="${SIMULATOR}/joint_map.txt"
  TEST_CALIBRATION="${STREAMER}/reference_calibration.txt"
  TEST_NORMALS="${NORMALS_FILE}"
  TEST_DEFAULT_WORLDS="${SIMULATOR}/default_worlds"
  TEST_WOULD_STOP="${STREAMER}/would_stop.py"
  TEST_MESHES="${SIMULATOR}/model/assets"
  TEST_ROOM_PHOTO="${SIMULATOR}/assets/small_empty_room_1_white_2k.hdr"
  TEST_DEMO="${STREAMER}/recordings/demo.txt"
  TEST_REAL_SAG="${SIMULATOR}/tests/real_sag.txt"
  TEST_REAL_RUNS="${SIMULATOR}/tests/real_runs.txt"
  TEST_ARM_TORQUES="${SIMULATOR}/tests/arm_torques.py"
  TEST_ARM_TIPPING="${SIMULATOR}/tests/arm_tipping.py"
  TEST_ARM_WEIGHTS="${SIMULATOR}/tests/arm_weights.py"
  TEST_DRAWER_TIPPING="${SIMULATOR}/tests/drawer_tipping.py"
  TEST_PYTHON="${SO101_PYTHON}")
# With the real streamer folder here, a test could move the real arm.
set(NOTHING_REAL DEFAULT_URDF="" DEFAULT_JOINT_MAP="" DEFAULT_CALIBRATION="" DEFAULT_FONT="" DEFAULT_NORMALS="" DEFAULT_WORLDS="" DEFAULT_WRIST_CAMERAS="" DEFAULT_ROOM_PHOTO="" DEFAULT_STREAMER_DIR="/nowhere")
foreach(tests simulator_tests physics_tests pathtracer_tests)
  sources_on_the_mac(${tests} SOURCES)
  add_executable(${tests} ${SOURCES})
  target_link_libraries(${tests} PRIVATE windows_parts pathtracer physics tinyxml2)
  target_compile_definitions(${tests} PRIVATE ${WHAT_TESTS_READ} ${NOTHING_REAL})
endforeach()
