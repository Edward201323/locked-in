# Only the physics and its tests, for a computer that is not a Mac. The Mac's own build is simulator/CMakeLists.txt.
#   cmake -S windows-check -B windows-check/build -G Ninja -DCMAKE_CXX_COMPILER=clang++ -DTINYXML2=folder -DSO101_PYTHON=python.exe
cmake_minimum_required(VERSION 3.16)
project(so101_physics_check CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

get_filename_component(SIMULATOR "${CMAKE_CURRENT_SOURCE_DIR}/../simulator" ABSOLUTE)
get_filename_component(STREAMER "${CMAKE_CURRENT_SOURCE_DIR}/../streamer" ABSOLUTE)
set(TINYXML2 "" CACHE PATH "The folder with tinyxml2.cpp and tinyxml2.h")
set(SO101_PYTHON "python" CACHE FILEPATH "The Python that the arm's tests start")

add_library(tinyxml2 STATIC "${TINYXML2}/tinyxml2.cpp")
target_include_directories(tinyxml2 PUBLIC "${TINYXML2}")

# The same flags as on the Mac.
file(GLOB PHYSICS_SOURCES CONFIGURE_DEPENDS "${SIMULATOR}/src/physics/*.cpp")
add_library(physics STATIC ${PHYSICS_SOURCES})
target_include_directories(physics PUBLIC "${SIMULATOR}/src")
target_compile_options(physics PRIVATE -Wall -Wextra -ffp-contract=off)

file(GLOB NORMALS_PARTS CONFIGURE_DEPENDS "${SIMULATOR}/src/normals/*.cpp")
add_library(arm STATIC
  ${SIMULATOR}/src/app/arm_model.cpp
  ${SIMULATOR}/src/app/led_arm.cpp
  ${SIMULATOR}/src/app/part_touches.cpp
  ${SIMULATOR}/src/arm_body.cpp
  ${SIMULATOR}/src/jointmap.cpp
  ${SIMULATOR}/src/kinematics.cpp
  ${SIMULATOR}/src/normals.cpp
  ${NORMALS_PARTS}
  no_normal_store.cpp
  ${SIMULATOR}/src/stl.cpp
  ${SIMULATOR}/src/urdf.cpp)
target_link_libraries(arm PUBLIC physics tinyxml2)

add_executable(physics_tests
  ${SIMULATOR}/tests/physics_tests.cpp
  ${SIMULATOR}/tests/arm_tests.cpp
  ${SIMULATOR}/tests/control_tests.cpp
  ${SIMULATOR}/tests/hinge_friction_tests.cpp
  ${SIMULATOR}/tests/hinge_tests.cpp
  ${SIMULATOR}/tests/hollow_tests.cpp
  ${SIMULATOR}/tests/loose_tests.cpp
  ${SIMULATOR}/tests/nearest_tests.cpp
  ${SIMULATOR}/tests/odd_start_tests.cpp
  ${SIMULATOR}/tests/opening_tests.cpp
  ${SIMULATOR}/tests/power_supply_tests.cpp
  ${SIMULATOR}/tests/real_grip_tests.cpp
  ${SIMULATOR}/tests/real_run_tests.cpp)
target_link_libraries(physics_tests PRIVATE arm)
target_link_options(physics_tests PRIVATE -static)
target_compile_options(physics_tests PRIVATE -include "${CMAKE_CURRENT_SOURCE_DIR}/windows_popen.h")
target_compile_definitions(physics_tests PRIVATE
  TEST_URDF="${SIMULATOR}/model/so101_new_calib.urdf"
  TEST_JOINT_MAP="${SIMULATOR}/joint_map.txt"
  TEST_DEMO="${STREAMER}/recordings/demo.txt"
  TEST_REAL_SAG="${SIMULATOR}/tests/real_sag.txt"
  TEST_REAL_RUNS="${SIMULATOR}/tests/real_runs.txt"
  TEST_ARM_TORQUES="${SIMULATOR}/tests/arm_torques.py"
  TEST_ARM_TIPPING="${SIMULATOR}/tests/arm_tipping.py"
  TEST_ARM_WEIGHTS="${SIMULATOR}/tests/arm_weights.py"
  TEST_DRAWER_TIPPING="${SIMULATOR}/tests/drawer_tipping.py"
  TEST_PYTHON="${SO101_PYTHON}")

add_executable(heaps heaps.cpp)
target_link_libraries(heaps PRIVATE physics)
target_link_options(heaps PRIVATE -static)
target_compile_options(heaps PRIVATE -Wall -Wextra)

add_executable(scenes scenes.cpp)
target_link_libraries(scenes PRIVATE arm)
target_link_options(scenes PRIVATE -static)
target_compile_options(scenes PRIVATE -Wall -Wextra)
target_compile_definitions(scenes PRIVATE
  TEST_URDF="${SIMULATOR}/model/so101_new_calib.urdf"
  TEST_JOINT_MAP="${SIMULATOR}/joint_map.txt")

add_executable(odd_starts odd_starts.cpp)
target_link_libraries(odd_starts PRIVATE arm)
target_link_options(odd_starts PRIVATE -static)
target_compile_options(odd_starts PRIVATE -Wall -Wextra)
target_compile_definitions(odd_starts PRIVATE
  TEST_URDF="${SIMULATOR}/model/so101_new_calib.urdf"
  TEST_JOINT_MAP="${SIMULATOR}/joint_map.txt")
