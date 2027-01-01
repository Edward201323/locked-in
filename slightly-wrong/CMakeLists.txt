cmake_minimum_required(VERSION 3.16)
project(so101_slightly_wrong CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

get_filename_component(SIMULATOR "${CMAKE_CURRENT_SOURCE_DIR}/../simulator" ABSOLUTE)
set(TINYXML2 "" CACHE PATH "The folder with tinyxml2.cpp and tinyxml2.h, if it is not installed")

if(TINYXML2)
  add_library(xml STATIC "${TINYXML2}/tinyxml2.cpp")
  target_include_directories(xml PUBLIC "${TINYXML2}")
else()
  find_package(tinyxml2 REQUIRED)
  add_library(xml INTERFACE)
  target_link_libraries(xml INTERFACE tinyxml2::tinyxml2)
endif()

set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${SIMULATOR}/CMakeLists.txt")
file(READ "${SIMULATOR}/CMakeLists.txt" lists)
string(REGEX MATCH "add_executable\\(simulator_tests\n[^)]*\\)" tests "${lists}")
string(REGEX MATCHALL "src/[a-z0-9_/]+\\.cpp" SCENE_SOURCES "${tests}")
if(NOT SCENE_SOURCES)
  message(FATAL_ERROR "simulator/CMakeLists.txt no longer lists the sources of simulator_tests as this file expects.")
endif()
# Without these two the program can neither start a script that moves the real arm nor listen to one.
list(REMOVE_ITEM SCENE_SOURCES src/process.cpp src/udp.cpp)
list(TRANSFORM SCENE_SOURCES PREPEND "${SIMULATOR}/")
file(GLOB MORE_SOURCES CONFIGURE_DEPENDS "${SIMULATOR}/src/normals/*.cpp" "${SIMULATOR}/src/physics/*.cpp"
  "${SIMULATOR}/src/pathtracer/tree.cpp" "${SIMULATOR}/src/pathtracer/world.cpp" "${SIMULATOR}/src/styles/studio/geometry.cpp")
add_library(scene STATIC ${SCENE_SOURCES} ${MORE_SOURCES} no_real_arm.cpp)
target_include_directories(scene PUBLIC stand_ins "${SIMULATOR}/src" "${SIMULATOR}/tests")
target_link_libraries(scene PUBLIC xml)
target_compile_options(scene PUBLIC -ffp-contract=off)
target_compile_definitions(scene PUBLIC
  DEFAULT_URDF="" DEFAULT_JOINT_MAP="" DEFAULT_CALIBRATION="" DEFAULT_FONT="" DEFAULT_NORMALS="" DEFAULT_ROOM_PHOTO=""
  DEFAULT_WORLDS="" DEFAULT_WRIST_CAMERAS="" DEFAULT_PYTHON_DIR=""
  DEFAULT_STREAMER_DIR="/nowhere"
  TEST_URDF="${SIMULATOR}/model/so101_new_calib.urdf"
  TEST_JOINT_MAP="${SIMULATOR}/joint_map.txt"
  TEST_CALIBRATION="${SIMULATOR}/../streamer/reference_calibration.txt"
  TEST_DEFAULT_WORLDS="${SIMULATOR}/default_worlds"
  TEST_NORMALS="" NORMALS_CODE="")
if(WIN32)
  target_include_directories(scene BEFORE PUBLIC windows)
  target_compile_options(scene PUBLIC -include "${CMAKE_CURRENT_SOURCE_DIR}/windows/forced.h" -D_USE_MATH_DEFINES)
endif()

add_executable(slightly_wrong main.cpp check.cpp errors.cpp judge.cpp measure.cpp moves.cpp trial.cpp)
target_link_libraries(slightly_wrong PRIVATE scene)
target_compile_options(slightly_wrong PRIVATE -Wall -Wextra)
if(WIN32)
  target_link_options(slightly_wrong PRIVATE -static)
endif()
