cmake_minimum_required(VERSION 3.8)
project(rosey_traction)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies (the core library has no ROS dependencies)
set(NODE_DEPENDS
  control_msgs
  geometry_msgs
  rclcpp
  rosey_traction_msgs
  sensor_msgs
)
set(REPLAY_DEPENDS
  ament_index_cpp
  nav_msgs
  rcl_yaml_param_parser
  rcutils
  rosbag2_cpp
)

find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${NODE_DEPENDS} ${REPLAY_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

# The estimator runs every cycle on the Pi; build optimized unless told otherwise.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

## CORE LIBRARY (plain C++17, no ROS dependencies)
add_library(
  rosey_traction_core
  SHARED
  src/terramechanics.cpp
  src/slip_estimator.cpp
  src/slip_table_lookup.cpp
  src/traction_limiter.cpp
  src/traction_core.cpp
  src/slip_table_gen.cpp
)
target_compile_features(rosey_traction_core PUBLIC cxx_std_17)
target_include_directories(rosey_traction_core PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

## RUNNER (the node's input handling and per-tick logic, shared by traction_node and replay_bag)
add_library(rosey_traction_runner SHARED src/traction_runner.cpp)
target_link_libraries(rosey_traction_runner rosey_traction_core)
ament_target_dependencies(rosey_traction_runner ${NODE_DEPENDS})

## BAG REPLAY (offline replay of recorded bags)
add_library(rosey_traction_replay SHARED src/bag_replay.cpp)
target_link_libraries(rosey_traction_replay rosey_traction_runner)
ament_target_dependencies(rosey_traction_replay ${NODE_DEPENDS} ${REPLAY_DEPENDS})

## EXECUTABLES
add_executable(traction_node src/traction_node.cpp)
target_link_libraries(traction_node rosey_traction_runner)
ament_target_dependencies(traction_node ${NODE_DEPENDS})

add_executable(replay_bag src/replay_bag_main.cpp)
target_link_libraries(replay_bag rosey_traction_replay)
ament_target_dependencies(replay_bag ${NODE_DEPENDS} ${REPLAY_DEPENDS})

add_executable(gen_slip_table src/gen_slip_table_main.cpp)
target_link_libraries(gen_slip_table rosey_traction_replay)
ament_target_dependencies(gen_slip_table ${NODE_DEPENDS} ${REPLAY_DEPENDS})

## INSTALL
install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
install(
  TARGETS rosey_traction_core rosey_traction_runner rosey_traction_replay
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  TARGETS traction_node replay_bag gen_slip_table
  DESTINATION lib/${PROJECT_NAME}
)
install(
  PROGRAMS scripts/record_run.sh scripts/analyze_run.py scripts/check_wheel_sharing.py
    scripts/fetch_mobility_data.py scripts/check_mobility_data.py scripts/urdf_mass_props.py
  DESTINATION lib/${PROJECT_NAME}
)
install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

## TESTS (ctest names start with software_: the lab CI workflow, software-tests.yml, runs only those)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  set(TEST_DATA_DIR "${PROJECT_SOURCE_DIR}/test/data")

  ament_add_gtest(software_terramechanics test/test_terramechanics.cpp)
  ament_add_gtest(software_slip_estimator test/test_slip_estimator.cpp)
  ament_add_gtest(software_slip_table test/test_slip_table.cpp)
  ament_add_gtest(software_traction_limiter test/test_traction_limiter.cpp)
  ament_add_gtest(software_traction_core test/test_traction_core.cpp)
  ament_add_gtest(software_traction_replay test/test_traction_replay.cpp)
  foreach(t software_terramechanics software_slip_estimator software_slip_table
      software_traction_limiter software_traction_core software_traction_replay)
    target_link_libraries(${t} rosey_traction_core)
    target_compile_definitions(${t} PRIVATE TEST_DATA_DIR="${TEST_DATA_DIR}")
  endforeach()

  # Generator reproduces slip_table.h; candidate tables in tables/ match the Octave functions.
  ament_add_gtest(software_slip_table_gen test/test_slip_table_gen.cpp)
  target_link_libraries(software_slip_table_gen rosey_traction_core)
  target_compile_definitions(software_slip_table_gen PRIVATE
    INCLUDE_DIR="${PROJECT_SOURCE_DIR}/include" TABLES_DIR="${PROJECT_SOURCE_DIR}/tables")

  # The fitrosey_urdf vehicle preset in traction.yaml must match the FitRosey URDF in rosey_description
  # (mass 0.01 kg, lengths 1 mm). The default preset, rosey1, is documented in traction.yaml.
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME software_urdf_vehicle
    COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/scripts/urdf_mass_props.py
      --urdf ${PROJECT_SOURCE_DIR}/../rosey_description/description/robot/roseybot_description.urdf.xacro
      --check ${PROJECT_SOURCE_DIR}/config/traction.yaml)

  # Writes a bag from the slip-ramp scenario, replays it, compares with software_traction_replay.
  ament_add_gtest(software_replay_bag test/test_replay_bag.cpp TIMEOUT 120)
  target_link_libraries(software_replay_bag rosey_traction_replay)
  ament_target_dependencies(software_replay_bag ${NODE_DEPENDS} ${REPLAY_DEPENDS})
  target_compile_definitions(software_replay_bag PRIVATE
    TRACTION_YAML="${PROJECT_SOURCE_DIR}/config/traction.yaml")

  # Timing check, run by hand: build/rosey_traction/bench_estimator
  add_executable(bench_estimator test/bench_estimator.cpp)
  target_link_libraries(bench_estimator rosey_traction_core)

  # Slip-ramp replay trace for checking and tuning, run by hand: build/rosey_traction/replay_sim
  add_executable(replay_sim test/replay_sim.cpp)
  target_link_libraries(replay_sim rosey_traction_core)
  ament_target_dependencies(replay_sim ${NODE_DEPENDS} ${REPLAY_DEPENDS})
endif()

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_dependencies(${NODE_DEPENDS} ${REPLAY_DEPENDS})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
