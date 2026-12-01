cmake_minimum_required(VERSION 3.10)

project(m20_sdk_deploy)

# 设置C++标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 默认构建类型
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
# 警告忽略和编译选项
add_definitions(-w)
add_compile_options(-fPIC)

# 配置选项
set(BUILD_PLATFORM "x86" CACHE STRING "Target platform (x86 or arm)")
option(BUILD_LEGACY_V11_BRIDGES "Build legacy NX lidar/heightmap 6D producers" ON)
option(BUILD_CONTROL_STACK "Build rl_deploy and policy smoke test" ON)
option(BUILD_REALSENSE_DEPTH_SOURCE "Build in-process librealsense2 depth support" OFF)
option(M20_GOS_ONLY_CONTROL "Restrict rl_deploy to GOS packets and direct AOS IMU" OFF)
if(M20_GOS_ONLY_CONTROL AND (BUILD_LEGACY_V11_BRIDGES OR BUILD_REALSENSE_DEPTH_SOURCE))
  message(FATAL_ERROR "GOS-only control requires legacy bridges and RealSense disabled")
endif()

if(BUILD_REALSENSE_DEPTH_SOURCE AND NOT BUILD_CONTROL_STACK)
  message(FATAL_ERROR "BUILD_REALSENSE_DEPTH_SOURCE requires BUILD_CONTROL_STACK=ON")
endif()

if(BUILD_PLATFORM STREQUAL "arm")
  set(CMAKE_C_COMPILER "aarch64-linux-gnu-gcc")
  set(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++") 
endif()

# 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

if(BUILD_CONTROL_STACK)
  find_package(drdds REQUIRED)
  if(BUILD_REALSENSE_DEPTH_SOURCE)
    find_package(realsense2 REQUIRED)
  endif()
endif()

set(THIRD_PARTY ${CMAKE_CURRENT_SOURCE_DIR}/third_party)

add_executable(v11_riser_extractor_test scripts/v11_riser_extractor_test.cpp)
add_executable(v11_observation_source_test scripts/v11_observation_source_test.cpp)
add_executable(staircase_packet_test scripts/staircase_packet_test.cpp)
add_executable(v11_observation_store_test scripts/v11_observation_store_test.cpp)
add_executable(policy_alignment_trace_test scripts/policy_alignment_trace_test.cpp)
target_include_directories(policy_alignment_trace_test PRIVATE run_policy include/utils)
target_link_libraries(policy_alignment_trace_test -lpthread)
target_include_directories(v11_observation_store_test PRIVATE run_policy include/utils)
target_link_libraries(v11_observation_store_test -lpthread)
add_executable(staircase_observation_probe scripts/staircase_observation_probe.cpp)
add_executable(staircase_preflight_health_test scripts/staircase_preflight_health_test.cpp)
target_include_directories(staircase_preflight_health_test PRIVATE run_policy include/utils)
target_link_libraries(staircase_preflight_health_test -lpthread)
target_include_directories(staircase_packet_test PRIVATE run_policy include/utils)
target_include_directories(staircase_observation_probe PRIVATE run_policy include/utils)
ament_target_dependencies(staircase_observation_probe rclcpp std_msgs)
target_include_directories(v11_riser_extractor_test PRIVATE run_policy)
if(BUILD_LEGACY_V11_BRIDGES)
  add_executable(real_v11_lidar_observation_bridge_cpp scripts/real_v11_lidar_observation_bridge.cpp)
  add_executable(real_v11_heightmap_observation_bridge_cpp scripts/real_v11_heightmap_observation_bridge.cpp)
  target_include_directories(real_v11_lidar_observation_bridge_cpp PRIVATE run_policy)
  target_include_directories(real_v11_heightmap_observation_bridge_cpp PRIVATE run_policy)
  set(LEGACY_V11_TARGETS real_v11_lidar_observation_bridge_cpp real_v11_heightmap_observation_bridge_cpp)
endif()

if(BUILD_CONTROL_STACK)
  include_directories(
    include/types
    include/utils
    interface/robot
    interface/user_command
    interface/network
    state_machine
    run_policy
    ${THIRD_PARTY}/eigen/
    ${THIRD_PARTY}/gamepad/include
    ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/include
  )

  # 子目录
  add_subdirectory(interface)

  # 运行时路径设置
  set(CMAKE_EXE_LINKER_FLAGS "-Wl,--disable-new-dtags")
  set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
  set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
  set(CMAKE_INSTALL_RPATH
    ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/
    ../lib/onnxruntime/
  )

  file(GLOB_RECURSE STATE_MACHINE_SRC "state_machine/*.c*")
  add_executable(rl_deploy main.cpp ${STATE_MACHINE_SRC})
  if(M20_GOS_ONLY_CONTROL)
    target_compile_definitions(rl_deploy PRIVATE M20_GOS_ONLY_CONTROL=1)
  endif()
  add_executable(policy_smoke_test scripts/policy_smoke_test.cpp)
  add_executable(flat_reach_math_test scripts/flat_reach_math_test.cpp)
  add_executable(flat_reach_runner_test scripts/flat_reach_runner_test.cpp)
  target_compile_definitions(flat_reach_runner_test PRIVATE M20_FSM_NO_MOTOR_TEST=1)
  target_link_libraries(flat_reach_runner_test onnxruntime -lpthread -ldl)
  add_executable(native_contract_replay scripts/native_contract_replay.cpp)
  target_link_libraries(native_contract_replay onnxruntime -lpthread -ldl)
  add_executable(trained_target_limits_test scripts/trained_target_limits_test.cpp)
  target_compile_definitions(trained_target_limits_test PRIVATE M20_FSM_NO_MOTOR_TEST=1)
  target_link_libraries(trained_target_limits_test onnxruntime -lpthread -ldl)

  add_executable(staircase_policy_replay scripts/staircase_policy_replay.cpp)
  add_executable(policy_alignment_fixture scripts/policy_alignment_fixture.cpp)
  target_link_libraries(policy_alignment_fixture onnxruntime -lpthread -ldl)
  add_executable(policy_alignment_check scripts/policy_alignment_check.cpp)
  target_compile_definitions(policy_alignment_check PRIVATE M20_ALIGNMENT_ORT=1)
  target_link_libraries(policy_alignment_check onnxruntime -lpthread -ldl)
  # This target compiles hardware/UDP factories out of the actual Qw FSM.
  add_executable(staircase_fsm_no_motor_test scripts/staircase_fsm_no_motor_test.cpp ${STATE_MACHINE_SRC})
  target_compile_definitions(staircase_fsm_no_motor_test PRIVATE M20_FSM_NO_MOTOR_TEST=1)
  ament_target_dependencies(staircase_fsm_no_motor_test rclcpp)
  target_link_libraries(staircase_fsm_no_motor_test onnxruntime -lpthread -lm -lrt -ldl -lstdc++)
  add_executable(policy_bundle_fixture scripts/policy_bundle_fixture.cpp)
  target_compile_definitions(policy_bundle_fixture PRIVATE M20_FSM_NO_MOTOR_TEST=1)
  target_link_libraries(policy_bundle_fixture onnxruntime -lpthread -ldl)
  add_executable(policy_alignment_bundle_fixture scripts/policy_alignment_bundle_fixture.cpp)
  target_compile_definitions(policy_alignment_bundle_fixture PRIVATE M20_FSM_NO_MOTOR_TEST=1)
  target_link_libraries(policy_alignment_bundle_fixture onnxruntime -lpthread -ldl)
  add_executable(policy_alignment_bundle_checker_test scripts/policy_alignment_bundle_checker_test.cpp)
  target_link_libraries(policy_alignment_bundle_checker_test -lpthread)
  add_executable(policy_bundle_worker_test scripts/policy_bundle_worker_test.cpp ${STATE_MACHINE_SRC})
  target_compile_definitions(policy_bundle_worker_test PRIVATE M20_FSM_NO_MOTOR_TEST=1)
  ament_target_dependencies(policy_bundle_worker_test rclcpp)
  target_link_libraries(policy_bundle_worker_test onnxruntime -lpthread -ldl)
  add_executable(gamepad_parse_test scripts/gamepad_parse_test.cpp)
  add_executable(gamepad_packet_tap_test scripts/gamepad_packet_tap_test.cpp)
  add_executable(stand_motion_guard_test scripts/stand_motion_guard_test.cpp)
  target_link_libraries(gamepad_parse_test -lpthread)
  add_executable(robot_state_source_test scripts/robot_state_source_test.cpp)

  if(BUILD_REALSENSE_DEPTH_SOURCE)
    target_compile_definitions(rl_deploy PRIVATE M20_HAS_REALSENSE2=1)
    target_compile_definitions(policy_smoke_test PRIVATE M20_HAS_REALSENSE2=1)
    add_executable(realsense_depth_source_test scripts/realsense_depth_source_test.cpp)
    target_compile_definitions(realsense_depth_source_test PRIVATE M20_HAS_REALSENSE2=1)
    target_include_directories(realsense_depth_source_test PRIVATE run_policy)

    if(TARGET realsense2::realsense2)
      set(M20_REALSENSE_TARGET realsense2::realsense2)
    elseif(TARGET realsense2)
      set(M20_REALSENSE_TARGET realsense2)
    else()
      set(M20_REALSENSE_TARGET ${realsense2_LIBRARY})
      target_include_directories(rl_deploy PRIVATE ${realsense2_INCLUDE_DIR})
      target_include_directories(policy_smoke_test PRIVATE ${realsense2_INCLUDE_DIR})
      target_include_directories(realsense_depth_source_test PRIVATE ${realsense2_INCLUDE_DIR})
    endif()
    target_link_libraries(rl_deploy ${M20_REALSENSE_TARGET})
    target_link_libraries(policy_smoke_test ${M20_REALSENSE_TARGET})
    target_link_libraries(realsense_depth_source_test ${M20_REALSENSE_TARGET} -lpthread)
  endif()

  add_library(onnxruntime SHARED IMPORTED)
  set_target_properties(onnxruntime PROPERTIES IMPORTED_LOCATION "${THIRD_PARTY}/onnxruntime//${BUILD_PLATFORM}/lib/libonnxruntime.so")

  ament_target_dependencies(rl_deploy
    rclcpp
    drdds
    std_msgs
    sensor_msgs
  )

  ament_target_dependencies(robot_state_source_test
    rclcpp
    drdds
    sensor_msgs
  )


  target_link_libraries(rl_deploy
    interface
    onnxruntime
    -lpthread
    -lm
    -lrt
    -ldl
    -lstdc++
  )

  target_link_libraries(staircase_policy_replay onnxruntime -lpthread -lm -lrt -ldl -lstdc++)

  target_link_libraries(policy_smoke_test
    onnxruntime
    -lpthread
    -lm
    -lrt
    -ldl
    -lstdc++
  )

  install(TARGETS rl_deploy policy_alignment_bundle_fixture policy_alignment_bundle_checker_test policy_bundle_fixture policy_bundle_worker_test policy_alignment_fixture policy_alignment_check policy_alignment_trace_test policy_smoke_test staircase_policy_replay gamepad_parse_test gamepad_packet_tap_test stand_motion_guard_test robot_state_source_test
    DESTINATION lib/${PROJECT_NAME}
  )
  if(BUILD_REALSENSE_DEPTH_SOURCE)
    install(TARGETS realsense_depth_source_test
      DESTINATION lib/${PROJECT_NAME}
    )
  endif()
endif()



ament_target_dependencies(v11_observation_source_test
  rclcpp
  std_msgs
)

if(BUILD_LEGACY_V11_BRIDGES)
  ament_target_dependencies(real_v11_lidar_observation_bridge_cpp rclcpp sensor_msgs std_msgs)
  ament_target_dependencies(real_v11_heightmap_observation_bridge_cpp rclcpp sensor_msgs std_msgs)
endif()


install(TARGETS v11_riser_extractor_test v11_observation_source_test
                staircase_packet_test v11_observation_store_test staircase_observation_probe staircase_preflight_health_test
                ${LEGACY_V11_TARGETS}
  DESTINATION lib/${PROJECT_NAME}
)


ament_package()

add_custom_target(native120_bundle DEPENDS rl_deploy policy_smoke_test native_contract_replay flat_reach_math_test flat_reach_runner_test gamepad_parse_test policy_bundle_fixture policy_bundle_worker_test policy_alignment_bundle_fixture policy_alignment_check staircase_observation_probe staircase_fsm_no_motor_test v11_observation_store_test staircase_packet_test)

add_executable(perception_grace_test scripts/perception_grace_test.cpp)
add_executable(perception_grace_worker_test scripts/perception_grace_worker_test.cpp ${STATE_MACHINE_SRC})
target_compile_definitions(perception_grace_worker_test PRIVATE M20_FSM_NO_MOTOR_TEST=1)
ament_target_dependencies(perception_grace_worker_test rclcpp drdds std_msgs sensor_msgs)
target_link_libraries(perception_grace_worker_test onnxruntime -lpthread -ldl)
add_executable(perception_grace_incident_replay scripts/perception_grace_incident_replay.cpp)
add_custom_target(roi_grace2_bundle DEPENDS native120_bundle perception_grace_test perception_grace_worker_test perception_grace_incident_replay)

# Additional no-motor regressions carried with the organized deployment tree.
add_executable(r1_epoch_time_test "${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/r1_epoch_time_test.cpp" ${STATE_MACHINE_SRC})
target_compile_definitions(r1_epoch_time_test PRIVATE M20_FSM_NO_MOTOR_TEST=1)
ament_target_dependencies(r1_epoch_time_test rclcpp drdds std_msgs sensor_msgs)
target_link_libraries(r1_epoch_time_test onnxruntime -lpthread -ldl)
add_executable(grace_flat_scan_test "${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/grace_flat_scan_test.cpp")
add_custom_target(deployment_bundle DEPENDS roi_grace2_bundle r1_epoch_time_test grace_flat_scan_test gamepad_packet_tap_test)
