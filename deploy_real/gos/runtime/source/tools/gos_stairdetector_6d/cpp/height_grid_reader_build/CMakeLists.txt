cmake_minimum_required(VERSION 3.16)
project(m20_model_height_grid_reader LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(staircase_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

set(M20_CPP_DIR "${CMAKE_CURRENT_LIST_DIR}/..")
set(M20_REPO_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../..")

add_executable(reader_height_grid "${M20_CPP_DIR}/reader_height_grid.cpp")
target_include_directories(reader_height_grid PRIVATE
  "${M20_CPP_DIR}"
  "${M20_REPO_ROOT}/src/M20_sdk_deploy/run_policy"
  "${M20_REPO_ROOT}/src/M20_sdk_deploy/include/utils")
target_link_libraries(reader_height_grid
  rclcpp::rclcpp
  Eigen3::Eigen
  ${staircase_msgs_TARGETS})
target_compile_options(reader_height_grid PRIVATE -Wall -Wextra -Wpedantic)

add_executable(current_support_test "${M20_CPP_DIR}/current_support_test.cpp")
target_include_directories(current_support_test PRIVATE
  "${M20_CPP_DIR}"
  "${M20_REPO_ROOT}/src/M20_sdk_deploy/run_policy"
  "${M20_REPO_ROOT}/src/M20_sdk_deploy/include/utils")
target_link_libraries(current_support_test
  rclcpp::rclcpp
  Eigen3::Eigen
  ${staircase_msgs_TARGETS})
target_compile_options(current_support_test PRIVATE -Wall -Wextra -Wpedantic)

add_executable(model_height_grid_test "${M20_CPP_DIR}/model_height_grid_test.cpp")
target_include_directories(model_height_grid_test PRIVATE
  "${M20_CPP_DIR}"
  "${M20_REPO_ROOT}/src/M20_sdk_deploy/run_policy")
target_compile_options(model_height_grid_test PRIVATE -Wall -Wextra -Wpedantic)

foreach(program sender height_grid_contract_test model_height_grid_replay)
  add_executable(${program} "${M20_CPP_DIR}/${program}.cpp")
  target_include_directories(${program} PRIVATE "${M20_CPP_DIR}"
    "${M20_REPO_ROOT}/src/M20_sdk_deploy/run_policy"
    "${M20_REPO_ROOT}/src/M20_sdk_deploy/include/utils")
  target_link_libraries(${program} Eigen3::Eigen)
endforeach()
target_link_libraries(sender rclcpp::rclcpp ${std_msgs_TARGETS})
set_target_properties(reader_height_grid PROPERTIES OUTPUT_NAME gos6d_reader)
set_target_properties(sender PROPERTIES OUTPUT_NAME gos6d_sender)
install(TARGETS reader_height_grid sender RUNTIME DESTINATION build)
install(FILES policy_profile.json DESTINATION .)
configure_file(policy_profile.json policy_profile.json COPYONLY)
enable_testing()
add_test(NAME height_grid_geometry COMMAND model_height_grid_test)
add_test(NAME height_grid_contract COMMAND height_grid_contract_test)
