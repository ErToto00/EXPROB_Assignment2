cmake_minimum_required(VERSION 3.8)
project(treasure_hunt_planning)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(plansys2_msgs REQUIRED)
find_package(plansys2_pddl_parser REQUIRED)
find_package(plansys2_domain_expert REQUIRED)
find_package(plansys2_problem_expert REQUIRED)
find_package(plansys2_planner REQUIRED)
find_package(plansys2_executor REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(treasure_hunt_interfaces REQUIRED)
find_package(treasure_hunt_planning_interfaces REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(move_to_action src/move_to_action.cpp)
ament_target_dependencies(move_to_action
  rclcpp rclcpp_action plansys2_executor geometry_msgs nav2_msgs ament_index_cpp lifecycle_msgs)
target_link_libraries(move_to_action yaml-cpp::yaml-cpp)

add_executable(search_marker_action src/search_marker_action.cpp)
ament_target_dependencies(search_marker_action
  rclcpp plansys2_executor geometry_msgs nav_msgs sensor_msgs
  treasure_hunt_interfaces treasure_hunt_planning_interfaces)

add_executable(read_clue_action src/read_clue_action.cpp)
ament_target_dependencies(read_clue_action
  rclcpp plansys2_executor plansys2_problem_expert plansys2_msgs
  treasure_hunt_interfaces treasure_hunt_planning_interfaces)

add_executable(pick_key_action src/pick_key_action.cpp)
ament_target_dependencies(pick_key_action
  rclcpp plansys2_executor treasure_hunt_interfaces treasure_hunt_planning_interfaces)

add_executable(claim_treasure_action src/claim_treasure_action.cpp)
ament_target_dependencies(claim_treasure_action
  rclcpp plansys2_executor treasure_hunt_interfaces treasure_hunt_planning_interfaces)

add_executable(mission_controller src/mission_controller.cpp)
ament_target_dependencies(mission_controller
  rclcpp plansys2_msgs plansys2_pddl_parser plansys2_domain_expert
  plansys2_problem_expert plansys2_planner plansys2_executor
  geometry_msgs ament_index_cpp)
target_link_libraries(mission_controller yaml-cpp::yaml-cpp)

install(TARGETS
  move_to_action
  search_marker_action
  read_clue_action
  pick_key_action
  claim_treasure_action
  mission_controller
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/aruco_detector.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  pddl
  config
  maps
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
