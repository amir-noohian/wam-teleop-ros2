cmake_minimum_required(VERSION 3.16)
project(wam_teleop)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
option(WAM_BUILD_HARDWARE "Build the libbarrett-based arm executables" ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Threads REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ArmState.msg" "msg/PolicyState.msg" "msg/PolicyTarget.msg")
rosidl_get_typesupport_target(wam_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)

add_library(wam_ros_transport STATIC src/lib/ros_teleop_link.cpp)
ament_target_dependencies(wam_ros_transport rclcpp)
target_link_libraries(wam_ros_transport "${wam_typesupport}" Threads::Threads)
target_include_directories(wam_ros_transport PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src/lib")

if(WAM_BUILD_HARDWARE)
  find_package(Barrett REQUIRED)
  find_package(Boost REQUIRED COMPONENTS filesystem system thread)
  find_package(gripper CONFIG REQUIRED)
  find_package(yaml-cpp CONFIG REQUIRED)

  add_library(wam_hardware STATIC src/lib/utils.cpp)
  target_include_directories(wam_hardware SYSTEM PUBLIC ${BARRETT_INCLUDE_DIRS})
  target_compile_options(wam_hardware PUBLIC ${BARRETT_DEFINITIONS})
  target_compile_definitions(wam_hardware PUBLIC BOOST_BIND_GLOBAL_PLACEHOLDERS)
  target_link_directories(wam_hardware PUBLIC ${BARRETT_LIBRARY_DIRS})
  target_link_libraries(wam_hardware PUBLIC wam_ros_transport ${BARRETT_LIBRARIES}
    Boost::filesystem Boost::system Boost::thread yaml-cpp)

  add_executable(leader src/leader.cpp src/lib/gripper_joystick.cpp)
  target_link_libraries(leader PRIVATE wam_hardware)
  add_executable(follower src/follower.cpp src/lib/follower_gripper.cpp)
  target_link_libraries(follower PRIVATE wam_hardware gripper::gripper)
  install(TARGETS leader follower RUNTIME DESTINATION lib/${PROJECT_NAME})

  include(CTest)
  if(BUILD_TESTING)
    add_executable(teleop_loop_test test/teleop_loop.cpp
      src/lib/gripper_joystick.cpp src/lib/follower_gripper.cpp)
    target_link_libraries(teleop_loop_test PRIVATE wam_hardware gripper::gripper)
    add_test(NAME teleop_loop COMMAND teleop_loop_test)
    add_test(NAME teleop_loop_split COMMAND teleop_loop_test --ros-args -p split_transport:=true)
    add_test(NAME follower_policy COMMAND teleop_loop_test --ros-args -p policy_mode:=true)
    set_tests_properties(teleop_loop teleop_loop_split follower_policy PROPERTIES TIMEOUT 15)
    set_tests_properties(teleop_loop PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=71")
    set_tests_properties(teleop_loop_split PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=72")
    set_tests_properties(follower_policy PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=73")
  endif()
endif()

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY scripts DESTINATION share/${PROJECT_NAME} USE_SOURCE_PERMISSIONS)
install(PROGRAMS scripts/measure_latency.py DESTINATION lib/${PROJECT_NAME} RENAME measure_latency)
install(PROGRAMS scripts/record_episode.py DESTINATION lib/${PROJECT_NAME} RENAME record_episode)
install(FILES scripts/record_joystick.py DESTINATION lib/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)
ament_package()
