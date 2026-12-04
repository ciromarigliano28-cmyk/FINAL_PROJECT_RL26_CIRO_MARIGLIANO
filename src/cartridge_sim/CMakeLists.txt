cmake_minimum_required(VERSION 3.8)
project(cartridge_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(urdf REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CartesianState.msg"
  "msg/CartesianServoTarget.msg"
  "msg/CollabCarrierState.msg"
  "msg/CollabArmStatus.msg"
  "srv/SetPayload.srv"
  "srv/MoveCartesian.srv"
  "srv/CartesianStatus.srv"
  "action/ExchangeCartridges.action"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)
ament_python_install_package(cartridge_cycle)
ament_export_dependencies(rosidl_default_runtime)

add_executable(iiwa_effort_hold src/iiwa_effort_hold.cpp)
target_compile_features(iiwa_effort_hold PRIVATE cxx_std_17)
target_include_directories(iiwa_effort_hold PRIVATE include)
rosidl_get_typesupport_target(payload_typesupport ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(iiwa_effort_hold "${payload_typesupport}")
ament_target_dependencies(iiwa_effort_hold rclcpp kdl_parser urdf sensor_msgs geometry_msgs std_msgs std_srvs)
add_executable(check_iiwa_pregrasp src/check_iiwa_pregrasp.cpp)
ament_target_dependencies(check_iiwa_pregrasp kdl_parser urdf)
install(TARGETS iiwa_effort_hold check_iiwa_pregrasp DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY assets config launch urdf worlds DESTINATION share/${PROJECT_NAME})
install(DIRECTORY maps/ DESTINATION share/${PROJECT_NAME}/maps
  FILES_MATCHING PATTERN "*.yaml" PATTERN "*.pgm")
install(FILES scripts/docking_timing.py scripts/navigation_wait.py scripts/descent_profile.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/industrial_cycle.py scripts/station_exchange.py scripts/dock_perception.py scripts/check_dock_pose.py scripts/visual_dock.py scripts/dock_trial.py scripts/measure_extraction.py DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  enable_testing()
  add_executable(payload_gravity_test test/payload_gravity_test.cpp)
  target_include_directories(payload_gravity_test PRIVATE include)
  ament_target_dependencies(payload_gravity_test kdl_parser)
  add_test(NAME payload_gravity COMMAND payload_gravity_test)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME docking_timing COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_docking_timing.py)
  add_test(NAME navigation_wait COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_navigation_wait.py)
  add_test(NAME continuous_descent_profile COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_continuous_descent.py)
endif()
ament_package()
