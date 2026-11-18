cmake_minimum_required(VERSION 3.8)
project(cartridge_sim)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(urdf REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(iiwa_effort_hold src/iiwa_effort_hold.cpp)
target_compile_features(iiwa_effort_hold PRIVATE cxx_std_17)
ament_target_dependencies(iiwa_effort_hold rclcpp kdl_parser urdf sensor_msgs geometry_msgs std_msgs std_srvs)
add_executable(check_iiwa_pregrasp src/check_iiwa_pregrasp.cpp)
ament_target_dependencies(check_iiwa_pregrasp kdl_parser urdf)
install(TARGETS iiwa_effort_hold check_iiwa_pregrasp DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch urdf worlds DESTINATION share/${PROJECT_NAME})
install(FILES maps/workshop_slam.yaml maps/workshop_slam.pgm
  DESTINATION share/${PROJECT_NAME}/maps)
install(PROGRAMS scripts/dock_perception.py scripts/check_dock_pose.py scripts/visual_dock.py scripts/dock_trial.py scripts/measure_extraction.py DESTINATION lib/${PROJECT_NAME})
ament_package()
