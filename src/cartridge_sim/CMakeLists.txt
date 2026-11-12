cmake_minimum_required(VERSION 3.8)
project(cartridge_sim)

find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch worlds DESTINATION share/${PROJECT_NAME})
install(FILES maps/workshop_slam.yaml maps/workshop_slam.pgm
  DESTINATION share/${PROJECT_NAME}/maps)
ament_package()
