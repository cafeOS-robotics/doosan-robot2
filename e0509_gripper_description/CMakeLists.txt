cmake_minimum_required(VERSION 3.10.2)
project(e0509_gripper_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf launch meshes rviz DESTINATION share/${PROJECT_NAME})

ament_package()
