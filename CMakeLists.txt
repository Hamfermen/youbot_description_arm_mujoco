cmake_minimum_required(VERSION 3.16)
project(youbot_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY meshes mujoco robots urdf DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
endif()

ament_package()
