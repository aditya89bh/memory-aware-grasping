cmake_minimum_required(VERSION 3.22)
project(grasping_simulation NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY mjcf DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_world_model test/test_world_model.py TIMEOUT 120)
  ament_add_pytest_test(test_headless test/test_headless.py TIMEOUT 120 ENV MUJOCO_GL=egl)
endif()

ament_package()
