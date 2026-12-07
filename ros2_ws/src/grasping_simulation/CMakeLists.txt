cmake_minimum_required(VERSION 3.22)
project(grasping_simulation NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY config launch mjcf urdf DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_world_model test/test_world_model.py TIMEOUT 120)
  ament_add_pytest_test(test_third_party_models test/test_third_party_models.py)
  ament_add_pytest_test(test_franka_hand_model test/test_franka_hand_model.py TIMEOUT 120)
  ament_add_pytest_test(test_franka_hand_description test/test_franka_hand_description.py TIMEOUT 120)
  ament_add_pytest_test(test_robotiq_model test/test_robotiq_model.py TIMEOUT 120)
  ament_add_pytest_test(test_robotiq_description test/test_robotiq_description.py TIMEOUT 120)
  ament_add_pytest_test(test_grasp_objects test/test_grasp_objects.py TIMEOUT 120)
  ament_add_pytest_test(test_franka_object_contact test/test_franka_object_contact.py TIMEOUT 120)
  ament_add_pytest_test(test_headless test/test_headless.py TIMEOUT 120 ENV MUJOCO_GL=egl)

  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_ros2_control_backend.py TIMEOUT 180)
  add_launch_test(test/test_simulation_lifecycle.py TIMEOUT 240)
  add_launch_test(test/test_franka_hand_ros.py TIMEOUT 240)
  add_launch_test(test/test_franka_command_response.py TIMEOUT 300)
  add_launch_test(test/test_franka_feedback.py TIMEOUT 240)
  add_launch_test(test/test_franka_object_contact_ros.py TIMEOUT 240)
  add_launch_test(test/test_robotiq_ros.py TIMEOUT 240)
  add_launch_test(test/test_robotiq_command_response.py TIMEOUT 300)
  add_launch_test(test/test_robotiq_feedback.py TIMEOUT 240)
  ament_add_pytest_test(test_launch_failures test/test_launch_failures.py TIMEOUT 180)
endif()

ament_package()
