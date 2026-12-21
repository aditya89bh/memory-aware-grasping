cmake_minimum_required(VERSION 3.22)
project(grasping_simulation NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY config launch mjcf urdf DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/bench_laser_sensor_model DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_world_model test/test_world_model.py TIMEOUT 120)
  ament_add_pytest_test(test_third_party_models test/test_third_party_models.py)
  ament_add_pytest_test(test_evaluation_records test/test_evaluation_records.py)
  ament_add_pytest_test(test_franka_hand_model test/test_franka_hand_model.py TIMEOUT 120)
  ament_add_pytest_test(test_franka_hand_description test/test_franka_hand_description.py TIMEOUT 120)
  ament_add_pytest_test(test_robotiq_model test/test_robotiq_model.py TIMEOUT 120)
  ament_add_pytest_test(test_robotiq_description test/test_robotiq_description.py TIMEOUT 120)
  ament_add_pytest_test(test_grasp_objects test/test_grasp_objects.py TIMEOUT 120)
  ament_add_pytest_test(test_instrumented_sensing test/test_instrumented_sensing.py TIMEOUT 120)
  ament_add_pytest_test(test_experimental_adjust test/test_experimental_adjust.py)
  ament_add_pytest_test(test_object_library test/test_object_library.py TIMEOUT 300)
  ament_add_pytest_test(test_experimental_scenarios test/test_experimental_scenarios.py)
  ament_add_pytest_test(test_franka_object_contact test/test_franka_object_contact.py TIMEOUT 120)
  ament_add_pytest_test(test_robotiq_object_contact test/test_robotiq_object_contact.py TIMEOUT 120)
  ament_add_pytest_test(test_force_models test/test_force_models.py TIMEOUT 180)
  ament_add_pytest_test(test_speed_response test/test_speed_response.py TIMEOUT 180)
  ament_add_pytest_test(test_effort_response test/test_effort_response.py TIMEOUT 180)
  ament_add_pytest_test(test_parameter_response test/test_parameter_response.py TIMEOUT 180)
  ament_add_pytest_test(test_franka_parameter_response test/test_franka_parameter_response.py TIMEOUT 300)
  ament_add_pytest_test(test_robotiq_parameter_response test/test_robotiq_parameter_response.py TIMEOUT 300)
  ament_add_pytest_test(test_conventional_tuning test/test_conventional_tuning.py TIMEOUT 180)
  ament_add_pytest_test(test_observations test/test_observations.py)
  ament_add_pytest_test(test_regression test/test_regression.py TIMEOUT 180)
  ament_add_pytest_test(test_regression_force_pid test/test_regression_force_pid.py TIMEOUT 180)
  ament_add_pytest_test(test_demo test/test_demo.py TIMEOUT 180 ENV MUJOCO_GL=egl)
  ament_add_pytest_test(test_parameter_demo test/test_parameter_demo.py TIMEOUT 300 ENV MUJOCO_GL=egl)
  ament_add_pytest_test(test_headless test/test_headless.py TIMEOUT 120 ENV MUJOCO_GL=egl)
  ament_add_pytest_test(test_retention_sensors test/test_retention_sensors.py TIMEOUT 120)
  ament_add_pytest_test(test_closing_axis_sensors test/test_closing_axis_sensors.py TIMEOUT 120)
  ament_add_pytest_test(test_load_torque test/test_load_torque.py)

  # Tests that start a simulation run on their own ROS domain (picked by
  # domain_coordinator, unless ROS_DOMAIN_ID is set), so they cannot talk to
  # each other or to other ROS 2 processes on the same host.
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  set(isolated_runner "${ament_cmake_ros_DIR}/run_test_isolated.py")

  # add_launch_test with the isolated runner (add_launch_test has no RUNNER).
  function(add_isolated_launch_test filename)
    cmake_parse_arguments(arg "" "TIMEOUT" "" ${ARGN})
    get_filename_component(name "${filename}" NAME_WE)
    set(result "${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/${name}.xunit.xml")
    ament_add_test("${name}"
      COMMAND "${PYTHON_EXECUTABLE}" -m launch_testing.launch_test
        "${CMAKE_CURRENT_SOURCE_DIR}/${filename}"
        "--junit-xml=${result}" "--package-name=${PROJECT_NAME}"
      RUNNER "${isolated_runner}"
      OUTPUT_FILE "${CMAKE_BINARY_DIR}/launch_test/${name}.txt"
      RESULT_FILE "${result}"
      TIMEOUT "${arg_TIMEOUT}")
    set_tests_properties("${name}" PROPERTIES LABELS launch_test)
  endfunction()

  add_isolated_launch_test(test/test_ros2_control_backend.py TIMEOUT 180)
  add_isolated_launch_test(test/test_simulation_lifecycle.py TIMEOUT 240)
  add_isolated_launch_test(test/test_franka_hand_ros.py TIMEOUT 240)
  add_isolated_launch_test(test/test_franka_command_response.py TIMEOUT 300)
  add_isolated_launch_test(test/test_franka_feedback.py TIMEOUT 240)
  add_isolated_launch_test(test/test_franka_object_contact_ros.py TIMEOUT 240)
  add_isolated_launch_test(test/test_robotiq_ros.py TIMEOUT 240)
  add_isolated_launch_test(test/test_robotiq_command_response.py TIMEOUT 300)
  add_isolated_launch_test(test/test_robotiq_feedback.py TIMEOUT 240)
  add_isolated_launch_test(test/test_robotiq_object_contact_ros.py TIMEOUT 240)
  add_isolated_launch_test(test/test_evaluator_ground_truth.py TIMEOUT 300)
  add_isolated_launch_test(test/test_evaluator_tools.py TIMEOUT 300)
  add_isolated_launch_test(test/test_segmented_load.py TIMEOUT 300)
  add_isolated_launch_test(test/test_multi_gripper_integration.py TIMEOUT 400)
  ament_add_pytest_test(test_launch_failures test/test_launch_failures.py
    TIMEOUT 180 RUNNER "${isolated_runner}")
endif()

ament_package()
