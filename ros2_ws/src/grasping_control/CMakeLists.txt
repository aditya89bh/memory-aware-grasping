cmake_minimum_required(VERSION 3.22)
project(grasping_control NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/gripper_command_gateway DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_validation test/test_validation.py)
  ament_add_pytest_test(test_limits test/test_limits.py)
  ament_add_pytest_test(test_capabilities test/test_capabilities.py)
  ament_add_pytest_test(test_capability_profiles test/test_capability_profiles.py)
  ament_add_pytest_test(test_capability_discovery test/test_capability_discovery.py)
  ament_add_pytest_test(test_units test/test_units.py)
  ament_add_pytest_test(test_franka_adapter test/test_franka_adapter.py)
  ament_add_pytest_test(test_robotiq_adapter test/test_robotiq_adapter.py)
  ament_add_pytest_test(test_robotiq_calibration test/test_robotiq_calibration.py TIMEOUT 300)
  ament_add_pytest_test(test_adapter_command_limits test/test_adapter_command_limits.py)
  ament_add_pytest_test(test_unsupported_capabilities test/test_unsupported_capabilities.py)
  ament_add_pytest_test(test_adapter_roundtrip test/test_adapter_roundtrip.py TIMEOUT 300)
  ament_add_pytest_test(test_application_records test/test_application_records.py)
  ament_add_pytest_test(test_application_protocol test/test_application_protocol.py)
  ament_add_pytest_test(test_application_capabilities test/test_application_capabilities.py)
  ament_add_pytest_test(test_application_session test/test_application_session.py)
  ament_add_pytest_test(test_application_resolution test/test_application_resolution.py)
  ament_add_pytest_test(test_franka_application test/test_franka_application.py)
  ament_add_pytest_test(test_robotiq_application test/test_robotiq_application.py)
  ament_add_pytest_test(test_interchangeable_grippers test/test_interchangeable_grippers.py)
  ament_add_pytest_test(test_execution_status test/test_execution_status.py)
  ament_add_pytest_test(test_grasp_evidence test/test_grasp_evidence.py)
  ament_add_pytest_test(test_grasp_classifier test/test_grasp_classifier.py)
  ament_add_pytest_test(test_outcome_classification test/test_outcome_classification.py)
  ament_add_pytest_test(test_session_state_machine test/test_session_state_machine.py)
  ament_add_pytest_test(test_readiness test/test_readiness.py)
  ament_add_pytest_test(test_execution test/test_execution.py)
  ament_add_pytest_test(test_trajectory test/test_trajectory.py)
  ament_add_pytest_test(test_effort_parameters test/test_effort_parameters.py)
  ament_add_pytest_test(test_observation_boundary test/test_observation_boundary.py)
  ament_add_pytest_test(test_execution_boundary test/test_execution_boundary.py)

  # ROS 2 launch tests, each in an isolated ROS domain (as in grasping_simulation).
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  set(isolated_runner "${ament_cmake_ros_DIR}/run_test_isolated.py")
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

  add_isolated_launch_test(test/test_gateway_ros.py TIMEOUT 240)
  add_isolated_launch_test(test/test_readiness_ros.py TIMEOUT 240)
  add_isolated_launch_test(test/test_deadlines_ros.py TIMEOUT 240)
  add_isolated_launch_test(test/test_cancellation_recovery_ros.py TIMEOUT 400)
  add_isolated_launch_test(test/test_command_rejection_ros.py TIMEOUT 400)
  add_isolated_launch_test(test/test_speed_response_ros.py TIMEOUT 600)
  add_isolated_launch_test(test/test_effort_ros.py TIMEOUT 300)
  add_isolated_launch_test(test/test_effort_response_ros.py TIMEOUT 400)
  add_isolated_launch_test(test/test_observation_boundary_ros.py TIMEOUT 300)
  add_isolated_launch_test(test/test_grasp_cycle_ros.py TIMEOUT 400)
  add_isolated_launch_test(test/test_controller_deactivation_ros.py TIMEOUT 300)
  add_isolated_launch_test(test/test_execution_boundary_ros.py TIMEOUT 240)
  add_isolated_launch_test(test/test_evaluator_isolation_ros.py TIMEOUT 240)
  add_isolated_launch_test(test/test_adapter_integration_ros.py TIMEOUT 300)
endif()

ament_package()
