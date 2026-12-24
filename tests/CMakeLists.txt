find_package(GTest REQUIRED)
include(GoogleTest)

add_executable(pendulum_tests
  model_test.cpp
  linear_model_test.cpp
  box_qp_test.cpp
  control_test.cpp
  rig_test.cpp
  swing_up_test.cpp
  neural_policy_test.cpp
  hardware_test.cpp
  control_loop_test.cpp)
target_link_libraries(pendulum_tests PRIVATE pendulum_hw nlohmann_json::nlohmann_json
                                             pendulum_options GTest::gtest_main)
target_compile_definitions(
  pendulum_tests
  PRIVATE PENDULUM_RIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/data/rig.json"
          PENDULUM_SHIPPED_RIG_FILE="${PROJECT_SOURCE_DIR}/hardware/generated/plant_parameters.json"
          PENDULUM_SHIPPED_PLAN_FILE="${PROJECT_SOURCE_DIR}/config/swing_up.json"
          PENDULUM_SHIPPED_POLICY_FILE="${PROJECT_SOURCE_DIR}/config/policy.json"
          PENDULUM_SHIPPED_DRIVE_FILE="${PROJECT_SOURCE_DIR}/config/drive.json")
gtest_discover_tests(pendulum_tests)

# Kept apart from the library: Eigen's allocation check has to be on in every file of the program.
add_executable(realtime_test realtime_test.cpp)
target_compile_definitions(realtime_test PRIVATE EIGEN_RUNTIME_NO_MALLOC)
# Eigen reports a forbidden allocation through assert, so keep assertions on in Release.
target_compile_options(realtime_test PRIVATE -UNDEBUG)
target_include_directories(realtime_test PRIVATE ${PROJECT_SOURCE_DIR}/include)
target_link_libraries(realtime_test PRIVATE Eigen3::Eigen pendulum_options GTest::gtest_main)
target_compile_features(realtime_test PRIVATE cxx_std_20)
gtest_discover_tests(realtime_test)

# Injects each fault into the simulated rig. Prints one line per fault; --csv prints a table.
add_executable(fault_injection fault_injection.cpp)
target_link_libraries(fault_injection PRIVATE pendulum_hw pendulum_options pendulum_paths)
add_test(NAME FaultInjection COMMAND fault_injection)

# Searches for a swing-up from nothing and lets every controller follow it.
add_test(NAME Plan.search COMMAND plan_swing_up ${CMAKE_CURRENT_BINARY_DIR}/swing_up.json)
add_test(NAME Plan.simulate COMMAND pendulum_sim --controller all --duration 5
                                    --plan ${CMAKE_CURRENT_BINARY_DIR}/swing_up.json)
set_tests_properties(Plan.search PROPERTIES FIXTURES_SETUP swing_up_plan)
set_tests_properties(Plan.simulate PROPERTIES FIXTURES_REQUIRED swing_up_plan)

# The complete program on the simulated rig, with every controller and with both windows.
if(TARGET pendulum_rig)
  foreach(controller IN ITEMS pid mpc neural)
    add_test(NAME Rig.${controller} COMMAND pendulum_rig --headless 8 --controller ${controller})
  endforeach()
  add_test(NAME Rig.balance_window COMMAND pendulum_rig --headless 8 --window balance)
endif()

if(TARGET pendulum_mujoco)
  add_test(NAME Mujoco COMMAND pendulum_mujoco)
endif()
