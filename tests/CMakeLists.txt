find_package(GTest REQUIRED)
include(GoogleTest)

add_executable(pendulum_tests
  model_test.cpp
  linear_model_test.cpp
  box_qp_test.cpp
  control_test.cpp
  rig_test.cpp)
target_link_libraries(pendulum_tests PRIVATE pendulum pendulum_options GTest::gtest_main)
target_compile_definitions(
  pendulum_tests
  PRIVATE PENDULUM_RIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/data/rig.json"
          PENDULUM_SHIPPED_RIG_FILE="${PROJECT_SOURCE_DIR}/config/plant_parameters.json")
gtest_discover_tests(pendulum_tests)

# Kept apart from the library: Eigen's allocation check has to be on in every file of the program.
add_executable(realtime_test realtime_test.cpp)
target_compile_definitions(realtime_test PRIVATE EIGEN_RUNTIME_NO_MALLOC)
# Eigen reports a forbidden allocation through assert, so keep assertions on in Release.
target_compile_options(realtime_test PRIVATE -UNDEBUG)
target_include_directories(realtime_test PRIVATE ${PROJECT_SOURCE_DIR}/include)
target_link_libraries(realtime_test PRIVATE Eigen3::Eigen pendulum_options GTest::gtest_main)
target_compile_features(realtime_test PRIVATE cxx_std_17)
gtest_discover_tests(realtime_test)
