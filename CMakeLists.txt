cmake_minimum_required(VERSION 3.22)
project(PendulumControl VERSION 0.1.0 LANGUAGES CXX
        DESCRIPTION "Modelling and control of motor-driven pendulums")

option(PENDULUM_BUILD_TESTS "Build the tests" ${PROJECT_IS_TOP_LEVEL})
option(PENDULUM_BUILD_DOCS "Add the 'docs' target (needs Doxygen)" OFF)
option(PENDULUM_WARNINGS_AS_ERRORS "Fail the build on a compiler warning" OFF)
option(PENDULUM_SANITIZE "Build with address and undefined-behaviour sanitizers" OFF)

if(PROJECT_IS_TOP_LEVEL AND NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(nlohmann_json 3.10 REQUIRED)

add_library(pendulum_options INTERFACE)
target_compile_options(pendulum_options INTERFACE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)
if(PENDULUM_WARNINGS_AS_ERRORS)
  target_compile_options(pendulum_options INTERFACE -Werror)
endif()
if(PENDULUM_SANITIZE)
  target_compile_options(pendulum_options INTERFACE -fsanitize=address,undefined
                                                    -fno-sanitize-recover=all)
  target_link_options(pendulum_options INTERFACE -fsanitize=address,undefined)
endif()

add_library(pendulum src/single_pendulum.cpp src/double_pendulum.cpp src/pid.cpp src/rig.cpp)
add_library(pendulum::pendulum ALIAS pendulum)
target_include_directories(pendulum PUBLIC include)
target_compile_features(pendulum PUBLIC cxx_std_17)
target_link_libraries(pendulum PUBLIC Eigen3::Eigen
                      PRIVATE nlohmann_json::nlohmann_json pendulum_options)

add_executable(pendulum_sim apps/pendulum_sim.cpp)
target_link_libraries(pendulum_sim PRIVATE pendulum pendulum_options)
target_compile_definitions(
  pendulum_sim PRIVATE PENDULUM_RIG_FILE="${PROJECT_SOURCE_DIR}/config/plant_parameters.json")

if(PENDULUM_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()

if(PENDULUM_BUILD_DOCS)
  find_package(Doxygen REQUIRED)
  set(DOXYGEN_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/docs)
  set(DOXYGEN_USE_MDFILE_AS_MAINPAGE README.md)
  set(DOXYGEN_USE_MATHJAX YES)
  set(DOXYGEN_EXTRACT_STATIC YES)
  set(DOXYGEN_WARN_AS_ERROR FAIL_ON_WARNINGS)
  set(DOXYGEN_STRIP_FROM_PATH ${PROJECT_SOURCE_DIR})
  set(DOXYGEN_FILTER_PATTERNS "*.md=sed -E -f ${PROJECT_SOURCE_DIR}/docs/doxygen-math.sed")
  doxygen_add_docs(docs README.md docs/model.md include WORKING_DIRECTORY ${PROJECT_SOURCE_DIR})
endif()
