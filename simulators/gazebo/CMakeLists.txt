# System plug-in for Gazebo: the simulated ODrive and the connection to pendulum_rig.
#
#   cmake -S . -B build -G Ninja -DPENDULUM_BUILD_GAZEBO=ON
#
# Gazebo Jetty dropped the version from its package names; Harmonic still has it.
find_package(gz-sim QUIET)
if(gz-sim_FOUND)
  set(PENDULUM_GZ_SIM gz-sim::gz-sim)
else()
  find_package(gz-sim8 REQUIRED)
  set(PENDULUM_GZ_SIM gz-sim8::gz-sim8)
endif()

add_library(pendulum_gazebo SHARED drive_system.cpp)
target_link_libraries(pendulum_gazebo PRIVATE pendulum_sim_rig pendulum_paths ${PENDULUM_GZ_SIM})
# The package of Gazebo names all its libraries, also those for windows and video. Without this
# option the plug-in would load them too.
target_link_options(pendulum_gazebo PRIVATE LINKER:--as-needed)
