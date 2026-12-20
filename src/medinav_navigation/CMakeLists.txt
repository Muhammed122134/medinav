cmake_minimum_required(VERSION 3.0.2)
project(medinav_navigation)

find_package(catkin REQUIRED)

catkin_python_setup()

catkin_package()

catkin_install_python(PROGRAMS
  scripts/hastane_gorev.py
  scripts/fleet_coordinator.py
  scripts/sim_initial_pose.py
  scripts/build_map.py
  scripts/kontrol_paneli.py
  scripts/benchmark.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config maps rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
