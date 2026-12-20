cmake_minimum_required(VERSION 3.0.2)
project(medinav_gazebo)

find_package(catkin REQUIRED)

catkin_package()

catkin_install_python(PROGRAMS scripts/build_hospital_world.py scripts/human_walker.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch worlds rviz config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
