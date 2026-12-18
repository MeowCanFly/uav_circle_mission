cmake_minimum_required(VERSION 3.0.2)
project(uav_circle_mission)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  mavros_msgs
  geometry_msgs
  std_msgs
)

catkin_package()
set(CMAKE_CXX_STANDARD 14)

if(CATKIN_ENABLE_TESTING)
  add_executable(circle_orbit_test test/orbit_test.cpp)
  add_test(NAME circle_orbit COMMAND circle_orbit_test)
endif()

include_directories(${catkin_INCLUDE_DIRS})

add_executable(circle_mission src/circle_mission.cpp)
target_link_libraries(circle_mission ${catkin_LIBRARIES})
add_dependencies(circle_mission ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

catkin_install_python(PROGRAMS
  scripts/calibrate_yaw.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS circle_mission
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config worlds
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
