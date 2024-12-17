cmake_minimum_required(VERSION 3.0.2)
project(highlevel_controller)

find_package(catkin REQUIRED actionlib COMPONENTS
  roscpp
  kinematic_controller
  cubic_polynomial_planner
  potential_field_planner
  highlevel_msgs
  control_msgs
)
find_package(Eigen3 REQUIRED)

catkin_package(
        INCLUDE_DIRS
        include
        LIBRARIES
        CATKIN_DEPENDS
        roscpp
        actionlib
        highlevel_msgs
        control_msgs
        kinematic_controller
        cubic_polynomial_planner
        potential_field_planner
        DEPENDS
)


include_directories(
        include
        ${catkin_INCLUDE_DIRS}
        ${EIGEN_INCLUDE_DIRS}
)

## make the executable from src/keyboard_controller.cpp
add_executable(commander_client src/commander_client.cpp)
target_link_libraries(commander_client ${catkin_LIBRARIES} )


#############
## Install ##
#############

# Mark cpp header files for installation

install(
        DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
        FILES_MATCHING PATTERN "*.hpp"
)