cmake_minimum_required(VERSION 3.10)
project(cubic_polynomial_planner)

## Use C++14
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED actionlib COMPONENTS
  roscpp
  highlevel_msgs
  geometry_msgs
  tf2
  #rotors_gazebo
)
find_package(Eigen3 REQUIRED)

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
  INCLUDE_DIRS       
  LIBRARIES
  CATKIN_DEPENDS
    roscpp
    highlevel_msgs
	geometry_msgs
	actionlib
	#rotors_gazebo
	tf2
  DEPENDS 
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
	include
	${catkin_INCLUDE_DIRS}
	${EIGEN_INCLUDE_DIRS}
)

## make the executable from src/keyboard_controller.cpp
add_executable(pose_planner src/pose_planner.cpp)
target_link_libraries(pose_planner ${catkin_LIBRARIES} )

add_executable(commander_server src/commander_server.cpp)
target_link_libraries(commander_server ${catkin_LIBRARIES} )

#############
## Install ##
#############

# Mark cpp header files for installation

install(
		DIRECTORY include/${PROJECT_NAME}/
		DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
		FILES_MATCHING PATTERN "*.hpp"
)