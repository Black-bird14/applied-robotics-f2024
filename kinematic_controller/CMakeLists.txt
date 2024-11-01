cmake_minimum_required(VERSION 3.10)
project(kinematic_controller)

## Use C++14
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
    roscpp
    geometry_msgs
    cubic_polynomial_planner
    potential_field_planner
    sensor_msgs
    std_msgs
)

find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)# find pinocchio
add_definitions(-DBOOST_MPL_LIMIT_LIST_SIZE=30) # something for pinocchio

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
        include
        ${EIGEN_INCLUDE_DIRS}
        ${PINOCCHIO_INCLUDE_DIRS}
        LIBRARIES
        CATKIN_DEPENDS
        roscpp
        geometry_msgs
        cubic_polynomial_planner
        potential_field_planner
        sensor_msgs
        std_msgs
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
        ${PINOCCHIO_INCLUDE_DIRS}
)

## make the executable from src/kin_controller.cpp and other nodes
add_executable(inverse_kinematic_controller src/kin_controller.cpp)
target_link_libraries(inverse_kinematic_controller ${catkin_LIBRARIES} ${pinocchio_LIBRARIES})

#############
## Install ##
#############

# Mark cpp header files for installation

install(
        DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
        FILES_MATCHING PATTERN "*.hpp"
)