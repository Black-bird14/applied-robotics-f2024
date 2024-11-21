cmake_minimum_required(VERSION 3.10)
project(dynamic_controller)

## Use C++14
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)


find_package(catkin REQUIRED COMPONENTS
        roscpp
        highlevel_msgs
        geometry_msgs
        cubic_polynomial_planner
        potential_field_planner
        sensor_msgs
        std_msgs
        tf2
)

find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)# find pinocchio
add_definitions(-DBOOST_MPL_LIMIT_LIST_SIZE=30) # something for pinocchio


catkin_package(
        INCLUDE_DIRS
        include
        ${EIGEN_INCLUDE_DIRS}
        ${PINOCCHIO_INCLUDE_DIRS}
        LIBRARIES
        CATKIN_DEPENDS
        roscpp
        highlevel_msgs
        geometry_msgs
        cubic_polynomial_planner
        potential_field_planner
        sensor_msgs
        std_msgs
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
        ${PINOCCHIO_INCLUDE_DIRS}
)
#ONE OF THESE WILL PROBS NOT NEED PINOCCHIO
## make the executable from src/kin_controller.cpp and other nodes
add_executable(joint_controller src/joint_controller.cpp)
target_link_libraries(joint_controller ${catkin_LIBRARIES} ${pinocchio_LIBRARIES})
add_executable(pose_controller src/pose_controller.cpp)
target_link_libraries(pose_controller ${catkin_LIBRARIES} ${pinocchio_LIBRARIES})

#############
## Install ##
#############

# Mark cpp header files for installation

install(
        DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
        FILES_MATCHING PATTERN "*.hpp"
)

