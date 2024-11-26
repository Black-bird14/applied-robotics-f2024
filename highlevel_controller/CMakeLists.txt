cmake_minimum_required(VERSION 3.0.2)
project(highlevel_controller)

find_package(catkin REQUIRED COMPONENTS
  roscpp
    kinematic_controller
)


catkin_package(
        INCLUDE_DIRS
        include
        LIBRARIES
        CATKIN_DEPENDS
        roscpp
        kinematic_controller
        cubic_polynomial_planner
        potential_field_planner
        DEPENDS
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)

