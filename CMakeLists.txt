cmake_minimum_required(VERSION 3.5)
project(my_franka_control CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Point to your libfranka build directory
# This variable is not necessary if you installed franka using deb package
# set(Franka_DIR "/home/libfranka/build")

find_package(Franka REQUIRED)
find_package(Eigen3 REQUIRED)

# Handle different Eigen3 target names
if(TARGET Eigen3::Eigen3)
    set(EIGEN3_TARGET Eigen3::Eigen3)
elseif(TARGET Eigen3::Eigen)
    set(EIGEN3_TARGET Eigen3::Eigen)
else()
    # Fallback: use include directories directly
    include_directories(${EIGEN3_INCLUDE_DIRS})
    set(EIGEN3_TARGET "")
endif()

add_library(examples_common STATIC examples_common.cpp)
target_link_libraries(examples_common PUBLIC Franka::Franka ${EIGEN3_TARGET})
target_include_directories(examples_common PUBLIC 
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${EIGEN3_INCLUDE_DIRS}
)

add_executable(cartesian_impedance_control cartesian_impedance_control.cpp)
target_link_libraries(cartesian_impedance_control 
    Franka::Franka 
    examples_common
    ${EIGEN3_TARGET}
)
target_include_directories(cartesian_impedance_control PUBLIC
    ${EIGEN3_INCLUDE_DIRS}
)