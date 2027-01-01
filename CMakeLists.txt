#---------------------------------------------------------------------------------------------------
# mujoco_stage_robots: models of real robots for mujoco_stage, each with a class that
# gives its MuJoCo model (embedded in the library: no files needed at runtime), the names needed to
# use it, and its DQ Robotics kinematics.
#
# Needs mujoco_stage (https://github.com/juanjqo/mujoco_stage), installed. Build and
# install (from the root of this repository):
#   cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=<prefix of mujoco_stage>
#   cmake --build build -j$(nproc)
#   ctest --test-dir build --output-on-failure
#   sudo cmake --install build
#
# Then, in another CMake project:
#   find_package(mujoco_stage_robots REQUIRED)
#   target_link_libraries(my_app PRIVATE mujoco_stage_robots::mujoco_stage_robots)
# The UMIRobot is apart, because its model is under the GPL-3.0-or-later:
#   target_link_libraries(my_app PRIVATE mujoco_stage_robots::umirobot)
#---------------------------------------------------------------------------------------------------

cmake_minimum_required(VERSION 3.22...3.28)
option(BUILD_SHARED_LIBS "Build using shared libraries" ON)

project(mujoco_stage_robots
        VERSION 2.1.0
        DESCRIPTION "Models of real robots (MuJoCo) and their kinematics (DQ Robotics) for mujoco_stage."
        HOMEPAGE_URL "https://github.com/juanjqo/mujoco_stage_robots"
        LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Default to an optimized build (-O3 -DNDEBUG) when no build type is given
if(PROJECT_IS_TOP_LEVEL AND NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(MUJOCO_STAGE_ROBOTS_BUILD_EXAMPLES "Build the examples" ${PROJECT_IS_TOP_LEVEL})
option(MUJOCO_STAGE_ROBOTS_BUILD_TESTS "Build the tests" ${PROJECT_IS_TOP_LEVEL})
option(MUJOCO_STAGE_ROBOTS_BUILD_UMIROBOT "Build the library of the UMIRobot, whose model is under the GPL" ON)

include(GNUInstallDirs)

# mujoco_stage, and mujoco_stage_embed_model(). Until 2.46, it had the UMIRobot too, with the same header
find_package(mujoco_stage 2.47 REQUIRED)

#---------------------------------------------------------------------------------------------------
# Library
#
# To add a robot:
#   1. put its model in models/<robot>/ (main XML directly in that directory, assets below it), with
#      its LICENSE and a README.md with its source and the changes made to it
#   2. embed it with mujoco_stage_embed_model() below, and add its directory to ROBOT_MODELS
#   3. add include/.../robots/<Robot>Robot.h and src/<Robot>Robot.cpp, which fill the description
#      and give the kinematics, and tests that check that the kinematics match the model
#---------------------------------------------------------------------------------------------------
add_library(${PROJECT_NAME}
    src/UnitreeB1Robot.cpp
    src/UnitreeZ1Robot.cpp
    src/UR3eRobot.cpp
)
add_library(mujoco_stage_robots::mujoco_stage_robots ALIAS ${PROJECT_NAME})
set_target_properties(${PROJECT_NAME} PROPERTIES EXPORT_NAME mujoco_stage_robots)

set(ROBOT_MODELS unitree_b1 unitree_z1 universal_robots_ur3e)
set(MODELS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/models)

# The B1 with position actuators, and with velocity actuators and torque motors (b1_velocity.xml and
# b1_torque.xml, as more assets), sharing the robot (b1_robot.xml) and the meshes
file(GLOB unitree_b1_meshes RELATIVE ${MODELS_DIR}/unitree_b1
     CONFIGURE_DEPENDS ${MODELS_DIR}/unitree_b1/assets/*.obj)
mujoco_stage_embed_model(${PROJECT_NAME}
    FUNCTION  unitree_b1
    DIRECTORY ${MODELS_DIR}/unitree_b1
    MAIN      b1.xml
    ASSETS    b1_velocity.xml b1_torque.xml b1_robot.xml ${unitree_b1_meshes}
)
# The Z1 with its gripper and position actuators, and the other variants (as more assets), sharing the
# robots they include (z1_robot.xml and z1_gripper_robot.xml) and the meshes
file(GLOB unitree_z1_meshes RELATIVE ${MODELS_DIR}/unitree_z1
     CONFIGURE_DEPENDS ${MODELS_DIR}/unitree_z1/assets/*.stl)
mujoco_stage_embed_model(${PROJECT_NAME}
    FUNCTION  unitree_z1
    DIRECTORY ${MODELS_DIR}/unitree_z1
    MAIN      z1_gripper.xml
    ASSETS    z1.xml z1_velocity.xml z1_torque.xml z1_gripper_velocity.xml z1_gripper_torque.xml
              z1_robot.xml z1_gripper_robot.xml ${unitree_z1_meshes}
)
# The UR3e with position actuators, and with velocity actuators and torque motors (as more assets),
# sharing the robot (ur3e_robot.xml) and the meshes
file(GLOB universal_robots_ur3e_meshes RELATIVE ${MODELS_DIR}/universal_robots_ur3e
     CONFIGURE_DEPENDS ${MODELS_DIR}/universal_robots_ur3e/assets/*.obj)
mujoco_stage_embed_model(${PROJECT_NAME}
    FUNCTION  universal_robots_ur3e
    DIRECTORY ${MODELS_DIR}/universal_robots_ur3e
    MAIN      ur3e.xml
    ASSETS    ur3e_velocity.xml ur3e_torque.xml ur3e_robot.xml ${universal_robots_ur3e_meshes}
)

target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
# Public: the descriptions are loaded with Simulator
target_link_libraries(${PROJECT_NAME} PUBLIC mujoco_stage::mujoco_stage)

if(APPLE)
    set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH "@loader_path")
elseif(UNIX)
    set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH "$ORIGIN")
endif()

#---------------------------------------------------------------------------------------------------
# The UMIRobot: mujoco_stage_robots::umirobot. Its model is under the GPL-3.0-or-later (models/umirobot/LICENSE), so it is not in the
# library of the other robots: only the programs that link this one have to follow the GPL
#---------------------------------------------------------------------------------------------------
if(MUJOCO_STAGE_ROBOTS_BUILD_UMIROBOT)
    set(UMIROBOT_TARGET ${PROJECT_NAME}_umirobot)
    add_library(${UMIROBOT_TARGET} src/UMIRobot.cpp)
    add_library(mujoco_stage_robots::umirobot ALIAS ${UMIROBOT_TARGET})
    set_target_properties(${UMIROBOT_TARGET} PROPERTIES EXPORT_NAME umirobot)
    file(GLOB umirobot_meshes RELATIVE ${MODELS_DIR}/umirobot CONFIGURE_DEPENDS ${MODELS_DIR}/umirobot/assets/*.obj)
    mujoco_stage_embed_model(${UMIROBOT_TARGET}
        FUNCTION  umirobot
        DIRECTORY ${MODELS_DIR}/umirobot
        MAIN      umirobot.xml
        ASSETS    umirobot_metal.xml umirobot_robot.xml ${umirobot_meshes}
    )
    target_include_directories(${UMIROBOT_TARGET} PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    )
    target_link_libraries(${UMIROBOT_TARGET} PUBLIC mujoco_stage::mujoco_stage)
    get_target_property(robots_rpath ${PROJECT_NAME} INSTALL_RPATH)
    if(robots_rpath)
        set_target_properties(${UMIROBOT_TARGET} PROPERTIES INSTALL_RPATH "${robots_rpath}")
    endif()
endif()

#---------------------------------------------------------------------------------------------------
# Install: provides find_package(mujoco_stage_robots) and the targets
# mujoco_stage_robots::mujoco_stage_robots and mujoco_stage_robots::umirobot
#---------------------------------------------------------------------------------------------------
include(CMakePackageConfigHelpers)
set(CONFIG_INSTALL_DIR ${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME}
    EXPORT ${PROJECT_NAME}Targets
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR} PATTERN UMIRobot.h EXCLUDE)
if(MUJOCO_STAGE_ROBOTS_BUILD_UMIROBOT)
    install(TARGETS ${UMIROBOT_TARGET}
        EXPORT ${PROJECT_NAME}Targets
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    )
    install(FILES include/mujoco_stage/robots/UMIRobot.h DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/mujoco_stage/robots)
    # The files too, with their license, for the programs that load a scene from a file (e.g., sas_robot_driver_mujoco)
    install(DIRECTORY ${MODELS_DIR}/umirobot DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/models)
endif()
# The licenses, with the documentation: this package's (LICENSE, the LGPL-3.0, and COPYING, the
# GPL-3.0 that it supplements)
install(FILES LICENSE COPYING DESTINATION ${CMAKE_INSTALL_DOCDIR})
# The licenses of the embedded models (e.g., BSD-3-Clause asks to ship its notice with the binaries)
foreach(model IN LISTS ROBOT_MODELS)
    install(FILES ${MODELS_DIR}/${model}/LICENSE DESTINATION ${CMAKE_INSTALL_DOCDIR}/models/${model})
endforeach()

install(EXPORT ${PROJECT_NAME}Targets
    NAMESPACE mujoco_stage_robots::
    DESTINATION ${CONFIG_INSTALL_DIR}
)
configure_package_config_file(
    cmake/${PROJECT_NAME}Config.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake
    INSTALL_DESTINATION ${CONFIG_INSTALL_DIR}
)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake
    DESTINATION ${CONFIG_INSTALL_DIR}
)

#---------------------------------------------------------------------------------------------------
# Examples and tests
#---------------------------------------------------------------------------------------------------
if(MUJOCO_STAGE_ROBOTS_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

if(MUJOCO_STAGE_ROBOTS_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
