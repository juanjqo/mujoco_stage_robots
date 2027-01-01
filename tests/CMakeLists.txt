# Built from the top-level CMakeLists.txt (MUJOCO_STAGE_ROBOTS_BUILD_TESTS=ON)

add_executable(test_robots test_robots.cpp)
target_link_libraries(test_robots PRIVATE mujoco_stage_robots::mujoco_stage_robots)

# Each test runs in its own process, so a crash in one does not hide the others
set(TESTS
    unitree_z1_description
    unitree_z1_actuators
    unitree_z1_kinematics
    edit_scene_with_z1
    unitree_b1_description
    unitree_b1_sensors
    unitree_b1_kinematics
    scene_builder_b1_and_z1
    unitree_b1z1
    ur3e_description
    ur3e_actuators
    ur3e_kinematics
    scene_builder_ur3e
)
if(TARGET mujoco_stage_robots::umirobot)
    target_link_libraries(test_robots PRIVATE mujoco_stage_robots::umirobot mujoco::mujoco)
    target_compile_definitions(test_robots PRIVATE HAS_UMIROBOT)
    list(APPEND TESTS umirobot)
endif()
foreach(test_name IN LISTS TESTS)
    add_test(NAME ${test_name} COMMAND test_robots ${test_name})
endforeach()
