# Built from the top-level CMakeLists.txt (MUJOCO_STAGE_ROBOTS_BUILD_EXAMPLES=ON)

set(EXAMPLES
    unitree_b1
    unitree_z1
    unitree_b1z1
    ur3e
)

foreach(example IN LISTS EXAMPLES)
    add_executable(${example} ${example}.cpp)
    target_link_libraries(${example} PRIVATE mujoco_stage_robots::mujoco_stage_robots)
    # The examples pace their loops with a sas Clock
    target_link_libraries(${example} PRIVATE marinholab::sas::core)
endforeach()
