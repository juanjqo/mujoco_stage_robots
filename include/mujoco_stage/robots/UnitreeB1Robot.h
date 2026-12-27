/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage_robots, models of real robots for mujoco_stage:
https://github.com/juanjqo/mujoco_stage_robots
*/


#pragma once
#include <dqrobotics/robot_modeling/DQ_SerialManipulatorDH.h>
#include <mujoco_stage/RobotDescription.h>
#include <vector>

namespace mujoco_stage::robots
{

/**
 * @brief The Unitree B1, a quadruped with 3 joints per leg, with position actuators, velocity
 *        actuators or torque motors.
 *
 * The MuJoCo model is in models/unitree_b1 (BSD-3-Clause, Unitree Robotics), with its meshes
 * embedded in the library.
 *
 * - Floating base: the body "base".
 * - Joints, in the order of the actuators: FL_hip_joint (about x: abduction), FL_thigh_joint (about
 *   y), FL_calf_joint (about y), then FR_, RL_ and RR_ (front/rear, left/right).
 * - Actuators, all within the torque limits of the joints (91, 93.33 and 140 N·m):
 *   ACTUATORS::POSITION (default): position actuators, for set_joint_target_positions().
 *   ACTUATORS::VELOCITY: velocity actuators, for set_joint_target_velocities(), within the velocity
 *   limits of the joints (19.69, 23.32 and 15.55 rad/s). With zero velocities, the robot sinks slowly.
 *   ACTUATORS::TORQUE: torque motors, for set_joint_target_forces(). Without a controller, the
 *   robot falls.
 * - Feet: the sites FL_foot, FR_foot, RL_foot, RR_foot.
 * - Sensors: an IMU at the origin of the base (the site imu, imu_site of the description), for
 *   get_imu_orientation(), get_imu_angular_velocity() and get_imu_linear_acceleration(); and a touch
 *   sensor at each foot (the sites FL_foot_touch, ..., RR_foot_touch), for get_touch(): the normal
 *   force of the foot on the ground.
 * - Keyframe "home": standing, each leg at (hip, thigh, calf) = (0, 0.7, -1.2), with the
 *   actuators holding the pose (ACTUATORS::POSITION), at zero velocity (ACTUATORS::VELOCITY) or at
 *   zero torque (ACTUATORS::TORQUE).
 * - kinematics(): the DQ Robotics models of the legs, in the frame of the base.
 * - arm_mount(): where an arm is mounted on the back of the robot (the brackets of a Z1, as in the
 *   Unitree B1Z1), to add it with SceneBuilder::add_robot(arm, prefix, arm_mount(), base).
 *
 * Example:
 * @code
 * #include <mujoco_stage/robots/UnitreeB1Robot.h>
 *
 * const auto robot = UnitreeB1Robot::description();   // position actuators
 * sim.load_model(robot.model);
 * sim.reset_simulation(robot.home_keyframe);
 *
 * std::vector<DQ_SerialManipulatorDH> legs = UnitreeB1Robot::kinematics();
 * const DQ x_base = sim.get_base_pose(robot.floating_base);
 * const VectorXd q_FL = sim.get_joint_positions({robot.joint_names.begin(), robot.joint_names.begin() + 3});
 * DQ x_foot = x_base*legs.at(0).fkm(q_FL);              // equals get_site_pose("FL_foot")
 * @endcode
 */
class UnitreeB1Robot
{
public:
    /**
     * @brief The actuators of the robot.
     */
    enum class ACTUATORS
    {
        POSITION,
        VELOCITY,
        TORQUE
    };

    static RobotDescription description(const ACTUATORS& actuators = ACTUATORS::POSITION);
    static std::vector<DQ_robotics::DQ_SerialManipulatorDH> kinematics();
    static DQ_robotics::DQ arm_mount();
};

}
