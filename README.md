# mujoco_stage_robots

Models of real robots for [mujoco_stage](https://github.com/juanjqo/mujoco_stage), a C++ toolkit for
[MuJoCo](https://mujoco.org). Each robot is a class of the namespace `mujoco_stage::robots` that gives:

- `description()`: its MuJoCo model, embedded in the library (no model files to ship or find at runtime), and the
  names needed to use it (joints, end effectors, floating base, home keyframe), as a `RobotDescription`.
- `kinematics()`: its DQ Robotics kinematic model, which matches the MuJoCo model (the tests check that `fkm(q)`
  equals the pose of the end-effector sites).

The models (MJCF and meshes) are in [`models`](models), next to the classes, and can also be used on their own (e.g.,
with MuJoCo's `simulate`).

| Robot | Class | Variants | Model |
|---|---|---|---|
| Unitree B1, quadruped | [`UnitreeB1Robot`](include/mujoco_stage/robots/UnitreeB1Robot.h) | `ACTUATORS::POSITION` (default), `VELOCITY`, `TORQUE`. Sensors: an IMU (`imu_site`) and touch sensors at the feet. `arm_mount()`: where a Z1 is mounted on its back | [`models/unitree_b1`](models/unitree_b1) |
| Unitree Z1, 6-DoF arm | [`UnitreeZ1Robot`](include/mujoco_stage/robots/UnitreeZ1Robot.h) | `GRIPPER::WITH` (default), `WITHOUT`; `ACTUATORS::POSITION` (default), `VELOCITY`, `TORQUE` for the arm (the gripper always has a position actuator) | [`models/unitree_z1`](models/unitree_z1) |
| Universal Robots UR3e, 6-DoF arm | [`UR3eRobot`](include/mujoco_stage/robots/UR3eRobot.h) | `ACTUATORS::POSITION` (default), `VELOCITY`, `TORQUE`. Its kinematics are the DH parameters of [sas_robot_driver_ur](https://github.com/MarinhoLab/sas_robot_driver_ur), used with the real robot | [`models/universal_robots_ur3e`](models/universal_robots_ur3e) |
| [UMIRobot](https://mmmarinho.github.io/UMIRobot/), low-cost 5-DoF arm for education, of Murilo M. Marinho | [`UMIRobot`](include/mujoco_stage/robots/UMIRobot.h), in [its own library](#umirobot) (GPL) | `FINISH::PLASTIC` (default), `METAL`. Position actuators, without gripper nor collisions | [`models/umirobot`](models/umirobot) |

> [!NOTE]
> This package was called `cpp-interface-mujoco-robots`. Version 2.0 also changes the names in the code: the classes are now in
> `mujoco_stage::robots`, their headers in `mujoco_stage/robots`, and the CMake package is `mujoco_stage_robots`. See
> [how to update your programs](https://github.com/juanjqo/mujoco_stage/blob/main/docs/migration.md).

## Install

Install [mujoco_stage](https://github.com/juanjqo/mujoco_stage) first (2.47 or newer). Then, from the root of this
repository:

```shell
# 1. Configure. If mujoco_stage is not installed in a system path, point to it with
#    -DCMAKE_PREFIX_PATH=<its install prefix> (e.g., $HOME/opt).
#    To build only the library, add -DMUJOCO_STAGE_ROBOTS_BUILD_EXAMPLES=OFF -DMUJOCO_STAGE_ROBOTS_BUILD_TESTS=OFF
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release

# 2. Build the library, examples and tests.
cmake --build build -j$(nproc)

# 3. (Optional) Run the tests.
ctest --test-dir build --output-on-failure

# 4. Install (without sudo, configure with -DCMAKE_INSTALL_PREFIX=$HOME/opt).
sudo cmake --install build
sudo ldconfig
```

## Usage

```cmake
find_package(mujoco_stage_robots REQUIRED)
target_link_libraries(${YOUR_LIBRARY} PRIVATE mujoco_stage_robots::mujoco_stage_robots)  # also links mujoco_stage
```

```cpp
#include <mujoco_stage/Simulator.h>
#include <mujoco_stage/robots/UnitreeZ1Robot.h>

using namespace DQ_robotics;
using namespace mujoco_stage;
using namespace mujoco_stage::robots;

const RobotDescription z1 = UnitreeZ1Robot::description();  // with the gripper, position actuators
Simulator sim;
sim.load_model(z1.model);
sim.reset_simulation(z1.home_keyframe);

DQ_SerialManipulatorDH arm = UnitreeZ1Robot::kinematics();
const VectorXd q = sim.get_joint_positions(z1.joint_names);
const DQ x = arm.fkm(q);                                             // = sim.get_site_pose("end_effector")
```

### UMIRobot

The model of the UMIRobot is under the [GPL-3.0-or-later](models/umirobot/LICENSE), so it has a library of its own: only the programs
that link it have to follow that license when they are distributed. `-DMUJOCO_STAGE_ROBOTS_BUILD_UMIROBOT=OFF` skips it.

```cmake
target_link_libraries(${YOUR_LIBRARY} PRIVATE mujoco_stage_robots::umirobot)  # also links mujoco_stage
```

```cpp
#include <mujoco_stage/robots/UMIRobot.h>

const auto robot = scene.add_robot(UMIRobot::description(), "umirobot_");             // in plastic, with its colors
const auto metal = scene.add_robot(UMIRobot::description(UMIRobot::FINISH::METAL), "metal_", x);  // of aluminium
DQ_SerialManipulatorDH arm = UMIRobot::kinematics();
```

Its files are also installed, in `share/mujoco_stage_robots/models/umirobot`, for the programs that load a scene from a file
(`scene.xml`).

> [!NOTE]
> Until its version 2.46, mujoco_stage had the UMIRobot, as `mujoco_stage::umirobot`. The header, the class and the names of the model
> are the same: change only the package and the target of CMake.

### Scenes

The robots can also be placed in scenes with `SceneBuilder::add_robot()` (see mujoco_stage), several
times and with any of their variants: their meshes are stored once. A robot can also be mounted on another one, e.g.,
a Z1 on the back of a B1, as in the Unitree B1Z1:

```cpp
SceneBuilder scene;
scene.add_floor();
const auto b1 = scene.add_robot(UnitreeB1Robot::description(), "b1_");
const auto z1 = scene.add_robot(UnitreeZ1Robot::description(), "z1_", UnitreeB1Robot::arm_mount(), b1.floating_base);
sim.load_model(scene.build());

// The kinematics of the Z1, carried by the base of the B1
DQ_SerialManipulatorDH arm = UnitreeZ1Robot::kinematics();
const DQ arm_reference = UnitreeB1Robot::arm_mount()*arm.get_reference_frame();
arm.set_reference_frame(sim.get_base_pose(b1.floating_base)*arm_reference);  // update it as the base moves
```

| Example | What it shows |
|---|---|
| [`unitree_b1`](examples/unitree_b1.cpp) | The B1 stands with its feet on the floor and moves its base (up and down, rolling, pitching): each leg follows its foot, relative to the desired base, with a kinematic controller that uses `UnitreeB1Robot::kinematics()` |
| [`unitree_b1z1`](examples/unitree_b1z1.cpp) | A Z1 mounted on the back of a B1 (the Unitree B1Z1): the B1 moves its base as in `unitree_b1`, while the Z1, whose kinematics are carried by the measured base, keeps its gripper still in the world; the gripper opens and closes |
| [`unitree_z1`](examples/unitree_z1.cpp) | Two Z1 arms, with and without the gripper, placed with the scene builder: each end effector follows a moving target with a kinematic controller that uses `UnitreeZ1Robot::kinematics()`, and the gripper opens and closes |
| [`ur3e`](examples/ur3e.cpp) | A UR3e on a table: its end effector follows a target that moves along a circle, keeping the orientation of the home pose, with a kinematic controller of the pose that uses `UR3eRobot::kinematics()` |

## Conventions of the models

- One root body attached to the world (the floating base, for legged robots), and no floor, lights or sky: scenes
  add them.
- A `home` keyframe, with `ctrl`, in which the robot holds its pose (with position actuators).
- Sites at the end effectors (e.g., `end_effector`, the feet), whose poses match the kinematics of the class.
- The sensors of the real robot as MuJoCo sensors on sites (e.g., the IMU of the B1, on the site `imu`, which is
  `imu_site` of the description), read with the sensor methods of mujoco_stage (`get_imu_orientation()`,
  `get_touch()`, ...).
- Variants (e.g., actuators) as small MJCF files that include the robot (e.g., `b1.xml`, `b1_torque.xml` and
  `b1_robot.xml`), so that they share the robot and its meshes.
- Mesh files in `assets/` (`<compiler meshdir="assets"/>`), light enough to load and render fast: see
  [`tools/decimate_meshes.py`](tools/decimate_meshes.py).
- Each model directory has its own `LICENSE`, and a `README.md` with the source of the model, the changes made to
  it, and how its meshes were generated.

## Adding a robot

1. Put its model in `models/<robot>/` (main XML directly in that directory, assets below it), following the
   conventions above, with its `LICENSE` and `README.md`.
2. Embed it with `mujoco_stage_embed_model()` in [`CMakeLists.txt`](CMakeLists.txt), and add it to `ROBOT_MODELS` (its
   license is then installed with the library).
3. Add `include/.../robots/<Robot>Robot.h` and `src/<Robot>Robot.cpp`, with `description()` and `kinematics()`.
4. Add tests (in [`tests/test_robots.cpp`](tests/test_robots.cpp)) that check its names, its home keyframe, its
   actuators, and that its kinematics match the sites of the model.

## Tools

- [`tools/decimate_meshes.py`](tools/decimate_meshes.py): decimates OBJ meshes with Blender (headless), keeping their
  coordinates. The command used for each model is in its README.
- [`tools/dae_to_obj.py`](tools/dae_to_obj.py): converts COLLADA (DAE) meshes, which MuJoCo cannot load (nor Blender
  5 import), to OBJ meshes, one per material, ready to be decimated. Needs pycollada.

## License

- The files of each model directory (`models/<robot>/`) are under the license in that directory: BSD-3-Clause,
  Copyright (c) 2016-2022 Unitree Robotics, for the Unitree robots, and BSD-3-Clause, from
  [Universal_Robots_ROS2_Description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description), for the
  UR3e. The UMIRobot is under the GPL-3.0-or-later, Copyright (C) 2020-2023 Murilo Marques Marinho, and so are the programs that link
  `mujoco_stage_robots::umirobot`, when they are distributed. These licenses are installed with the library.
- The other files of this repository (the C++ code, the tools and the documentation) are under the
  [LGPL-3.0-or-later](LICENSE), which supplements the [GPL-3.0](COPYING).
- The installation includes all these licenses, in `share/doc/mujoco_stage_robots`.

This project uses [DQ Robotics](https://github.com/dqrobotics/cpp) (LGPL-3.0-or-later) and mujoco_stage
(LGPL-3.0-or-later).
