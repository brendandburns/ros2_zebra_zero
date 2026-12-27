# Zebra Zero

ROS 2 hardware interface and controllers for the Zebra Zero robot arm.

## Cloud development

Open the repository in GitHub Codespaces, or select **Dev Containers: Reopen in
Container** in VS Code. The devcontainer uses ROS 2 Lyrical on Ubuntu 26.04 and
includes colcon, rosdep, ros2_control, the standard controllers, RViz, and Gazebo
Jetty with the ROS/Gazebo bridge. Use at least 4 CPU cores, 8 GB RAM, and
20 GB disk space for the desktop and simulator.

Simulation builds do not need the private NMC motor library, serial devices,
or credentials. The real serial backend is optional at build time.

ROS is sourced automatically in Bash terminals. From the repository directory,
build and source the workspace:

```bash
colcon build --symlink-install --cmake-args -DZEBRA_ZERO_BUILD_REAL_HARDWARE=OFF
source install/setup.bash
```

Repeat these commands after editing, and source `install/setup.bash` in each
new terminal. When adding package dependencies, install them with:

```bash
rosdep update
sudo apt-get update
rosdep install --from-paths . --ignore-src --rosdistro lyrical -y
```

## Formatting and linting

After sourcing ROS and installing the Ament lint tools, run
`scripts/format.sh` from the repository root. It reformats C/C++ with
`ament_uncrustify`, verifies the result, and checks Python with
`ament_flake8`. Flake8 reports Python issues but does not automatically fix them.

Pull requests run the simulation-only ROS 2 Lyrical build, colcon tests, and
Python unit tests in GitHub Actions; no motor hardware or NMC library is needed.

## Run without hardware

```bash
ros2 launch zebra_zero zebra_zero.launch.py ros2_control_hardware_type:=mock_components
```

The standard launch also starts `robot_resource_server`, which serves the arm's
installed mesh files on `/resource_provider` using
`resource_retriever_interfaces/srv/GetResource`. A client can request, for example,
`zebra_zero/urdf/ZebraBase.stl` (or its full `package://zebra_zero/urdf/ZebraBase.stl`
URI). Clients using `resource_retriever_service_plugin` can use
`service:///resource_provider:zebra_zero/urdf/ZebraBase.stl`. The published robot
description uses service URIs for visual meshes and retains `package://` URIs for
collision meshes. RViz must support the service retriever plugin and be able to
reach `/resource_provider`, including when running on the robot itself.

In another terminal (after sourcing the workspace), activate the position
controller and send a target:

```bash
ros2 control switch_controllers --activate position_controller
ros2 topic pub --once /position_controller/commands std_msgs/msg/Float64MultiArray \
  '{data: [0.2, 1.0, -1.0, 0.0, 0.0, 0.0]}'
```

Open forwarded port **6080** in the Ports panel, connect to the noVNC desktop
(default password: `vscode`), and run `rviz2` from a VS Code terminal. In RViz,
set **Fixed Frame** to `world`, add a **RobotModel** using the
`/robot_description` topic, and add **TF** as needed. Rendering uses software
OpenGL; no host display socket, GPU, privileged container, or host networking
is required. Keep the desktop port private; change the desktop-lite feature's
`password` option before sharing access.

This arm simulation uses ros2_control's `mock_components/GenericSystem` to
mirror joint commands into joint states; it is not a physics simulation.
The ros2_control hardware component is named `zebra_zero_hardware`; the position
controller is `position_controller`.
To exercise the project's mock serial backend instead, run:

```bash
MOCK_ZEBRA_ZERO=true ros2 launch zebra_zero zebra_zero.launch.py
```

Use `python3 scripts/switch_to_position.py` (or `switch_to_velocity.py`,
`switch_to_trajectory.py`, `switch_to_zerog.py`, or `switch_to_cartesian.py`)
to switch command modes. `python3 scripts/switch_controller.py <controller>...`
accepts controller names directly, and `python3 scripts/deactivate_controllers.py`
stops the managed command controllers. Only active controllers are deactivated;
already-active targets and the joint state broadcaster are left running.
The Cartesian controllers must be loaded and configured before selecting them.
For the project's hardware interface, each nonempty start or stop request must
name exactly one supported command interface for each of the six configured
joints, all in the same mode (position, velocity, or effort).

## MoveIt 2 kinematics

The package exports `zebra_zero/ZebraZeroKinematicsPlugin` through pluginlib
for `kinematics::KinematicsBase`. Install `ros-lyrical-moveit-core` before
building in an existing Lyrical workspace. In your MoveIt SRDF, define:

```xml
<group name="arm">
  <chain base_link="base_link" tip_link="dh_end_link"/>
</group>
```

Use the installed `share/zebra_zero/config/kinematics.yaml` as MoveIt's
`robot_description_kinematics` configuration (or copy the `arm` entry into
your MoveIt package's `config/kinematics.yaml`). The group names must match.
The ros2_control launch alone does not start MoveIt.

The solver uses the URDF joint transforms and limits, including the rotation
from `base_link` to the first joint. It removes the tool offset, solves the
shoulder and elbow, then decomposes the spherical wrist rotation as Z-Y-Z.
It tries in-limit solutions nearest the seed first and honors MoveIt's
validity callback. At zero wrist bend it splits the combined roll between
joints 4 and 6 using the seed. For on-axis wrist centers, it samples the
shoulder-yaw range at the configured search resolution, up to 4096 intervals.
Use `sixth_link` instead of `dh_end_link` as the chain tip for poses at the
last joint rather than the DH tool frame.

IK scratch storage is allocated during initialization and reused between calls;
calls on the same plugin instance must not overlap, including through callbacks.
Output vectors and validity callbacks may still allocate, so the solver is not
guaranteed to be hard realtime.

## Gazebo

For physics-based simulation with Gazebo Sim (Jetty on ROS 2 Lyrical), install
the package dependencies with `rosdep` as above, build, and run:

```bash
ros2 launch zebra_zero zebra_zero_gazebo.launch.py
# For a headless server:
ros2 launch zebra_zero zebra_zero_gazebo.launch.py gz_args:="-s -r empty.sdf"
```

The Gazebo GUI appears in the same browser desktop. The launch spawns the arm
in the default empty world, bridges `/clock`, and runs the controller manager
inside Gazebo through `gz_ros2_control`; it does not connect to the serial
hardware. The joint state broadcaster starts active, while the position,
velocity, trajectory, and gravity-compensation controllers start inactive.
Unclaimed joints are held by the simulation. For example, in another sourced
terminal, activate position control and send a target:

```bash
ros2 control switch_controllers --activate position_controller
ros2 topic pub --once /position_controller/commands std_msgs/msg/Float64MultiArray \
  '{data: [0.2, 1.0, -1.0, 0.0, 0.0, 0.0]}'
```

Only one command controller should be active at a time. Simulated dynamics use
the approximate masses and inertias in the URDF, not a calibrated model of the
physical arm. Simulation uses local `package://` mesh URIs, so it does not
require the resource server used by the standard launch.

## Physical hardware

For local hardware execution, first authenticate Git with access to
`https://github.com/brendandburns/nmc` and build that library outside this
package. For example, from the repository directory:

```bash
git clone https://github.com/brendandburns/nmc.git ../nmc
git -C ../nmc checkout 007edc09b31d31a5f6dadd7a44c72c3b19159038
make -C ../nmc build
make -C ../nmc shared SRCS="src/logging.cpp src/nmc.cpp src/serial.cpp src/servo.cpp"
colcon build --symlink-install --cmake-args \
  -DZEBRA_ZERO_BUILD_REAL_HARDWARE=ON \
  -DNMC_INCLUDE_DIR="$(realpath ../nmc/include)" \
  -DNMC_LIBRARY="$(realpath ../nmc/lib/libnewnmc.so)"
source install/setup.bash
```

These NMC sources use its native POSIX serial backend; the optional LibSerial
adapter is not needed. Do not put access tokens in the Dockerfile or image.

Pass the serial device into the container explicitly and launch with
`serial_device:=/dev/ttyUSB0` (or the appropriate
device). Do not use `mock_components` or `MOCK_ZEBRA_ZERO=true` with the real
arm. Cloud environments generally cannot access a locally attached USB device.

Outside the devcontainer, install ROS and the NMC library first. CMake discovers
NMC in standard system locations and also accepts
`-DNMC_INCLUDE_DIR=/path/to/nmc/include` and
`-DNMC_LIBRARY=/path/to/libnewnmc.so`.

Stopping a controller or switching command modes sends an abrupt stop to every
servo before another mode is enabled. If a stop command fails, the hardware
reports an error and retries the stops before enabling another command mode.
A failed stop may leave the arm moving. This software stop is not a substitute
for a physical emergency stop.

If `libnewnmc.so` was built with NMC's optional serial adapter, it also needs
the C++ `serial` library used by that adapter. CMake searches for `libserial`
beside `libnewnmc`, in standard library locations, and in a `serial` checkout
alongside `nmc`.
If needed, specify `-DNMC_SERIAL_LIBRARY=/path/to/libserial.so` (or
`libserial.a`). This is the library providing `serial::Serial`, not LibSerial.
CMake checks that NMC and its serial dependency link together and reports an
error during configuration if they cannot. The native POSIX backend built
above does not require a separate serial library.
