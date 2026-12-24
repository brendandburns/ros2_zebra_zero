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
ros2 control switch_controllers --activate zebra_zero
ros2 topic pub --once /zebra_zero/commands std_msgs/msg/Float64MultiArray \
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
controller remains `zebra_zero`.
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

## Gazebo

Gazebo and its ROS bridge are available for physics-based simulation:

```bash
gz sim shapes.sdf
# Or run the same world without the GUI:
gz sim -s -r shapes.sdf
```

The Gazebo GUI appears in the same browser desktop. The Zebra Zero model does
not yet have a Gazebo/`gz_ros2_control` integration; the command above runs a
bundled example world, not the arm. Use the mock arm workflow for this package.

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

### Estimated effort commands

The hardware effort command interface accepts **joint torque in N m**, not PWM.
It converts joint torques through the transpose of the existing encoder-to-joint
mapping, including the inverted waist and coupled elbow/wrist transmission.
Motor speed comes from the last hardware encoder velocity read (counts/second).
The open-loop estimate is:

```text
I = motor_torque / Kt
V = R * I + Ke * motor_speed
signed_PWM = round(255 * clamp(V / 24, -1, 1))
```

This assumes a constant 24 V supply, ideal transmission efficiency and negligible
inductance, friction, amplifier voltage drop and transient effects. It is **not
closed-loop torque control or measured effort**. Zero requested torque at nonzero
speed can produce nonzero PWM to offset back-EMF. Voltage saturation or limiting
motor torque to the estimated continuous rating produces a warning; these model
limits do not replace hardware current protection or a physical emergency stop.
Do not treat continuous torque as torque at full PWM.

GK9634 defaults use the supplied 24 V catalog column: `Kt = 0.0365 N m/A`,
`Ke = 0.0365 V/(rad/s)`, `R = 2.96 ohms`, and the estimated continuous motor
torque of `6.1 oz-in = 0.0430755 N m`. The parenthesized torque constant is in
SI units, not `0.0365 oz-in/A`. Waist/shoulder GM14603 defaults use the 14X03
24 V data: `Kt = Ke = 0.0654 N m/A` and `R = 1.38 ohms`, with the estimated
continuous motor torque of `14 oz-in = 0.0988617 N m`.

Encoder defaults are 8000 counts per **motor** revolution for waist, shoulder
and elbow and 4000 for wrist motors, inferred approximately from the existing
joint scales and supplied 24:1 / 17.30:1 gear ratios. Verify these against the
actual encoders and transmission before physical operation. The existing
encoder-to-joint mapping remains authoritative; gearbox ratios must not be
applied to torque a second time.

Override each motor's model using `<param>` elements inside its ros2_control
`<joint>` in `urdf/arm.urdf.xacro`:

| Parameter | Units |
| --- | --- |
| `motor_torque_constant` | N m/A |
| `motor_back_emf_constant` | V/(rad/s) |
| `motor_resistance` | ohms |
| `motor_continuous_torque` | motor-shaft N m, before gearing |
| `motor_encoder_counts_per_revolution` | quadrature counts per motor revolution |

Values must be finite and positive. Effort writes require a preceding hardware
read, and invalid commands stop the servos through the normal error path.
The xacro effort interface bounds are in N m; their existing +/-1 N m bounds
remain unchanged. Gravity-compensation controllers may request more torque than
the model limits permit and must be tuned against the actual mechanism.

If `libnewnmc.so` was built with NMC's optional serial adapter, it also needs
the C++ `serial` library used by that adapter. CMake searches for `libserial`
in standard library locations and in a `serial` checkout alongside `nmc`.
If needed, specify `-DNMC_SERIAL_LIBRARY=/path/to/libserial.so` (or
`libserial.a`). This is the library providing `serial::Serial`, not LibSerial.
CMake checks the library for the `serial::Serial` symbol before linking it.
The native POSIX backend built above does not require it.
