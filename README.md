# SCRB-MF-27-06-1-S-Ros2-Swerve-Controller
Repository for the development of the drive train ROS2 control controller. This includes the custom swerve drive, Ackermann and differential drive controllers.

## Current Goal:
Currently we are implementing a Swerve Drive (specifically Four-Wheel Independent Steering / 4WIS). 
The current tasks can be found in [TODO.md](controllers/swerve-controller/TODO.md)

## Repository Structure
- `simulation/` (`drive_simulation`): Shared Gazebo simulation, robot URDFs, controller configs, and launch files.
- `controllers/`: Custom `ros2_control` drivetrain controller packages:
  - `controllers/swerve-controller/` (`swerve_controller`): Four-Wheel Independent Steering (4WIS) controller.
- `cmake-utils/`, `common-util/`, `launch-util/`: Shared CMake, C++, and launch utilities.

## Setup & Running Simulation

### 0. Build
Build all packages (simulation + all controllers):
```bash
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release
```

Or build only a specific controller and the simulation:
```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to swerve_controller drive_simulation --cmake-args -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release
```

### 1. Terminal 1: Launch Simulation & Controller
Launch with the default swerve controller (`swerve_controller` + `swervebot.urdf` + `flat.sdf`):
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch drive_simulation sim.launch.py
```

To run with a specific controller, URDF, or world:
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch drive_simulation sim.launch.py controller:=swerve_controller urdf:=swervebot.urdf world:=flat.sdf
```

### 2. Terminal 2: Drive with Keyboard Teleop
Replace `swerve_controller` with the active controller name if launching a different controller:

- `-p speed:=1.0` & `-p turn:=1.0`: Allows to override teleop_twist_keyboard.py, speed = 0.5 (m/s) and turn = 1.0 

```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p use_sim_time:=true -r cmd_vel:=/swerve_controller/cmd_vel
```

### 3. Optional: Verify Active Controllers
```bash
source /opt/ros/jazzy/setup.bash
ros2 control list_controllers
```

## Overal Project Structure
```mermaid
graph TD;
  joy_input["`Any Joystick
  Hardware`"]
  joy_node["`Joy_Node`"]
  joy["`/joy
  sensor_msgs/msg/Joy`"]
  controller_config["`Configuration File
  for Connected Controller`"]
  joy_demux["`joy_demux_node`"]
  cmd_vel["`/cmd_vel
  geometry_msgs/msg/TwistStamped`"]
  controller["`Drive Train Controllers
  ros2_control Controller`"]
  interface["`State and Command Interfaces
  ros2_control Hardware Interface`"]
  can["`CAN Frames
  Controller Area Network Communication Protocol`"]
  sensors[Sensor Data]
  actuators[Actuator Command]

  controller_config --> joy_demux
  joy_input --> joy_node
  joy_node --> joy
  joy --> joy_demux
  
  joy_demux --> cmd_vel
  cmd_vel --> controller
  controller <--> interface
  interface <--> can
  can --> actuators
  sensors --> can
```

## Extra controllers to implement in the future:

### All ready existing controllers to implement:
- Differential Drive Controller
- Ackermann Steering Controller

### Custom controllers to implement:
- Double Ackermann Steering Controller


## command to publish to the controller to test 

ros2 topic pub -r 10 /diff_drive_base_controller/cmd_vel \
  geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: 'base_link'}, twist: {linear: {x: 0.0}, angular: {z: 0.2}}}"

run the built-in teleop twsit keyboard 

ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p use_sim_time:=true -r cmd_vel:=/diff_drive_base_controller/cmd_vel 

for ackermann drive:

ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p use_sim_time:=true -r cmd_vel:=/diff_drive_base_controller/reference
