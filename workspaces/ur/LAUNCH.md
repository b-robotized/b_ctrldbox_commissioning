# UR ROS 2 Startup Procedure

This guide outlines the steps to launch the UR driver, spawn the necessary controllers, and activate the system for operation.

### Step 0: Observe controller manager activity

In one terminal output the `activity` topic of the controller manager to observe the internal states of the system:
```bash
ros2 topic echo /b_controlled_box_cm/activity
```

## Mock test
In one terminal, launch the controller manager:

```bash
ros2 launch b_robotized_ur_demo bringup_mock.launch.xml ur_type:=ur3e
```

In another, launch MoveIt and RViZ:
```bash
ros2 launch b_robotized_ur_demo moveit.launch.py ur_type:=ur3e
```
## Real robot

### Robot type

Use the `ur_type` of your robot in all steps below, for example `ur7e` for a UR7e.
The hardware component has the same name.

Set `sync_to_hardware` of the `joint_trajectory_controller` in `config/scenario_controllers.yaml` to the `ur_type`.
Copy the file to the ctrlX CORE as described in [2.5 Configuring `ros2_control` controllers](../../docs/SETUP_COMMMISSIONING.md#25-configuring-ros2_control-controllers).

### Step 1: Launch the Robot Description

In a separate terminal, publish the description with the robot type you require.

**⚠️ Note:** *Currently, we must first get the path to configuration files on the CtrlX device. Yes it looks a bit weird. This will be obsolete soon, and we'll use a normal launch command for the UR description.*

```bash
ros2 topic echo --once --timeout 30 /b_controlled_box_cm/ctrlx/runtime_config_dir \
    | head -n 1 \
    | awk -F 'data: ' '{print $2}' \
    | xargs -I DIR ros2 launch b_robotized_ur_demo description.launch.xml \
        ur_type:=<ur_type> \
        runtime_config_dir:=DIR \
        robot_ip:=your-robot-ip
```

**Note:** *The "real robot" can be UrSim container as well. When running the UR simulator, your `robot_ip:=192.169.56.101`*

Now you should see on the activity topic your component in the `unconfigured` state.

### Step 2: Set ctrlX to OPERATIONAL Mode

⚠️ ***IMPORTANT:*** For real-time performance, switch the ctrlX controller to OPERATIONAL mode before proceeding.

### Step 3: Activate the Robot

In third terminal activate the hardware interface. For this, make sure you're in the `scripts/` directory.

```bash
./activate_hardware.sh <ur_type>
```
   *As components are getting activated you will see new output on the `activity` topic.*

Then, spawn controllers

```bash
ros2 launch b_robotized_ur_demo spawn_controllers.launch.xml
```

Then, activate controllers:
```bash
./activate_controllers.sh
```

### Step 4: Run MoveIt

⚠️ ***IMPORTANT:*** Ensure you have robot description published in one terminal.

Start path planning framework MoveIt2 and visualization software `rviz2` using:

```bash
ros2 launch b_robotized_ur_demo moveit.launch.py ur_type:=<ur_type>
```

# Troubleshooting

### Controller Switching
During operation, some controller activation service might fail. In that case, specific controllers can be switched to active or inactive state with the following commands:
```
ros2 control switch_controllers -c /b_controlled_box_cm \
  --activate joint_state_broadcaster
```
```
ros2 control switch_controllers -c /b_controlled_box_cm \
  --deactivate joint_state_broadcaster
```
It is possible to activate/deactivate more than one controllers in the same command

#### Available controllers:
```
joint_trajectory_controller
speed_scaling_state_broadcaster
force_torque_sensor_broadcaster
io_and_status_controller
scaled_joint_trajectory_controller
passthrough_trajectory_controller
force_mode_controller
freedrive_mode_controller
tool_contact_controller
tcp_pose_broadcaster
```

### Connection issues when trying to set the robot to `inactive` state.
Make sure that the IP addresses are set correctly and you can ping the robot.
To ping it choose `Setting` » `Network Diagnostics` » `Ping` on the ctrlX CORE and enter the address of the robot controller in the `Address` filed.

### Force or torque controller does not behave as expected
See [Force and torque control](../../docs/supported_robots/UR.md#force-and-torque-control) in the UR setup guide.
- Effort commands have no effect: the `external_control.urscript` on the box does not support `MODE_TORQUE`.
- `Variable '..._REPLACE' not found`: the URScript and the `ur_client_library` versions do not match.
- The arm moves up fast when the controller activates: the controller and the robot both compensate gravity. Disable gravity compensation in the controller.
- Protective stop or the arm pushes back near a pose: the arm reached a safety limit. Check the safety configuration.
