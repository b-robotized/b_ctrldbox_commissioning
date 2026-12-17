# Kinova Gen3 Startup Procedure

> ⚠️ ***IMPORTANT:*** This package supports only the Kinova Gen3 6-DoF with a Robotiq 2F-85 gripper on the wrist connector for now.
> Kinova is available for ROS 2 Jazzy only.

This guide shows how to launch the Kinova Gen3 with [`kinova_bringup`](https://github.com/b-robotized/kinova_bringup), activate the controllers and run MoveIt.

[Foreman](https://github.com/ros-controls/foreman) switches the hardware and the controllers to the states of a profile.
The bringup launch files launch it.
Read the Foreman documentation to see how it works and how to use it.

## Mock hardware

The mock launch file runs its own controller manager.
Foreman activates the controllers automatically.

1. Launch the bringup:

   ```bash
   ros2 launch kinova_bringup kinova_bringup_mock.launch.xml
   ```

2. In a second terminal, launch MoveIt and RViz:

   ```bash
   ros2 launch kinova_bringup kinova_moveit.launch.xml
   ```

## Real hardware

On the real robot, the controller manager runs on the ctrlX CORE with the name `b_controlled_box_cm`.
The bringup launch file does not run it.

### Step 0: Run the Zenoh router (optional)

If you use Zenoh, run the router with the IP address of the remote router:

```bash
rtw-zenoh-router <IP-ADDRESS>
```

Leave it running in that terminal.

### Step 1: Observe the controller manager

In one terminal, show the `activity` topic to observe the state of the system:

```bash
ros2 topic echo /b_controlled_box_cm/activity
```

### Step 2: Check the controller manager

Make sure that the b»controlled box app runs on the ctrlX CORE.
The controller manager `b_controlled_box_cm` starts with it.

### Step 3: Launch the bringup

This command publishes the robot description.
It launches the controller spawners and Foreman.
The spawners load the controllers in the `inactive` state.

```bash
ros2 launch kinova_bringup kinova_bringup.launch.xml
```

The default IP address of the robot is `192.168.1.10`, the Kinova factory default.
To change it, add the argument `robot_ip`.

The hardware component reads and writes in the controller manager loop by default.
To run it in its own thread, add the asynchronous arguments:

```bash
ros2 launch kinova_bringup kinova_bringup.launch.xml \
  is_async:=true scheduling_policy:=<POLICY> thread_priority:=70 cpu_affinity:="[2,3]"
```

The other robots use the scheduling policy `self_paced`.

### Step 4: Set ctrlX to OPERATIONAL mode

> ⚠️ ***IMPORTANT:*** For real-time performance, switch the ctrlX controller to OPERATIONAL mode before you continue.

### Step 5: Activate the robot

In a third terminal, set Foreman to the `active` profile.
This activates the hardware interface and the controllers:

```bash
ros2 action send_goal --feedback /foreman/set_profile foreman_msgs/action/SetProfile "{profile: 'active'}"
```

New output shows on the `activity` topic while the components activate.

### Step 6: Test the motion (optional)

> ⚠️ ***WARNING:*** The robot moves. Make sure that the work area is free and that you can reach the emergency stop.

Move the wrist joints a small distance and back:

```bash
ros2 run kinova_bringup wiggle_robot.py
```

Open the gripper:

```bash
ros2 action send_goal /robotiq_gripper_controller/gripper_cmd control_msgs/action/ParallelGripperCommand "{command: {name: [robotiq_85_left_knuckle_joint], position: [0.0]}}"
```

### Step 7: Run MoveIt

Launch MoveIt and RViz:

```bash
ros2 launch kinova_bringup kinova_moveit.launch.xml
```

In RViz, select the `ompl` or `pilz` planning pipeline.
Plan a motion.
Then execute it.

## Troubleshooting

### Controller switching

Sometimes a controller does not activate.
Use these commands to switch the controllers:

```bash
ros2 control switch_controllers -c /b_controlled_box_cm --activate joint_state_broadcaster
ros2 control switch_controllers -c /b_controlled_box_cm --deactivate joint_state_broadcaster
```

You can switch more than one controller in the same command.

Available controllers:

```
joint_state_broadcaster
joint_trajectory_controller
robotiq_gripper_controller
```

### Connection problems

Make sure that the IP address is correct and that you can ping the robot.
To ping it, choose `Settings` » `Network Diagnostics` » `Ping` on the ctrlX CORE.
Enter the address of the robot in the `Address` field.
