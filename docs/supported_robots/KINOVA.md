# Kinova Robot Setup

> ⚠️ ***NOTE:*** This page is not complete. We will edit it further.

Only the Kinova Gen3 6-DoF with a Robotiq 2F-85 gripper on the wrist connector is supported now.
Kinova is available for ROS 2 Jazzy only, not for ROS 2 Lyrical.

The rest of the manual assumes that you set up your ctrlX CORE to the [standard setup for the b»controlled box App](../SETUP_CTRLX.md).

## Requirements

- b»controlled box apps of the first release with Kinova (version follows) on the ctrlX CORE, ROS 2 Jazzy.
- Commissioning image of the first release with Kinova (version follows), ROS 2 Jazzy.
  It has the package [`kinova_bringup`](https://github.com/b-robotized/kinova_bringup).

The driver is [`ros2_kortex`](https://github.com/b-robotized-forks/ros2_kortex), branch `b-controlled-box-integration`.
It uses the Kortex API 2.8.0 for x86_64 and aarch64.
The driver writes a warning when it configures and the robot firmware is older than the API.

## Connection

The robot controller is in the base of the arm.
Connect the Ethernet port of the base to the network of the ctrlX CORE.

The driver connects to the robot with the Kortex API:

- TCP port `10000`: configuration and commands.
- UDP port `10001`: cyclic feedback and commands at 1 kHz.

The default address is `192.168.1.10`, the Kinova factory default.
To change it, give the argument `robot_ip` to the bringup launch file:

```bash
ros2 launch kinova_bringup kinova_bringup.launch.xml robot_ip:=<IP-ADDRESS>
```

## Robot Controller Setup

1. Open the Kinova Web App in a browser at the address of the robot.
2. Set the IP address of the robot in the network settings, if necessary.
3. Clear all faults of the robot.

The gripper is on the internal bus of the arm.
The driver of the arm also controls the gripper.
The gripper needs no separate connection.

## Startup

The full procedure is in [`workspaces/kinova/LAUNCH.md`](../../workspaces/kinova/LAUNCH.md).

1. Optional: start the Zenoh router.
2. Monitor `/b_controlled_box_cm/activity`.
3. Make sure that the controller manager `b_controlled_box_cm` runs on the ctrlX CORE.
4. Launch the bringup.

   ```bash
   ros2 launch kinova_bringup kinova_bringup.launch.xml
   ```

5. Set the ctrlX CORE to OPERATIONAL mode.
6. Set Foreman to the `active` profile.
   Foreman activates the hardware and the controllers.

   ```bash
   ros2 action send_goal --feedback /foreman/set_profile foreman_msgs/action/SetProfile "{profile: 'active'}"
   ```

7. Launch MoveIt.

   ```bash
   ros2 launch kinova_bringup kinova_moveit.launch.xml
   ```

To test without a robot, use the mock hardware:

```bash
ros2 launch kinova_bringup kinova_bringup_mock.launch.xml
```

## Next Steps

The Kinova robot is now configured.
Go to the [Commissioning PC Setup](../SETUP_COMMMISSIONING.md) to start the ROS 2 environment and control the robot.

## Troubleshooting

#### *The hardware does not activate.*
Open the Kinova Web App and look for faults.
Clear the faults, then activate the `active` profile again.

#### *The driver writes a warning about the firmware version.*
The robot firmware is older than the Kortex API of the driver.
Update the robot firmware with the Kinova Web App.
