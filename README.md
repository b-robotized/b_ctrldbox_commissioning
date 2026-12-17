# Package for commissioning and testing of b»Controlled Box

**Your realtime ROS 2 gateway for 24/7 applications!**

**b»Controlled Box** is a software module for industrial controllers like the **Bosch Rexroth ctrlX CORE**, enabling real-time robot control using **ROS 2.** This package contains instructions to set up and commission your system.

## Table of Contents

- [System Overview](#system-overview)
- [Compatibility](#compatibility)
- [Getting started](#getting-started)
- [How It Works](#how-it-works-a-typical-data-flow)


# System Overview

This system provides a seamless and robust bridge between the high-level ROS 2 ecosystem and the real-time world of industrial automation.

By leveraging the **Bosch Rexroth ctrlX AUTOMATION** platform, developers can use standard **ROS 2** tools like MoveIt2 and RViz to control industrial robots that require real-time, low-latency communication. This architecture combines the flexibility of open-source robotics with the reliability of industrial hardware.

![system architecture](docs/assets/architecture.png)

The architecture consists of physical devices: the PC with ROS 2 high-level application (without control), the ctrlX CORE industrial controller, and the physical robot.

1. **The PC with ROS 2:** A standard PC for application development using the full suite of ROS 2 packages (MoveIt2, RViz, etc.). It communicates with the ctrlX CORE over a standard ROS 2 DDS network.

2. **The Industrial Bridge (ctrlX CORE):** An industrial-grade controller running ctrlX OS. It uses a real-time Data Layer and our custom Control Bundle (a `ros2_control` controller manager) to translate ROS 2 commands into real-timesignals for the robot.

3. **The Robot:** An industrial robot that supports a real-time streaming interface (e.g., EtherCAT, UDP/IP) and is physically connected to the ctrlX CORE.


# Compatibility

### `b»controlled box` compatibility

| `b»controlled box` | ctrlX OS (RT SDK) | ROS 2 | ROS 2 sync | Commissioning image |
| :----------------- | :---------------: | :---: | :--------- | :------------------ |
| **2.3.1 (latest)** | 4.x (4.6.2) | Jazzy | 16 November 2026 (`jazzy/2026-11-16`) | `2.3.1-jazzy` |
| **2.3.1 (latest)** | 4.x (4.6.2) | Lyrical | 4 December 2026 (`lyrical/2026-12-04`) | `2.3.1-lyrical` |
| **2.3.1 (latest)** | 3.x (3.6.3) | Jazzy | 16 November 2026 (`jazzy/2026-11-16`) | `2.3.1-jazzy` |
| 2.3.0 | 4.x (4.6.2) | Jazzy | 16 November 2026 (`jazzy/2026-11-16`) | `2.3.0-4.x` |
| 2.3.0 | 4.x (4.6.2) | Lyrical | 4 December 2026 (`lyrical/2026-12-04`) | none |

* **ROS 2 sync:** the ROS 2 package versions of the release. The packages of a sync are in the apt snapshot `http://snapshots.ros.org/<distro>/<date>/ubuntu`, e.g. `http://snapshots.ros.org/jazzy/2026-11-16/ubuntu`.
* **Same ROS 2 distribution:** the commissioning container and the b»controlled box apps on the ctrlX CORE must use the same ROS 2 distribution. See [ROS 2 Lyrical](docs/RUNNING_CONTAINERS.md#ros-2-lyrical).
* **Other apps of 2.3.0 and 2.3.1:** b»controlled box UI 1.8.2, ROS 2 base `20261116-jazzy+1` / `20261204-lyrical+1`, Zenoh router 1.10.1. The RT app has a variant for ctrlX OS 4.x and one for 3.x; install the one of your ctrlX OS. The other apps are the same for both.
* **Download:** all apps and the release notes are in the [releases of b-controlled-box-commissioning](https://code.b-robotized.com/b_public/b_products/b_controlled_box/b-controlled-box-commissioning/-/releases).


### Supported hardware

| Hardware | Type | Interface / controller | Status | Since |
| :--- | :---: | :--- | :---: | :---: |
| [**UR**](https://www.universal-robots.com) | Robot | | ✅ | 1.1.0 |
| [**KUKA**](https://www.kuka.com) | Robot | EKI + RSI | ✅ | 1.6.0 |
| [**Kassow**](https://www.kassowrobots.com) | Robot | KORD | ✅ | 1.5.5 |
| [**Franka**](https://franka.de) | Robot | | ✅ | 1.6.0 |
| [**Pssbl**](https://pssbl.io) | Robot | | ✅ | 1.2.1 |
| [**Yaskawa**](https://www.motoman.com/en-us/campaign/next) | Robot | MOTOMAN NEXT (YNX1000 controller with ACU) | ✅ | 2.0.0 |
| [**Yaskawa**](https://www.yaskawa.eu.com/products/software/productdetail/product/motoplus-sdk_1681) | Robot | MotoPlus application (YRC1000 controllers) | 🚧 | – |
| [**Kinova**](https://www.kinovarobotics.com) | Robot | | 🚧 | – |
| [**DOBOT**](https://www.dobot-robots.com) | Robot | | 🔬 | – |
| [**FANUC**](https://www.fanuc.eu) | Robot | | 🔬 | 1.6.0 |
| [**OPC UA client**](https://opcfoundation.org) | Connectivity | | ✅ | 1.6.0 |
| [**EtherCAT master**](https://www.ethercat.org) | Connectivity | ctrlX EtherCAT Master app | ✅ | 1.2.1 |
| [**Modbus server**](https://www.modbus.org) | Connectivity | | 🔬 | – |
| [**Beckhoff ADS client**](https://www.beckhoff.com) | Connectivity | | 🔬 | – |

#### Legend:
* **✅ Tested:** Fully tested and supported in production.
* **🔬 Preliminary:** In development; basic functionality is confirmed in the lab.
* **🚧 On request:** Support is possible. Ask b»robotized.
* **Since:** The first version of the b»controlled box apps with this hardware.

# Getting started

Ready to begin? Follow our step-by-step guides to get your system up and running.
The process is divided into three main parts:

1. setting up [**ctrlX CORE device**](docs/SETUP_CTRLX.md) — with the web UI, or [remotely over the REST API](docs/SETUP_CTRLX_REMOTE.md) with the [`ctrlx-remote`](tools/ctrlx_remote/README.md) tool; required apps: [REQUIRED_SNAPS.md](docs/REQUIRED_SNAPS.md)
2. setting up the robot itself - refer to **manufacturer-specific instruction**
     * [**KUKA**](docs/supported_robots/KUKA.md)
     * [**UR**](docs/supported_robots/UR.md)
     * [**KASSOW**](docs/supported_robots/KASSOW.md)
     * [**FRANKA**](docs/supported_robots/FRANKA.md)
     * [**Pssbl**](docs/supported_robots/PSSBL.md)
     * [**FANUC**](docs/supported_robots/FANUC.md)
     * [**DOBOT**](docs/supported_robots/DOBOT.md)
     * [**YASKAWA**](docs/supported_robots/YASKAWA.md)
3. setting up [**b»Controlled Box commissioning environment**](docs/SETUP_COMMMISSIONING.md)

After commissioning:

* make a backup and keep it in a folder that you control — see [BACKUP_AND_TRANSFER.md](docs/BACKUP_AND_TRANSFER.md)
* move the application to another ctrlX CORE — see [MOVE_TO_ANOTHER_BOX.md](docs/MOVE_TO_ANOTHER_BOX.md)
* AI agents: read [AGENTS.md](AGENTS.md)

## How It Works: A Typical Data Flow

Here is the step-by-step journey of a command from your computer to the robot's movement on example of EtherCAT communication:

1.  **Command Generation:** On the development PC, a tool like MoveIt2 or a custom node publishes a command to a ROS 2 topic.
2.  **Network Transmission:** The command travels over the ROS 2 DDS network to our **b»controlled box** App running on the ctrlX CORE.
3.  **Controller Management:** The `ros2_control` controller manager inside the b»controlled box receives the command and forwards it to the appropriate controller
4.  **Data Layer Write:** Our custom hardware interface transports the command (e.g., target joint positions) into the **ctrlX Data Layer** in a real-time-safe context.
5.  **Real-Time Read & Stream:** The **EtherCAT Master** app, running in a deterministic loop, reads these values from the Data Layer.
6.  **Robot Movement:** The EtherCAT Master streams the commands over the physical bus to the robot, which executes the motion precisely. The robot's feedback (actual position, velocity) travels back through the same path.
