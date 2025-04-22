# Control
ROS2 control package for Team Blaze.

## Main Contributor
[Jia Yong Lau](https://git.hs-coburg.de/jia0198s)

## Overview
This package receives the input of current position, orientation, linear velocity and angular velocity of ego-vehicle from [localization](https://git.hs-coburg.de/TEAM_BLAZE/localization), waypoints of desired position, orientation, linear velocity and angular velocity from [local planning](https://git.hs-coburg.de/TEAM_BLAZE/local_planning) and publish the desired linear velocity and steering angle as [/ackermann_drive](https://github.com/ros-drivers/ackermann_msgs/tree/ros2) topic to the [ros2arduino](https://git.hs-coburg.de/Autonomous_Driving/ros2arduino) node. [ros2arduino](https://git.hs-coburg.de/Autonomous_Driving/ros2arduino) will convert the the message and transfer to Arduino-based motor controller via serial interface. [Pure Pursuit Controller](https://www.mathworks.com/help/nav/ug/pure-pursuit-controller.html) is implemented in the package to ensure the current ego-vehicle position, orientation and velocity is always following the desired position, orientation and velocity.

## Table of Contents
- [Architecture Diagram](#architecture-diagram)
- [Nodes](#nodes)
- [User story](#user-story-2.3)
- [Installation](#installation)
- [Usage](#usage)
- [Testing](#testing)
- [License](#license)

## Architecture diagram
```mermaid
graph LR
    odom["/odom"]
    trajectory_point["/trajectory_point"]
    control["control"]:::ellipseClass
    ackermann_drive["/ackermann_drive"]
    
    odom --> control
    trajectory_point --> control
    control --> ackermann_drive
    classDef ellipseClass fill:#00008B,stroke:#333,stroke-width:2px,rx:50,ry:25;
```

## User story
2.3 As a control component, I want to receive the waypoints of desired position and linear velocity from path planning component, so that I can control the ego-vehicle to reach the desired position.
### Acceptance criterias
2.3.1 The control component shall subscribe to /trajectory_point from path planning component to receive the waypoints of desired position and linear velocity.

2.3.2 The control module shall publish /ackermann_drive to ros2arduino node to control the vehicle's movement.
## Nodes
### Node: `control`
#### Topics
| **Topic Name**         | **Input/Output**                  |**Type**                  | **Description**                                       |
|------------------------|---------------------------|---------------------------|-------------------------------------------------------|
| `/odom` | `Input`|`nav_msgs/msg/Odometry`| Current position, orientation, linear velocity and angular velocity of the ego vehicle.     |
| `/trajectory_point` | `Input`|`custom_msg/msg/TrajectoryPoint`| Array of desired poses, orientation, linear and angular velocity to be achieved by the ego vehicle.     |
| `/ackermann_drive`      | `Output`|`ackermann_msgs/msg/AckermannDrive`    | Desired steering_angle and speed to the actuator.|


#### Parameters (Runtime-Adjustable)
| **Parameter Name**     | **Type**        | **Default Value**  | **Description**                                      |
|------------------------|-----------------|--------------------|------------------------------------------------------|
| `controller_mode` | `uint8`           | `1`               | Path tracking algorithm for controller (0 for without controller, 1 for Pure Pursuit, 2 for Stanley).|

## Installation
1. Clone the repository:
```bash
 git clone https://git.hs-coburg.de/TEAM_BLAZE/control.git
```
2. Install vcs tool:
```bash
 sudo apt install python3-vcstool
```
3. Clone dependencies:
```bash
 cd control
 vcs import --recursive < dependencies.repos
```
4. Build the package:
```bash
 colcon build
```
5. Source the workspace:
```bash
 source install/setup.bash
```

## Usage
### Launching the Nodes
Launch all of the nodes in control package, run the following command:

```bash
ros2 launch control control.launch.py
```

## Testing
### Unit Tests
1. Setup pytest tool and pytest coverage tool:
```bash
pip3 install pytest pytest-cov
```
2. Run the unit tests for this package, use the following command:
```bash
python3 -m pytest control/test/test_control.py
```
3. Generate coverage report: 
```bash
python3 -m pytest --cov=control.control_main --cov-report=term --cov-report=html:control/test/htmlcov --cov-report=term-missing control/test/test_control.py
```
4. Refer to the already generated [HTML Coverage Report](control/test/htmlcov/):
⚠️ **Important:** Gitea cannot render standalone HTML reports directly in-browser. To view the full report:
   - Navigate to the [HTML Coverage Report](control/test/htmlcov/) folder.
   - Download the **entire folder**.
   - You can do this by cloning the repository:
     ```bash
     git clone https://git.hs-coburg.de/TEAM_BLAZE/control.git
     ```
   - On your local machine, open [index.html](control/test/htmlcov/index.html) in a browser.

## License

This project is licensed under the **Apache 2.0 License** - see the [LICENSE](LICENSE) file for details.