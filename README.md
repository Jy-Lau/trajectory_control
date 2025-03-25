# Control
ROS2 control package for Team Blaze.

## Main Contributor
[Jia Yong Lau](https://git.hs-coburg.de/jia0198s)

## Overview
This package receives the input of current position, orientation, linear velocity and angular velocity of ego-vehicle from [localization](https://git.hs-coburg.de/TEAM_BLAZE/localization), desired position, orientation, linear velocity and angular velocity from [local planning](https://git.hs-coburg.de/TEAM_BLAZE/local_planning) and output them as [ackermann_msgs](https://github.com/ros-drivers/ackermann_msgs/tree/ros2) to the [Ackermann steering system](https://en.wikipedia.org/wiki/Ackermann_steering_geometry). Algorithm such as [Pure Pursuit Controller](https://www.mathworks.com/help/nav/ug/pure-pursuit-controller.html) will be developed in the future to ensure the current ego-vehicle position, orientation and velocity is always following the desired position, orientation and velocity.

## Table of Contents
- [Architecture Diagram](#architecture-diagram)
- [Nodes](#nodes)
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
    cmd_ackermann["/cmd_ackermann"]
    
    odom --> control
    trajectory_point --> control
    control --> cmd_ackermann
    classDef ellipseClass fill:#00008B,stroke:#333,stroke-width:2px,rx:50,ry:25;
```

## Nodes
### Node: `control`
#### Topics
| **Topic Name**         | **Input/Output**                  |**Type**                  | **Description**                                       |
|------------------------|---------------------------|---------------------------|-------------------------------------------------------|
| `/odom` | `Input`|`nav_msgs/msg/Odometry`| Current position, orientation, linear velocity and angular velocity of the ego vehicle.     |
| `/trajectory_point` | `Input`|`custom_msg/msg/TrajectoryPoint`| Array of desired poses, orientation, linear and angular velocity to be achieved by the ego vehicle.     |
| `/cmd_ackermann`      | `Output`|`ackermann_msgs/msg/AckermannDrive`    | Desired steering_angle, steering_angle_velocity, speed, acceleration and jerk to the actuator.|


#### Parameters (Runtime-Adjustable)
| **Parameter Name**     | **Type**        | **Default Value**  | **Description**                                      |
|------------------------|-----------------|--------------------|------------------------------------------------------|
| `controller_mode` | `uint8`           | `1`               | Path tracking algorithm for controller (1 for Pure Pursuit, 2 for Stanley).|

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
 vcs import --recursive src/ < dependencies.repos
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
To launch all of the nodes in control package, run the following command:

```bash
ros2 launch control control.launch.py
```

## Testing
### Unit Tests
To run the unit tests for this package, use the following command:

```bash
colcon test --packages-select control
```

## License

This project is licensed under the **Apache 2.0 License** - see the [LICENSE](LICENSE) file for details.