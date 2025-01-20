# Lateral Control
ROS2 lateral control package for Team Blaze.

## Main Contributor
[Jia Yong Lau](https://git.hs-coburg.de/jia0198s)

## Overview
This package receives the input of current position, orientation, linear velocity and angular velocity of ego-vehicle from localization package, desired path from local planning package and output the desired steering angle to the actuator. Both the subscribed input topics /odom and /path consists of both position and orientation data but this submodule will only process orientation related data. Position related data will be handled by [longitudinal control](https://git.hs-coburg.de/TEAM_BLAZE/longitudinal_control) submodule.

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
    path["/path"]
    lateral_control["lateral_control"]:::ellipseClass
    steering_angle["/steering angle"]
    
    odom --> lateral_control
    path --> lateral_control
    lateral_control --> steering_angle
    classDef ellipseClass fill:#00008B,stroke:#333,stroke-width:2px,rx:50,ry:25;
```

## Nodes
### Node: `lateral_control`
#### Topics
| **Topic Name**         | **Input/Output**                  |**Type**                  | **Description**                                       |
|------------------------|---------------------------|---------------------------|-------------------------------------------------------|
| `/odom` | `Input`|`nav_msgs/msg/Odometry`| Current position, orientation, linear velocity and angular velocity of the ego vehicle.     |
| `/path` | `Input`|`nav_msgs/msg/Path`| Array of desired poses to be achieved by the ego vehicle.     |
| `/steering_angle`      | `Output`|`std_msgs/msg/Float32`    | Desired steering angle output by the lateral controller to the actuator.|


#### Parameters (Runtime-Adjustable)
| **Parameter Name**     | **Type**        | **Default Value**  | **Description**                                      |
|------------------------|-----------------|--------------------|------------------------------------------------------|
| `steering_angle_limit` | `float32`           | `10`               | Steering angle limit for the output of lateral control.|

## Installation
1. Clone the repository:
```bash
 git clone https://git.hs-coburg.de/TEAM_BLAZE/lateral_control.git
```
2. Build the package:
```bash
 colcon build --packages-select-up-to lateral_control
```
3. Source the workspace:
```bash
 source install/setup.bash
```

## Usage
### Launching the Nodes
To launch all of the nodes in lateral control package, run the following command:

```bash
ros2 launch lateral_control lateral_control.launch.py
```

## Testing
### Unit Tests
To run the unit tests for this package, use the following command:

```bash
colcon test --packages-select lateral_control
```

## License

This project is licensed under the **Apache 2.0 License** - see the [LICENSE](LICENSE) file for details.