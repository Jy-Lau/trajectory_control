# Lateral Control
ROS2 lateral control package for Team Blaze.

## Main Contributor
[Jia Yong Lau](https://git.hs-coburg.de/jia0198s)

## Overview
This package receives the input of current orientation from localization package, desired orientation from local planning package and output the desired steering angle to the actuator.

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
    ego_vehicle_orientation["/ego_vehicle/orientation"]
    goal_orientation["/goal_orientation"]
    lateral_control["lateral_control"]
    steering_angle["/steering angle"]
    
    ego_vehicle_orientation --> lateral_control
    goal_orientation --> lateral_control
    lateral_control --> steering_angle
```

## Nodes
### Node: `lateral_control`
#### Topics
| **Topic Name**         | **Input/Output**                  |**Type**                  | **Description**                                       |
|------------------------|---------------------------|---------------------------|-------------------------------------------------------|
| `/ego_vehicle/orientation` | `Input`|`geometry_msgs/Quaternion`| Current orientation of the ego vehicle.     |
| `/goal_orientation` | `Input`|`geometry_msgs/Quaternion`| Desired orientation to be achieved by the ego vehicle.     |
| `/steering_angle`      | `Output`|`std_msgs/msg/Float64`    | Desired steering angle output by the lateral controller to the actuator.|


#### Parameters (Runtime-Adjustable)
| **Parameter Name**     | **Type**        | **Default Value**  | **Description**                                      |
|------------------------|-----------------|--------------------|------------------------------------------------------|
| `steering_angle_limit` | `float64`           | `10`               | Steering angle limit for the output of lateral control.|

## Installation
1. Clone the repository:
```bash
 git clone https://git.hs-coburg.de/TEAM_BLAZE/lateral_control.git
```
2. Build the package:
```bash
 colcon build --packages-select lateral_control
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