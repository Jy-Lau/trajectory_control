#  Trajectory Control
ROS2 control package for Team Blaze.

## Main Contributor
[Jia Yong Lau](https://git.hs-coburg.de/jia0198s)

## Supporting Contributor
[Swaroop Somaling Tubaki](https://git.hs-coburg.de/swaroop_somaling_tubaki) 

## Overview
This package implements a control node that receives real-time data from the [localization](https://git.hs-coburg.de/TEAM_BLAZE/localization) module, including the current position, orientation, linear velocity, and angular velocity of the ego vehicle. It also receives a sequence of desired waypoints (with position, orientation, and target velocity) from the [local planning](https://git.hs-coburg.de/TEAM_BLAZE/local_planning) module.Based on this information, the node calculates steering and speed commands using either the Stanley Controller or [Pure Pursuit Controller](https://www.mathworks.com/help/nav/ug/pure-pursuit-controller.html) for accurate trajectory tracking.The computed control commands are published to the [/ackermann\_drive](https://github.com/ros-drivers/ackermann_msgs/tree/ros2) topic, which is consumed by the [ros2arduino](https://git.hs-coburg.de/Autonomous_Driving/ros2arduino) node. This node converts the ROS 2 message format and communicates with the Arduino-based motor controller via a serial interface.Additionally, the control node detects when the ego vehicle reaches the final destination and publishes this status on the `/dest_reached` topic. An `/emergency_stop` feature is also implemented, allowing [Obstacle Detection](https://git.hs-coburg.de/TEAM_BLAZE/obstacle_detection.git) module to halt the vehicle via a service call.

## Table of Contents
- [Architecture Diagram](#architecture-diagram)
- [Nodes](#nodes)
- [User story](#user-story)
- [Installation](#installation)
- [Usage](#usage)
- [Testing](#testing)
- [License](#license)

## Architecture diagram
```mermaid
graph LR
    odom["/odom"]
    path_stage["/path_stage"]
    trajectory_control["trajectory_control"]:::ellipseClass
    ackermann_drive["/ackermann_drive"]
    dest_reached["/dest_reached"]

    odom --> trajectory_control
    path_stage --> trajectory_control
    trajectory_control --> ackermann_drive
    trajectory_control --> dest_reached

    classDef ellipseClass fill:#00008B,stroke:#333,stroke-width:2px,rx:50,ry:25;
```

## User story 1.2
1.2) As a trajectory control component, I want to implement stanley controller, so that I can minimize the cross-track error and heading error while ego-vehicle is moving.
### Acceptance criterias
1.2.1) The component should subscribes to /path_stage topic to get the way points of desired x,y position from path planning component.

1.2.2) The component should subscribes to /odom topic to get the current yaw angle orientation, x,y position and linear velocity of the ego-vehicle.

1.2.3) The component should ensure cross track error does not exceed 0.5m while driving.

1.2.4) The component should ensure heading error does not exceed pi/4 or 45 degree while driving.

## User story 4.3
4.3) As a trajectory control component, I want to navigate to the hospital when a medical emergency is triggered, so that the autonomous shuttle can quickly and safely reach medical assistance in critical situations.
### Acceptance criterias
4.3.1) The component shall have a pointer internally to track if the vehicle has reached the waypoint before moving to the next waypoint published by path planning component.

4.3.2) The component shall set a threshold of 0.4m euclidean distance between current vehicle and the waypoint to determine if the vehicle has reached the waypoint.

4.3.3) The component shall publish AckermannDrive messages to the /ackermann_drive topic (to be received by the ros2arduino node) at not more than 30Hz to control the vehicle's steering angle and speed.


## Nodes
### Node: `control`
#### Topics
| Topic Name             | Type                          | Direction | Description                                                                 |
|------------------------|-------------------------------|-----------|-----------------------------------------------------------------------------|
| `/odom`                | `nav_msgs/msg/Odometry`       | Input     | Provides current odometry data of the ego vehicle.                          |
| `/path_stage`          | `custom_msg/msg/PathStage`    | Input     | Array of desired poses to be followed. Includes a flag to indicate final destination. |
| `/ackermann_drive`     | `ackermann_msgs/msg/AckermannDrive` | Output    | Sends drive commands (speed and steering angle) to the ego vehicle.        |
| `/dest_reached`        | `std_msgs/msg/Bool`           | Output    | Publishes a flag indicating whether the final destination has been reached.|



#### Parameters (Runtime-Adjustable)
| Parameter Name         | Type       | Description                                                                 |
|------------------------|------------|-----------------------------------------------------------------------------|
| `controller_mode`      | `int`      | Selects the controller to use. 1 = Pure Pursuit, 2 = Stanley (default = 2) |
| `max_velocity`         | `float`    | Maximum velocity of the ego vehicle.                                       |
| `lookahead_distance`   | `float`    | Distance ahead of the vehicle for Pure Pursuit lookahead point.            |
| `wheelbase`            | `float`    | Distance between front and rear axles of the vehicle.                      |
| `k`                    | `float`    | Gain for Stanley controller.                                               |

### Services

| Service Name           | Type                      | Description                                                                  |
|------------------------|---------------------------|------------------------------------------------------------------------------|
| `/emergency_stop`      | `std_srvs/srv/SetBool`    | Activates or deactivates emergency stop. Stops vehicle movement when active.|


## Installation
1. Clone the repository:
```bash
 git clone https://git.hs-coburg.de/TEAM_BLAZE/trajectory_control.git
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
ros2 launch trajectory_control control.launch.py
```

## Testing
### Unit Tests
1. Setup pytest tool and pytest coverage tool:
```bash
pip3 install pytest pytest-cov
```
2. Run the unit tests for this package, use the following command:
```bash
python3 -m pytest trajectory_control/test/test_control.py
```
3. Generate coverage report: 
```bash
python3 -m pytest --cov=trajectory_control.trajectory_control --cov-report=term --cov-report=html:control/test/htmlcov --cov-report=term-missing trajectory_control/test/test_control.py
```
4. Refer to the already generated [HTML Coverage Report](trajectory_control/test/htmlcov/):
⚠️ **Important:** Gitea cannot render standalone HTML reports directly in-browser. To view the full report:
   - Navigate to the [HTML Coverage Report](trajectory_control/test/htmlcov/) folder.
   - Download the **entire folder**.
   - You can do this by cloning the repository:
     ```bash
     git clone https://git.hs-coburg.de/TEAM_BLAZE/trajectory_control.git
     ```
   - On your local machine, open [index.html](trajectory_control/test/htmlcov/index.html) in a browser.

## License

This project is licensed under the **Apache 2.0 License** - see the [LICENSE](LICENSE) file for details.