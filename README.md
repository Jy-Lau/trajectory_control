#  Trajectory Control
ROS2 Trajectory Control package for Team Blaze.

## Main Contributor
[Tarek Abdelmeguid](https://git.hs-coburg.de/Tarek_Abdelmeguid)



## Overview
This package implements a trajectory control component that integrates real-time vehicle state from the **`localization`** component **`/odom`**, the global path from the **local planning** component **`/path_stage`**, and obstacle information from the occupancy grid **`/cost_map`**. It dynamically switches between the **Stanley Controller** for smooth path following when no obstacles are detected, and the **Dynamic Window Approach (DWA) controller** for real-time local collision avoidance when obstacles appear. The DWA controller considers the vehicle footprint (**0.7 m length, 0.3 m width**) to generate safe, collision-free local trajectories, which are published for RViz visualization on the **`/dwa_path`** topic. Control commands are published as Ackermann drive messages on **`/ackermann_drive`** to actuate the vehicle. The component also monitors destination status on **`/dest_reached`** and supports emergency stopping via a service call triggered by the obstacle detection component.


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
%%{init: {"theme": "default"}}%%
graph LR
    odom["Localization"]:::grayEllipse
    path_planning["Path Planning"]:::grayEllipse
    trajectory_control["Trajectory Control"]:::cyanEllipse
    decision_core["Decision Core"]:::grayEllipse
    arduino["Arduino"]:::grayEllipse
    rviz["RViz"]:::grayEllipse

    odom -- "/odom" --> trajectory_control
    path_planning -- "/path_stage" --> trajectory_control

    trajectory_control -- "/dest_reached" --> decision_core

    trajectory_control -- "/dwa_path" --> rviz
    trajectory_control -- "/ackermann_drive" --> arduino

    %% Ellipse shape class
    classDef ellipseClass rx:50, ry:25, stroke:#FFFFFF, stroke-width:2px, font-weight:bold;

    %% Cyan fill for trajectory_control
    classDef cyanEllipse fill:#00CED1, color:#000000, stroke:#000000, stroke-width:1.5px;

    %% Gray fill for others
    classDef grayEllipse fill:#D3D3D3, color:#000000, stroke:#000000, stroke-width:1.5px;

    %% Apply ellipse shape to all nodes
    class odom,path_planning,trajectory_control,decision_core,arduino,rviz ellipseClass;



```

## User story 1.1
**1.1)** **As a  trajectory control component, I want to generate local collision-free trajectories based on the current vehicle position, costmap, and global path,so that the ego-vehicle can avoid obstacles in real time while following the intended path**.

### Acceptance criterias

**1.1.1)** The trajectory control shall subscribe to /odom to get the real-time pose of the ego-vehicle.

**1.1.2)** The trajectory control component shall subscribe to /path_stage, using the global path to stay aligned with the high-level plan.

**1.1.3)** The trajectory control component shall subscribe to /cost_map,(OccupancyGrid message) receiving the local occupancy grid with updated obstacle information.

**1.1.4)** The trajectory control component shall use the DWA (Dynamic Window Approach) algorithm to choose a safe path that avoids obstacles and follows the global route.

**1.1.5)** The trajectory control component shall publish driving commands as: ackermann_msgs/AckermannDrive on the /ackermann_drive topic, which control the steering and speed of the ego-vehicle.

**1.1.6)** If no collision-free path is found, the vehicle shall safely stop and wait for a new valid path.

**1.1.7)** When no obstacle is detected in the local environment (based on /cost_map ), the Stanley controller shall be used to follow the global path published by the path planning

**1.1.8)** When an obstacle is detected that obstructs the global path, the system shall switch to the DWA controller, which will compute a local trajectory to avoid the obstacle using the cost map.

**1.1.9)** Once the obstacle is successfully avoided and the path ahead is clear, the system shall automatically switch back to the Stanley controller to resume following the global path.

**1.1.10)** Vehicle size for DWA is defined as :Vehicle Length :0.7
Vehicle Width :0.3



## Nodes
### Node: `control`
#### Topics
| Topic Name             | Type                          | Direction | Description                                                                 |
|------------------------|-------------------------------|-----------|-----------------------------------------------------------------------------|
| `/odom`                | `nav_msgs/msg/Odometry`       | Input     | Provides current odometry data of the ego vehicle.                          |
| `/path_stage`          | `custom_msg/msg/PathStage`    | Input     | Array of desired poses to be followed. Includes a flag to indicate final destination. |
| `/ackermann_drive`     | `ackermann_msgs/msg/AckermannDrive` | Output    | Sends drive commands (speed and steering angle) to the ego vehicle.        |
| `/dest_reached`        | `std_msgs/msg/Bool`           | Output    | Publishes a flag indicating whether the final destination has been reached.|
| `/dwa_path`          | `av_msgs/msg/Path`    | Output     | Publishes a list of waypoints generated by the DWA algorithm for RViz visualization. Each waypoint represents a point along the selected local trajectory. |



#### Parameters (Runtime-Adjustable)
| Parameter Name         | Type       | Description                                                                 |
|------------------------|------------|-----------------------------------------------------------------------------|
| `controller_mode`      | `int`      | Selects the controller to use. 1 = Pure Pursuit, 2 = Stanley (default = 2) and 3 =DWA|
| `max_velocity`         | `float`    | Maximum velocity of the ego vehicle.                                       |
| `mIN_velocity`         | `float`    | Mimimum velocity of the ego vehicle.                                       |
| `threshold`            | `float`    | Euclidean distance in metres to consider as waypoint reached.              |
| `wheelbase`            | `float`    | Distance between front and rear axles of the vehicle.                      |
| `k_gain`                    | `float`    | Gain for Stanley controller.                                           |
| `predict_time`                    | `float`    | Prediction horizon in seconds.                                               |
| `dt`                    | `float`    | Time step for trajectory simulation.                                               |
| `v_res`                    | `float`    |  Linear velocity resolution (m/s).                                              |
| `omega_res`                    | `float`    | Angular velocity resolution (rad/s).                                               |
| `robot_length`                    | `float`    | Vehicle length in meters.                                               |
| `robot_width`                    | `float`    | Vehicle width in meters .                                               |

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