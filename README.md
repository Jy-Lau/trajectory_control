#  Trajectory Control
ROS2 Trajectory Control package for Team Blaze.

## Main Contributor
[Tarek Abdelmeguid](https://git.hs-coburg.de/Tarek_Abdelmeguid)

## Table of Contents
- [Overview](#overview)
- [Architecture Diagram](#architecture-diagram)
- [user story ](#user_story)
- [Nodes](#nodes)
- [How DWA Works](#how-dwa-works)
- [Demonstration Videos](#demonstration-videos)
- [Testing Insights](#testing-insights)
- [Installation](#installation)
- [Usage](#usage)
- [Testing](#testing)
- [License](#license)

## Overview

This component is responsible for executing real-time vehicle motion control by combining global path guidance with reactive local obstacle avoidance. It ensures smooth path following during normal operation and safe maneuvering in the presence of dynamic obstacles or traffic events.

Integrates real-time inputs from:

**`/odom`**: localization component (vehicle state)

**`/path_stage`**: global path stages from the Path Planning component

**`/cost_map`**: occupancy grid for obstacle detection

**`Control logic`**`:

Uses Stanley Controller for smooth path following during normal operation

Switches to **Dynamic Window Approach (DWA) controller** (DWA) when obstacles are detected

Controller switching:

**`/run_dwa`** (service): called by the Decision Core to activate **DWA**  upon obstacle detection

**`/traffic_stop`** (service): used to stop the vehicle when a red traffic light is detected

DWA details:

Considers vehicle footprint: **`0.85 m`**  length, **` 0.4 m`** width

Generates collision-free local trajectories

Publishes DWA trajectory to **`/dwa_path`** for RViz visualization

Output:

Sends Ackermann steering commands via /ackermann_drive to the vehicle ( Arduino)

Reports goal completion via **`/dest_reached`** to the Decision Core

Result:

Ensures safe and adaptive vehicle control in dynamic environments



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
    obstacle_detection["Obstacle Detection"]:::grayEllipse


    odom -- "/odom" --> trajectory_control
    path_planning -- "/path_stage" --> trajectory_control
    obstacle_detection-- "/cost_map" --> trajectory_control
    trajectory_control -- "/dest_reached" --> decision_core

    decision_core -- "/run_dwa" --> trajectory_control
    decision_core -- "/traffic_stop" --> trajectory_control

    trajectory_control -- "/dwa_path" --> rviz
    trajectory_control -- "/ackermann_drive" --> arduino

    %% Ellipse shape class
    classDef ellipseClass rx:50, ry:25, stroke:#FFFFFF, stroke-width:2px, font-weight:bold;

    %% Cyan fill for trajectory_control
    classDef cyanEllipse fill:#00CED1, color:#000000, stroke:#000000, stroke-width:1.5px;

    %% Gray fill for others
    classDef grayEllipse fill:#D3D3D3, color:#000000, stroke:#000000, stroke-width:1.5px;

    %% Apply ellipse shape to all nodes
    class odom,path_planning,trajectory_control,decision_core,arduino,rviz,obstacle_detection ellipseClass;


```


    

## User story
**1.1)** **As a  trajectory control component, I want to generate local collision-free trajectories based on the current vehicle position, costmap, and global path,so that the ego-vehicle can avoid obstacles in real time while following the intended path**.

### Acceptance criterias

**1.1.1)** The trajectory control shall subscribe to /odom to get the real-time pose of the ego-vehicle.

**1.1.2)** The trajectory control component shall subscribe to /path_stage, using the global path to stay aligned with the high-level plan.

**1.1.3)** The trajectory control component shall subscribe to /cost_map,(OccupancyGrid message) receiving the local occupancy grid with updated obstacle information.

**1.1.4)** The trajectory control component shall use the DWA (Dynamic Window Approach) algorithm to choose a safe path that avoids obstacles and follows the global route.

**1.1.5)** The trajectory control component shall publish driving commands as: ackermann_msgs/AckermannDrive on the /ackermann_drive topic, which control the steering and speed of the ego-vehicle.

**1.1.6)** If no collision-free path is found, the vehicle shall safely stop and wait for a new valid path.

**1.1.7)** When no obstacle is detected in the local environment (based on /cost_map ), the Stanley controller shall be used to follow the global path published by the path planning

**1.1.8)** The trajectory_control component shall subscribe a /run_dwa service call (returns bool) to switch from the Stanley controller to the DWA controller, which will compute a local trajectory to avoid the obstacle using the cost map.

**1.1.9)** Once the obstacle is successfully avoided and the path ahead is clear, the system shall automatically switch back to the Stanley controller to resume following the global path.

**1.1.10)** Vehicle size for DWA is defined as :Vehicle Length :0.85 m
Vehicle Width :0.4 m

**1.1.11)** The trajectory_control component shall subscribe a /traffic_stop service call (returns bool) to stop the vehicle when a red traffic light is detected

**1.1.12)** The trajectory_control component shall publish the local trajectory generated by the DWA controller on the /dwa_path topic for visualization in RViz.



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
| `/traffic_stop`      | `std_srvs/srv/SetBool`    | When it's called with data=True, it means a red traffic light has been detected, so the car must stop.When it's False, the traffic light is green or clear, so the car can continue driving.|
| `/run_dwa`      | `std_srvs/srv/SetBool`    | When it's called with data=True, it means there's an obstacle ahead, so the system switches to the DWA controller to avoid it.When it's False, there’s no obstacle, and the system uses the Stanley controller to follow the path normally.|

## How DWA works 
The Dynamic Window Approach (DWA) is a local path planning algorithm used by autonomous vehicles to avoid obstacles in real time while following a global path.

 **What It Does**
DWA helps the robot decide the best steering and speed to avoid collisions and stay close to the desired route.

It works in short time windows, predicting several possible paths and picking the safest and most efficient one.

 **How It Works** (In Steps)
Get current state of the robot (position, speed, etc.).

Sample possible motion commands (different speeds and steering angles).

Simulate each motion for a short time to predict where the robot would go.

Check for collisions using the costmap (obstacle grid).

`Score the valid trajectories`:

How close it stays to the global path.

How smooth and fast it is.

How safe it is (no collisions).

Pick the best path and send it as a driving command.

Repeat this process constantly in real time.


**Flowchart**

<div style="transform: scale(0.2); transform-origin: top left;">
  <!-- Mermaid chart SVG output here -->

```mermaid
flowchart TD
    A[🚗 Start DWA] --> B[📍 Get current pose\nfrom /odom]
    B --> C[🗺️ Get global path\nfrom /path_stage]
    C --> D[🧱 Get local costmap\nfrom /cost_map]
    D --> E[⚙️ Generate velocity samples\nv, omega]
    E --> F[🔄 Simulate trajectories]
    F --> G[🛑 Check each trajectory\nfor collisions]
    G --> H[📊 Score valid trajectories - goal, clearance, speed]
    H --> I[✅ Select best trajectory]
    I --> J[📤 Send AckermannDrive\nto /ackermann_drive]
    J --> K{🚧 Obstacle avoided?}
    K -- Yes --> L[🔁 Switch back to\nStanley Controller]
    K -- No --> E

    %% Style: Ellipse shape and light gray fill for all nodes
    classDef ellipseClass fill:#D3D3D3,stroke:#000,stroke-width:1.0px;
    class A,B,C,D,E,F,G,H,I,J,K,L ellipseClass;


```
</div>


## Demonstration Videos

** Real-Time Vehicle Test in Model City**
This video shows the vehicle navigating in a real model city environment, performing global path tracking and local obstacle avoidance using live sensor inputs.

A 2D LiDAR is used to generate and continuously update an occupancy grid map in real time.

The updated map is published to the /cost_map topic and used by the DWA controller for local trajectory planning and obstacle avoidance.
🔗 [Watch Model City Test Video](https://drive.google.com/file/d/1VstA71hR1mnorJ0E2MHyukahgtEuqdJU/view?usp=sharing)

** RViz Visualization During Real-Time Test**
A screen recording of RViz during the live test, showing:

Global path from /path_stage

Local DWA-generated path on /dwa_path

Ego vehicle pose from /odom

Dynamic obstacle map from /cost_map
🔗 [Watch RViz Visualization Video](https://drive.google.com/file/d/12FfW2lQXRCQr4NMsKTm95D76w7uJwHlw/view?usp=sharing)

## Testing Insights
During development and testing, I evaluated the system's behavior by enabling the DWA (Dynamic Window Approach) controller to handle both global path following and local obstacle avoidance. The goal was to validate whether DWA could serve as a unified controller across all motion planning scenarios.

While the DWA controller performed well in generating safe, collision-free trajectories to avoid obstacles in real-time, I observed the following limitations:

 **DWA** is not well-suited for following long global paths. It often deviates from the intended trajectory over extended distances.

It also fails to accurately align the vehicle’s final heading (yaw) with the target pose, which is critical for precise maneuvers—such as final positioning at the school, hospital, or pickup points.

**As a result**, I concluded that the **Stanley** controller remains better suited for long-range global path tracking, while **DWA** should be exclusively used for short-term local obstacle avoidance when triggered by the Decision Core via **/run_dwa**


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


## License

This project is licensed under the **Apache 2.0 License** - see the [LICENSE](LICENSE) file for details.