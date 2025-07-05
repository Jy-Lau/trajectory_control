#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from custom_msg.msg import PathStage
from ackermann_msgs.msg import AckermannDrive
from tf_transformations import euler_from_quaternion
import numpy as np
import math
from ament_index_python.packages import get_package_share_directory
import yaml
import os
import sys
from std_srvs.srv import SetBool

class Control(Node):

    def __init__(self):
        super().__init__('control')
        self.get_logger().info(f"Control ... ")
        package_path = get_package_share_directory('trajectory_control')
        yaml_file = os.path.join(package_path, 'config', 'controller_params.yaml')
        try:
            with open(yaml_file, 'r') as f:
                controller_params = yaml.safe_load(f)
        except FileNotFoundError:
            self.get_logger().error(f"Error: File not found at {yaml_file}")
            rclpy.shutdown()
            sys.exit(1)

        # Ackermann drive parameters
        self.min_velocity = controller_params['min_velocity']
        self.max_velocity = controller_params['max_velocity']
        max_steer_deg = controller_params['max_steer']
        self.max_steer = math.radians(max_steer_deg)
        self.threshold = controller_params['threshold']
        self.wheelbase = controller_params['wheelbase']
        self.k_gain = controller_params['k_gain']
        
        # DWA params
        self.max_accel = controller_params['max_accel']
        self.max_decel = controller_params['max_decel']
        self.dwa_max_speed = controller_params['max_speed']
        self.dwa_min_speed = controller_params['min_speed']
        self.velocity_samples = controller_params['velocity_samples']
        self.steer_samples = controller_params['steer_samples']
        self.dt = controller_params['dt']
        self.predict_time = controller_params['predict_time']
        self.obstacle_inflation_radius = controller_params['obstacle_inflation_radius'] 
        

        # Waypoint tracking parameters 
        self.cur_position = None
        self.cur_yaw = 0.0
        self.cur_linear_vel = 0.0
        self.last_waypoints = None
        self.current_index = 0 
        self.is_final_dest = False
        self.emergency_stop = False
        
        # Path yaw for Stanley
        self.path_yaw = None

        # Costmap
        self.costmap = None
        self.costmap_info = None

        # Control mode: 'stanley' , 'dwa' or 'Pure pursuit'
        #BUT NOW WE USING STANLY AND DWA ONLY 
        #SO THE MAIN CONTROLLER IS STANLY NAD SWITCH TO DWA JUST TO AVOID OBSTECLE
        self.control_mode = 'stanley'
        
        
        # Subscribers
        self.subscription_odom = self.create_subscription(Odometry, '/odom', self.callbackOdom, 10)
        self.subscription_path = self.create_subscription(PathStage, '/path_stage', self.callbackPath, 10)
        self.create_subscription(OccupancyGrid, '/cost_map', self.callback_costmap, 10)

        # Publishers
        self.publisher_cmd_ackermann = self.create_publisher(AckermannDrive,'/ackermann_drive',30)
        self.publisher_dest_reached = self.create_publisher(Bool,'/dest_reached',10)

        # Emergency stop service
        self.srv = self.create_service(SetBool, '/emergency_stop', self.emergency_stop_request)
        self.get_logger().info('emergency_stop service is ready.')

    def callbackOdom(self, msg):
        self.cur_position = msg.pose.pose.position
        cur_orientation = msg.pose.pose.orientation
        self.cur_linear_velocities = msg.twist.twist.linear
        _, _, self.yaw = euler_from_quaternion([cur_orientation.x, cur_orientation.y, cur_orientation.z, cur_orientation.w])  # Extract roll, pitch, yaw
        self.get_logger().debug(f'Ego-vehicle - Position: (x: {self.cur_position.x}, y: {self.cur_position.y}, z: {self.cur_position.z})')
        self.get_logger().debug(f'Ego-vehicle - Orientation: (x: {cur_orientation.x}, y: {cur_orientation.y}, z: {cur_orientation.z}, w: {cur_orientation.w})')
    # Timers
    self.create_timer(1.0 / 30.0, self.control_loop)
    self.create_timer(1.0 / 30.0, self.update_waypoint_index)
        
    def callbackPath(self, msg):
        waypoints = [(pose.pose.position.x, pose.pose.position.y) for pose in msg.poses]
        if waypoints == self.last_waypoints:
            self.get_logger().info(f'Same wp: {waypoints} received, ignored')
            return
        self.last_waypoints = waypoints
        self.is_final_dest=msg.is_final_stage
        self.current_index = 0
    def callback_costmap(self, msg: OccupancyGrid):
        self.costmap = np.array(msg.data).reshape((msg.info.height, msg.info.width))
        self.costmap_info = msg.info
    def update_waypoint_index(self):
        if self.last_waypoints ==None or self.cur_position ==None:
            return
        pose_x, pose_y = self.last_waypoints[self.current_index]
        dx = pose_x - self.cur_position.x
        dy = pose_y - self.cur_position.y
        dist = np.hypot(dx, dy)
        if dist <= self.threshold:
            self.current_index += 1
            self.get_logger().info(f"Reached wp {self.current_index}: {dx}, {dy}")
        if self.current_index >= len(self.last_waypoints):
            msg = Bool()
            msg.data = self.is_final_dest
            self.publisher_dest_reached.publish(msg) # reply to decision core whether it is final dest
            self.last_waypoints = None
            return

    def pure_pursuit(self):
        if self.last_waypoints == None or self.cur_position == None:
            return
        pose_x, pose_y =self.last_waypoints[self.current_index]
        dx = pose_x - self.cur_position.x
        dy = pose_y - self.cur_position.y
        dist = np.hypot(dx, dy) # distance from ego-vehicle to waypoint act as distance to steering angle equation (low value resulting aggresive steering turn vice versa)
        theta_lookahead = math.atan2(dy, dx)
        alpha = theta_lookahead - self.yaw # angle difference between lookahead point and current vehicle's yaw angle
        alpha = math.atan2(math.sin(alpha), math.cos(alpha)) # normalize
        steering_angle = math.atan2(2 * self.wheelbase * math.sin(alpha), dist)
        self.get_logger().info(f'Pose x:{pose_x}, y:{pose_y} at wpint index {self.current_index}, dist:{dist}')
        self.__pub_ackermann(steering_angle)

    def stanley_control(self):
        if self.last_waypoints == None or self.cur_position == None:
            return
        pose_x, pose_y = self.last_waypoints[self.current_index]

        # Vector from the front axle of the vehicle to the waypoint
        dx = pose_x - (self.cur_position.x + self.wheelbase *math.cos(self.yaw))
        dy = pose_y - (self.cur_position.y + self.wheelbase *math.sin(self.yaw))

        if self.current_index < len(self.last_waypoints) - 1:
            x0, y0 = self.last_waypoints[self.current_index]
            x1, y1 = self.last_waypoints[self.current_index + 1]
            self.path_yaw = math.atan2(y1 - y0, x1 - x0)

        # Heading error
        alpha= self.path_yaw - self.yaw
        heading_error = math.atan2(math.sin(alpha), math.cos(alpha))

        #Cross track error
        path_vec = np.array([math.cos(self.path_yaw), math.sin(self.path_yaw)])
        pos_vec = np.array([dx, dy])
        cross_track_error = np.cross(path_vec, pos_vec) # Positive cte means vehicle is on the left side of the path

        # Current velocity magnitude
        speed = np.hypot(self.cur_linear_velocities.x, self.cur_linear_velocities.y)
        if speed <= 0.2:  # Prevent division by near-zero at standstill
            speed = 0.2

        # Stanley control law
        cross_track_steering = np.arctan2(self.k_gain * cross_track_error, speed)
        steering_angle = heading_error + cross_track_steering
        steering_angle = math.atan2(math.sin(steering_angle), math.cos(steering_angle))

        closest_x, closest_y = self.last_waypoints[self.current_index]
        self.get_logger().info(f'Pose x:{closest_x}, y:{closest_y} at wp index {self.current_index}, heading error: {heading_error}, cte: {cross_track_error}, cross track steering:{cross_track_steering}')
        self.__pub_ackermann(steering_angle)

    def __pub_ackermann(self, steering_angle): #Negative: turn left; Positive: turn right
        msg = AckermannDrive()
        # Stanley and pure pursuit calculates vector from ego vehicle to the waypoint, hence it will gives positive steering angle if waypoint is at the left of the vehicle,
        # but the controller takes negative steering angle as left turn, hence we need to reverse the sign
        steering_angle_deg = np.clip(math.degrees(-steering_angle), -self.max_steer, self.max_steer) 
        msg.steering_angle = steering_angle_deg
        normalized_steering = abs(steering_angle_deg) / self.max_steer
        speed = self.max_velocity - (self.max_velocity - self.min_velocity) * normalized_steering
        speed = 0.0 if self.emergency_stop else speed
        msg.speed = speed
        self.publisher_cmd_ackermann.publish(msg)
        self.get_logger().info(f'Steering angle: {steering_angle_deg}, Velocity: {speed}')
     
     
     
   
    def dwa_control(self):
        """
        Dynamic Window Approach local planner.
        Returns True if found a valid command, False otherwise.
        """
        # Predict possible velocities and steering commands
        best_score = float('-inf')
        best_cmd = None

        v_samples = np.linspace(self.dwa_min_speed, self.dwa_max_speed, self.velocity_samples)
        steer_samples = np.linspace(-self.max_steer, self.max_steer, self.steer_samples)

        # For each candidate control command, simulate trajectory and score it
        for v in v_samples:
            for steer in steer_samples:
                traj = self.simulate_trajectory(v, steer)
                if not self.is_trajectory_collision_free(traj):
                    continue

                # Score trajectory: combine heading to goal, speed, clearance etc.
                heading_score = self.evaluate_heading(traj)
                speed_score = v / self.dwa_max_speed
                clearance_score = self.evaluate_clearance(traj)

                total_score = 0.6 * heading_score + 0.2 * speed_score + 0.2 * clearance_score

                if total_score > best_score:
                    best_score = total_score
                    best_cmd = (v, steer)

        if best_cmd is None:
            return False

        # Publish best command
        cmd = AckermannDrive()
        cmd.speed = best_cmd[0]
        cmd.steering_angle = best_cmd[1]
        self.publisher_cmd_ackermann.publish(cmd)
        return True
    def simulate_trajectory(self, v, steer):
        """
        Simulate trajectory from current state using Ackermann bicycle model.
        Returns list of (x, y, yaw) tuples.
        """
        x = self.cur_position.x
        y = self.cur_position.y
        yaw = self.cur_yaw
        traj = []
        dt = self.dt

        for _ in np.arange(0, self.predict_time, dt):
            traj.append((x, y, yaw))
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            yaw += v / self.wheelbase * math.tan(steer) * dt
        return traj

    def is_trajectory_collision_free(self, traj):
        """
        Check if trajectory collides with obstacles in costmap.
        """
        if self.costmap is None or self.costmap_info is None:
            return True  # No costmap, assume free

        height, width = self.costmap.shape

        for x, y, _ in traj:
            map_x = int((x - self.costmap_info.origin.position.x) / self.costmap_info.resolution)
            map_y = int((y - self.costmap_info.origin.position.y) / self.costmap_info.resolution)

            if map_x < 0 or map_x >= width or map_y < 0 or map_y >= height:
                return False  # outside map bounds = collision

            if self.costmap[map_y, map_x] >= 50:
                return False

        return True

    def evaluate_heading(self, traj):
        """
        Score trajectory by heading toward final waypoint.
        """
        if self.last_waypoints is None or self.current_index >= len(self.last_waypoints):
            return 0.0
        goal_x, goal_y = self.last_waypoints[self.current_index]
        last_x, last_y, _ = traj[-1]
        heading_to_goal = math.atan2(goal_y - last_y, goal_x - last_x)
        _, _, final_yaw = traj[-1]
        heading_diff = abs(heading_to_goal - final_yaw)
        heading_diff = min(heading_diff, 2 * math.pi - heading_diff)
        return 1.0 - heading_diff / math.pi  # Normalize between 0 and 1


    def evaluate_clearance(self, traj):
        """
    Score trajectory by clearance from obstacles (higher better).
    Here we approximate by minimum distance to obstacles along trajectory.
         """
        if self.costmap is None or self.costmap_info is None:
            return 1.0  # Best clearance if no map

        min_dist = float('inf')
        for x, y, _ in traj:
            map_x = int((x - self.costmap_info.origin.position.x) / self.costmap_info.resolution)
            map_y = int((y - self.costmap_info.origin.position.y) / self.costmap_info.resolution)

            if 0 <= map_x < self.costmap_info.width and 0 <= map_y < self.costmap_info.height:
                if self.costmap[map_y][map_x] >= 50:
                    return 0.0  # Collides, no clearance
                else:
                    # Check neighborhood cells for obstacles to approximate clearance
                    for dx in [-1, 0, 1]:
                        for dy in [-1, 0, 1]:
                            nx, ny = map_x + dx, map_y + dy
                            if 0 <= nx < self.costmap_info.width and 0 <= ny < self.costmap_info.height:
                                if self.costmap[ny][nx] >= 50:
                                    # Compute Euclidean distance from traj point to obstacle cell center
                                    obs_x = self.costmap_info.origin.position.x + (nx + 0.5) * self.costmap_info.resolution
                                    obs_y = self.costmap_info.origin.position.y + (ny + 0.5) * self.costmap_info.resolution
                                    dist = math.hypot(x - obs_x, y - obs_y)
                                    if dist < min_dist:
                                        min_dist = dist
    # Normalize clearance score: set a max distance threshold for scoring (e.g. 3 meters)
        max_dist = 3.0
        clearance_score = min(min_dist / max_dist, 1.0)
        return clearance_score


    def publish_stop(self):
        cmd = AckermannDrive()
        cmd.speed = 0.0
        cmd.steering_angle = 0.0
        self.publisher_cmd_ackermann.publish(cmd)                
    def emergency_stop_request(self, request, response):
        self.emergency_stop = request.data
        msg = "Emergency stop activated" if self.emergency_stop else "Emergency stop cleared"
        response.message = msg
        response.success = True
        self.get_logger().info(msg)
        return response
     def control_loop(self):
        if self.emergency_stop:
            self.publish_stop()
            obstacle_detected = self.detect_obstacles()
            if self.control_mode != 'dwa':
                self.get_logger().info('Obstacle detected! Switching to DWA.')
            self.control_mode = 'dwa'
            success = self.dwa_control()
            if not success:
                self.get_logger().warn('No collision-free path found by DWA, stopping vehicle.')
                self.publish_stop()
        else:
            if self.control_mode != 'stanley':
                self.get_logger().info('Path clear, switching back to Stanley.')
            self.control_mode = 'stanley'
            self.stanley_control()
            
            # After stopping, switch to DWA mode to avoid obstacle

        if self.cur_position is None or self.last_waypoints is None or self.current_index >= len(self.last_waypoints):
            return  

def main(args=None):
    rclpy.init(args=args)
    node = Control()
    try:
        rclpy.spin(node)  # Keep the node running
    except KeyboardInterrupt:
        node.get_logger().info('Node stopped cleanly')
    except Exception as e:
        node.get_logger().error(f'Error: {e}')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
