#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from std_msgs.msg import Bool
# from custom_msg.msg import PathStage 
from ackermann_msgs.msg import AckermannDrive
from geometry_msgs.msg import PoseStamped, Quaternion
from tf_transformations import euler_from_quaternion
import numpy as np
import math
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from ament_index_python.packages import get_package_share_directory
import yaml
import os
import sys
from std_srvs.srv import SetBool, Trigger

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

        # Ackermann drive parameters & Stanley controller
        self.max_steer = controller_params['max_steer']
        self.max_velocity = controller_params['max_velocity']
        self.min_velocity = controller_params['min_velocity']
        self.threshold = controller_params['threshold']
        self.wheelbase = controller_params['wheelbase']
        self.k_gain = controller_params['k_gain']            
        
        
        # DWA Parameters
        self.robot_length = controller_params['robot_length']  # meters
        self.robot_width = controller_params['robot_width']    # meters
        self.predict_time = controller_params['predict_time']  # Prediction horizon
        self.dt = controller_params['dt']                      # Time step for prediction 
        self.v_res = controller_params['v_res']                # Velocity resolution for DWA sampling
        self.omega_res = controller_params['omega_res']        # Angular velocity resolution for DWA sampling
        
        #  set to 2 (Stanley) .
        self.declare_parameter('controller_mode', 2) # Default to Stanley
        self.default_mode = self.get_parameter('controller_mode').get_parameter_value().integer_value
        
        # Internal state variables
        self.cur_position = None
        self.last_waypoints = None
        self.current_index = 0
        self.is_final_dest = False # This flag needs to be set from PathStage msg if you use it
        self.run_dwa_override = False # New flag: True when /run_dwa service is called with true
        self.traffic_red_light = False # New flag: True when /traffic_red service is called with true
        self.cur_linear_velocities = None
        self.mode=2
        self.yaw = 0.0 # Current robot yaw in global frame
        
        # Costmap and emergency stop variables
        self.costmap = None
        self.costmap_info = None # Store info from OccupancyGrid to get origin, resolution etc.
        self.costmap_resolution = None
        self.costmap_origin = None
        
        # Timers
        self.create_timer(1.0 / 30.0, self.update_waypoint_index)
        self.create_timer(1.0 / 30.0, self.control_loop) # This timer calls the selected controller

 
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )
        
        # Subscribers
        self.subscription_odom = self.create_subscription(Odometry, '/odom', self.callbackOdom, 10)
        self.subscription_path = self.create_subscription(Path, '/path_stage', self.callbackPath, 10)
        self.subscription_cost_map = self.create_subscription(OccupancyGrid, '/cost_map', self.callback_cost_map,qos  )


        # Publishers
        self.publisher_cmd_ackermann = self.create_publisher(AckermannDrive,'/ackermann_drive',30)
        self.publisher_dest_reached = self.create_publisher(Bool,'/dest_reached',10)
        self.dwa_path_pub = self.create_publisher(Path, "/dwa_path", 10)

        # Services
        self.sev_run_dwa = self.create_service(Trigger, '/run_dwa', self.run_dwa_override_request)
        self.get_logger().info('run_dwa service is ready.')
 
        self.ser_traffic_red = self.create_service(SetBool, '/traffic_stop', self.traffic_stop_request)
        self.get_logger().info('traffic_red service is ready.')
 
 
        self.get_logger().info(f'Controller initialized. Default mode: {self.default_mode} (1=PP, 2=Stanley, 3=DWA)')
        if self.default_mode not in [1, 2, 3]:
            self.get_logger().error(f"Invalid default controller mode {self.default_mode}. Must be 1, 2, or 3.")
            rclpy.shutdown()
            sys.exit(1)
        
        # Initial controller mode setup (control_loop will manage switching)
        if self.mode == 1:
            self.get_logger().info('Pure pursuit initialized!')
            self.create_timer(1.0 / 30.0, self.pure_pursuit)
        elif self.mode == 2:
            self.get_logger().info('Stanley initialized! ')
            self.path_yaw = None
            self.create_timer(1.0 / 30.0, self.stanley_control)
        elif self.mode == 3:
            self.get_logger().info('DWA initialized!')
            self.create_timer(1.0 / 30.0, self.run_dwa)
        else:
            self.get_logger().error(f"Invalid controller mode {self.mode}")
            rclpy.shutdown()
            sys.exit(1)

    def callbackOdom(self, msg):
        self.cur_position = msg.pose.pose.position
        cur_orientation = msg.pose.pose.orientation
        self.cur_linear_velocities = msg.twist.twist.linear
        # Extract roll, pitch, yaw
        _, _, self.yaw = euler_from_quaternion([cur_orientation.x, cur_orientation.y, cur_orientation.z, cur_orientation.w])  
        
        
    def callbackPath(self, msg):
        #  msg is nav_msgs/Path
        waypoints = [(pose.pose.position.x, pose.pose.position.y) for pose in msg.poses]
        if waypoints == self.last_waypoints:
            self.get_logger().info(f'Same wp: {waypoints} received, ignored')
            return
        self.last_waypoints = waypoints
        # self.is_final_dest = msg.is_final_stage    # uncommet when using PathStage 
        self.current_index = 0
        self.get_logger().info(f'New path with {len(waypoints)} waypoints received.')
        
    def callback_cost_map(self, msg):
        self.costmap_info = msg.info
        self.costmap_resolution = msg.info.resolution
        self.costmap_origin = (msg.info.origin.position.x, msg.info.origin.position.y)
        width = msg.info.width
        height = msg.info.height
        data = np.array(msg.data).reshape((height, width))
        self.costmap = np.where(data > 50, 1, 0) # Convert values > 50 (occupied) to 1, others to 0

        
    def update_waypoint_index(self):
        if self.last_waypoints is None or self.cur_position is None:
            return

        if self.current_index >= len(self.last_waypoints):
            # Already at or past the end of the path
            msg = Bool()
            msg.data = True # Indicates destination reached
            self.publisher_dest_reached.publish(msg)
            self.last_waypoints = None # Clear path
            self.get_logger().info("End of path reached. Destination reached flag published.")
            return
            
        pose_x, pose_y = self.last_waypoints[self.current_index]
        dx = pose_x - self.cur_position.x
        dy = pose_y - self.cur_position.y
        dist = np.hypot(dx, dy)

        if dist <= self.threshold:
            self.current_index += 1
            self.get_logger().info(f"Reached waypoint {self.current_index}/{len(self.last_waypoints)} at ({pose_x:.2f}, {pose_y:.2f}). Distance remaining to next WP: {dist:.2f}")


    def find_closest_path_waypoint(self, current_x, current_y, current_yaw):
        """
        Finds the closest waypoint on the global path that is ahead of the robot.
        Used to re-align the current_index after a DWA maneuver.
        """
        if self.last_waypoints is None or not self.last_waypoints:
            return 0 # Default to the start if no waypoints

        min_distance = float('inf')
        best_index = self.current_index # Start searching from the current index forward

        # Search a window of waypoints ahead to find the most appropriate one
        # This helps in rejoining the path after deviations.
        search_end_index = min(len(self.last_waypoints), self.current_index + 20) # Search 20 waypoints ahead, adjust as needed

        for i in range(self.current_index, search_end_index):
            wp_x, wp_y = self.last_waypoints[i]
            
            dx = wp_x - current_x
            dy = wp_y - current_y
            distance = np.hypot(dx, dy)

            # Check if the waypoint is generally in front of the robot (within 90 degrees)
            angle_to_wp = math.atan2(dy, dx)
            angle_diff = abs(math.atan2(math.sin(angle_to_wp - current_yaw), math.cos(angle_to_wp - current_yaw)))

            if angle_diff < math.pi / 2: # Waypoint is generally in front of the robot
                if distance < min_distance:
                    min_distance = distance
                    best_index = i
        
        # If no suitable waypoint was found ahead in the search window, keep the current index.
        # This can happen if the robot is very far off path or at the very end.
        if best_index == self.current_index and min_distance == float('inf'):
            self.get_logger().warn("Could not find a suitable waypoint ahead on the path. Keeping current index.")
            
        return best_index

    def get_dwa_lookahead_goal(self, current_x, current_y):
        """
        Finds a lookahead point on the global path for DWA's local goal.
        This point is 'lookahead_distance_dwa' meters along the path from the robot's current position.
        """
        if self.last_waypoints is None or not self.last_waypoints:
            return None, None # No path available

        # Start searching from the current_index, as this is the most relevant part of the path
        # after the robot has potentially passed previous waypoints.
        path_segment_start_index = self.current_index

        # If we are at the very end of the path, the goal is the final waypoint
        if path_segment_start_index >= len(self.last_waypoints):
            return self.last_waypoints[-1] # Return the last waypoint as the goal

        # Iterate through path segments to find the lookahead point
        for i in range(path_segment_start_index, len(self.last_waypoints) - 1):
            p1_x, p1_y = self.last_waypoints[i]
            p2_x, p2_y = self.last_waypoints[i+1]

            segment_length = np.hypot(p2_x - p1_x, p2_y - p1_y)
            if segment_length == 0: # Avoid division by zero for identical points
                continue

            # Project robot's current position onto the segment (p1, p2)
            # Vector from p1 to robot
            v_robot_p1_x = current_x - p1_x
            v_robot_p1_y = current_y - p1_y
            
            # Vector from p1 to p2 (segment vector)
            v_p1_p2_x = p2_x - p1_x
            v_p1_p2_y = p2_y - p1_y

            dot_product = v_robot_p1_x * v_p1_p2_x + v_robot_p1_y * v_p1_p2_y
            
            # Parameter 't' along the segment [0, 1]
            t = dot_product / (segment_length**2)
            
            # Clamped t to ensure projection falls within the segment
            t = np.clip(t, 0.0, 1.0)

            # Closest point on the segment to the robot
            closest_x_on_segment = p1_x + t * v_p1_p2_x
            closest_y_on_segment = p1_y + t * v_p1_p2_y

            dist_from_robot_to_segment = np.hypot(current_x - closest_x_on_segment, current_y - closest_y_on_segment)

            # Now, find the point 'lookahead_distance_dwa' meters *along the path* from the robot's current position.
            # This is not just a straight line distance, but following the path segments.
            remaining_dist_on_segment = np.hypot(p2_x - closest_x_on_segment, p2_y - closest_y_on_segment)
            
            if dist_from_robot_to_segment <= self.lookahead_distance_dwa * 2: # If robot is somewhat close to this segment (adjust multiplier)
                # If the lookahead point falls within this segment
                if remaining_dist_on_segment >= self.lookahead_distance_dwa:
                    # Calculate the lookahead point on this segment
                    ratio = self.lookahead_distance_dwa / remaining_dist_on_segment
                    lookahead_x = closest_x_on_segment + ratio * (p2_x - closest_x_on_segment)
                    lookahead_y = closest_y_on_segment + ratio * (p2_y - closest_y_on_segment)
                    return lookahead_x, lookahead_y
                else:
                    # Lookahead point extends into next segment(s)
                    # Accumulate distance and continue to next segment
                    lookahead_remaining = self.lookahead_distance_dwa - remaining_dist_on_segment
                    for j in range(i + 1, len(self.last_waypoints) - 1):
                        p3_x, p3_y = self.last_waypoints[j]
                        p4_x, p4_y = self.last_waypoints[j+1]
                        segment_len = np.hypot(p4_x - p3_x, p4_y - p3_y)
                        if segment_len == 0: continue # Avoid division by zero
                        if lookahead_remaining <= segment_len:
                            ratio = lookahead_remaining / segment_len
                            lookahead_x = p3_x + ratio * (p4_x - p3_x)
                            lookahead_y = p3_y + ratio * (p4_y - p3_y)
                            return lookahead_x, lookahead_y
                        else:
                            lookahead_remaining -= segment_len
            
        # If the lookahead distance extends beyond the end of the path, or no suitable segment found
        # target the final waypoint.
        if self.last_waypoints:
            return self.last_waypoints[-1]
        return None, None # Should not happen if last_waypoints is checked
        

    def pure_pursuit(self):
        if self.last_waypoints is None or self.cur_position is None or self.current_index >= len(self.last_waypoints):
            self.get_logger().debug("Pure pursuit: No waypoints or current position, or end of path.")
            self.__pub_ackermann(0.0, 0.0, caller="Pure Pursuit (No WP)") # Stop
            return

        pose_x, pose_y = self.last_waypoints[self.current_index]
        dx = pose_x - self.cur_position.x
        dy = pose_y - self.cur_position.y
        dist = np.hypot(dx, dy)
        theta_lookahead = math.atan2(dy, dx)
        alpha = theta_lookahead - self.yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha)) # Normalize angle

        # Prevent division by zero if dist is very small (at waypoint)
        if dist < 0.1: # Small lookahead distance, effectively points at current location
            steering_angle = 0.0
        else:
            steering_angle = math.atan2(2 * self.wheelbase * math.sin(alpha), dist)

        self.get_logger().debug(f'Pure Pursuit: Target WP({pose_x:.2f}, {pose_y:.2f}), index {self.current_index}, dist:{dist:.2f}')
        self.__pub_ackermann(steering_angle, caller="Pure Pursuit")

    def stanley_control(self):
        if self.last_waypoints is None or self.cur_position is None: # Changed == None to is None for best practice
            self.__pub_ackermann(0.0, 0.0, caller="Stanley (No WP)") # Added for consistency
            return
        
        if self.current_index >= len(self.last_waypoints): # Added check for end of waypoints
            self.get_logger().debug("Stanley: End of waypoints reached.")
            self.__pub_ackermann(0.0, 0.0, caller="Stanley (End of Path)")
            return

        pose_x, pose_y = self.last_waypoints[self.current_index]

        # Vector from the front axle of the vehicle to the waypoint
        dx = pose_x - (self.cur_position.x + self.wheelbase *math.cos(self.yaw))
        dy = pose_y - (self.cur_position.y + self.wheelbase *math.sin(self.yaw))

        if self.current_index < len(self.last_waypoints) - 1:
            x0, y0 = self.last_waypoints[self.current_index]
            x1, y1 = self.last_waypoints[self.current_index + 1]
            self.path_yaw = math.atan2(y1 - y0, x1 - x0)
        else:
            self.path_yaw = self.yaw # Use current yaw if at last waypoint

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
        self.get_logger().info(f'Pose x:{closest_x:.2f}, y:{closest_y:.2f} at wp index {self.current_index}, heading error: {heading_error:.2f}, cte: {cross_track_error:.2f}, cross track steering:{cross_track_steering:.2f}')
        self.__pub_ackermann(steering_angle, caller="Stanley")



    def __pub_ackermann(self, steering_angle, velocity=None, caller="Unknown", override_stop=False): # Added override_stop
        msg = AckermannDrive()
        # REVERSING THE STEERING ANGLE AS REQUESTED:
        steering_angle_deg = np.clip(math.degrees(-steering_angle), -self.max_steer, self.max_steer)
        msg.steering_angle = steering_angle_deg
 
        calculated_velocity = velocity # Use provided velocity if not None
 
        if calculated_velocity is None:
            # Calculate speed based on steering angle if no velocity was provided
            normalized_steering = abs(steering_angle_deg) / self.max_steer
            calculated_velocity = self.max_velocity - (self.max_velocity - self.min_velocity) * normalized_steering
            # Ensure a minimum speed if not emergency stop, or if approaching goal, reduce speed.
            if calculated_velocity < self.min_velocity:
                calculated_velocity = self.min_velocity
        
        # Priority for stopping: traffic_red_light > emergency stop (within restricted region)
        if self.traffic_red_light or override_stop: # The new traffic light flag has highest priority for stopping
            msg.speed = 0.0
            self.get_logger().info(f"Applying forced stop speed 0.0 (called by {caller}, traffic_red_light: {self.traffic_red_light}, override_stop: {override_stop}).")
        else:
            msg.speed = calculated_velocity
            self.get_logger().debug(f"Publishing speed: {msg.speed:.2f} (normal operation, called by {caller})")
 
 
        self.publisher_cmd_ackermann.publish(msg)
        self.get_logger().info(f'Steering: {steering_angle_deg:.2f} deg, Speed: {msg.speed:.2f} (from {caller})')
    
    
    # Renamed service: emergency_stop -> run_dwa
    def run_dwa_override_request(self, request, response):
        #self.run_dwa_override = request.data
        msg = "DWA override activated (forcing DWA)" if self.run_dwa_override else "DWA override cleared (reverting to normal control)"
        response.message = msg
        response.success = True
        self.get_logger().info(msg)
        return response
 
    # New service: traffic_red
    def traffic_stop_request(self, request, response):
        # This service will now simply toggle the state of run_dwa_override
        # Each call flips the boolean.
        self.run_dwa_override = not self.run_dwa_override
        msg = "DWA override activated (forcing DWA)" if self.run_dwa_override else "DWA override cleared (reverting to normal control)"
        response.message = msg
        response.success = True
        self.get_logger().info(msg)
        return response
 
   
        
    def detect_obstacle_for_dwa_trigger(self):
        """
        A very simple obstacle detection for DWA trigger.
        Checks a small region directly in front of the robot in its base_link frame.
        """
        if self.costmap is None or self.costmap_info is None:
            return False

        # Define a small region in front of the robot in base_link coordinates
        # Example: a 0.5m x 0.5m box starting from the front of the robot's center
        check_x_min_bl = self.robot_length / 2.0  # From robot center to front
        check_x_max_bl = check_x_min_bl + 0.5     # 0.5m further
        check_y_min_bl = -0.25 # Half of 0.5m box width
        check_y_max_bl = 0.25

        grid_width_cells = self.costmap_info.width
        grid_height_cells = self.costmap_info.height
        costmap_res = self.costmap_resolution
        costmap_origin_x = self.costmap_origin[0] # This is the origin of the costmap in laser_frmae
        costmap_origin_y = self.costmap_origin[1] # This is the origin of the costmap in laser_frmae

        # IMPORTANT: If your costmap is truly in 'laser_frmae', these coordinates need to be
        # transformed from 'base_link' to 'laser_frmae' before being used with costmap_origin.
        # For now, I'm leaving it as is, but this is the point of failure if you don't reconfigure costmap to base_link.
        for x_bl_offset in np.arange(check_x_min_bl, check_x_max_bl, costmap_res):
            for y_bl_offset in np.arange(check_y_min_bl, check_y_max_bl, costmap_res):
                # Convert base_link offset directly to costmap grid coordinates
                gx = int((x_bl_offset - costmap_origin_x) / costmap_res)
                gy = int((y_bl_offset - costmap_origin_y) / costmap_res)

                if 0 <= gx < grid_width_cells and 0 <= gy < grid_height_cells:
                    # Check if the cell is occupied (1)
                    if self.costmap[gy, gx] == 1:
                        self.get_logger().info("Obstacle detected in forward region, triggering DWA.")
                        return True
        return False
        
        
    def run_dwa(self):
        if self.costmap is None or self.cur_position is None or self.cur_linear_velocities is None or self.costmap_info is None:
            self.get_logger().warn("DWA: Missing costmap, current position, or velocity info. Cannot run DWA.")
            self.__pub_ackermann(0.0, 0.0, caller="DWA (Init Fail)") # Stop the robot
            return
        if self.last_waypoints is None or self.current_index >= len(self.last_waypoints):
            self.get_logger().debug("DWA: No valid waypoints remaining. Stopping.")
            self.__pub_ackermann(0.0, 0.0, caller="DWA (No WP)") # Stop the robot
            return

        self.get_logger().info("######## DWA Running #######")

        # Current robot state in global frame
        current_x = self.cur_position.x
        current_y = self.cur_position.y
        current_yaw = self.yaw
        current_v = np.hypot(self.cur_linear_velocities.x, self.cur_linear_velocities.y)
        # Assuming current angular velocity from odometry, or assume 0 for simplicity if not directly available
        # If your Odometry message has angular.z in twist, use it:
        # current_omega = self.cur_linear_velocities.angular.z 
        current_omega = 0.0 # Placeholder if angular velocity not directly available

        best_score = -np.inf
        best_traj = None
        best_cmd = None

        # Determine the DWA's local lookahead goal from the global path
        goal_x, goal_y = self.get_dwa_lookahead_goal(current_x, current_y)
        if goal_x is None: # Fallback if no valid lookahead goal found
            goal_x, goal_y = self.last_waypoints[self.current_index] # Use current waypoint as fallback
            self.get_logger().warn("DWA: No lookahead goal found, falling back to current waypoint.")


        # Dynamic Window Approach - Velocity and Angular Velocity Sampling
        # Consider min_v and max_v from parameters, and also current_v and max_accel
        # For omega, consider max_steer angle limits
        
        for v_sample in np.arange(self.min_velocity, self.max_velocity + self.v_res, self.v_res):
            # Calculate max omega based on max_steer for Ackermann
            # omega = v * tan(steer) / L
            max_omega_for_v = v_sample * math.tan(math.radians(self.max_steer)) / self.wheelbase
            
            # Clamp the omega sampling range to robot's capabilities and current angular velocity
            # Assuming max_omega_for_v and fixed max_angular_velocity (e.g., 1.5 rad/s)
            omega_min_actual = max(-1.5, -max_omega_for_v) # -1.5 is a generic max angular velocity, adjust as needed
            omega_max_actual = min(1.5, max_omega_for_v) # 1.5 is a generic max angular velocity, adjust as needed

            for omega_sample in np.arange(omega_min_actual, omega_max_actual + self.omega_res, self.omega_res):
                traj = []
                # Start prediction from the current global pose
                px_global, py_global, pyaw_global = current_x, current_y, current_yaw 
                collision = False

                for _ in np.arange(0, self.predict_time, self.dt):
                    # Simulate movement in global frame
                    px_global += v_sample * math.cos(pyaw_global) * self.dt
                    py_global += v_sample * math.sin(pyaw_global) * self.dt
                    pyaw_global += omega_sample * self.dt
                    traj.append((px_global, py_global, pyaw_global))

                    # Transform predicted global pose to current base_link frame
                    # This is because the /cost_map is defined relative to the CURRENT base_link.
                    dx_relative_to_current_origin = px_global - current_x
                    dy_relative_to_current_origin = py_global - current_y

                    # Rotate this translated point by negative of current robot's yaw
                    # This aligns it with the base_link's orientation (which is 0 yaw in its own frame)
                    cos_neg_current_yaw = math.cos(-current_yaw)
                    sin_neg_current_yaw = math.sin(-current_yaw)

                    px_local_to_base_link = dx_relative_to_current_origin * cos_neg_current_yaw - dy_relative_to_current_origin * sin_neg_current_yaw
                    py_local_to_base_link = dx_relative_to_current_origin * sin_neg_current_yaw + dy_relative_to_current_origin * cos_neg_current_yaw
                    
                    # Yaw of the predicted robot relative to the current base_link's yaw
                    pyaw_local_to_base_link = pyaw_global - current_yaw

                    # Check collision using local costmap coordinates
                    # IMPORTANT: If costmap is in 'laser_frmae', this needs a TF transform!
                    if self.check_collision(px_local_to_base_link, py_local_to_base_link, pyaw_local_to_base_link):
                        collision = True
                        break # Collision detected for this trajectory
                
                if collision:
                    # self.get_logger().debug(f"Trajectory v={v_sample:.2f}, omega={omega_sample:.2f} caused collision.")
                    continue # Skip to next sample if collision occurred

                if not traj: # If prediction time was too short or some other issue
                    continue

                # --- Scoring Function ---
                # 1. Goal Reaching Cost (distance to goal) - Minimize
                last_px, last_py, last_pyaw = traj[-1]
                dist_to_goal = np.hypot(goal_x - last_px, goal_y - last_py)
                
                # 2. Heading Cost (alignment with goal direction) - Minimize
                goal_heading = math.atan2(goal_y - last_py, goal_x - last_px)
                heading_diff = abs(math.atan2(math.sin(goal_heading - last_pyaw), math.cos(goal_heading - last_pyaw)))

                # 3. Velocity Cost (reward higher velocity) - Maximize
                velocity_cost = v_sample # Reward forward progress

                # 4. Obstacle Clearance Cost (distance to nearest obstacle in trajectory) - Maximize
                # This is more complex and requires iterating over the trajectory points and the costmap
                # For simplicity, we assume check_collision implicitly handles this by discarding colliding paths.
                # A more advanced DWA would add a penalty based on proximity to obstacles for non-colliding paths.
                
                # Combine scores (adjust weights as needed)
                # Lower dist_to_goal and heading_diff are better, higher velocity_cost is better.
                # Use negative signs for costs that need to be minimized.
                score = - dist_to_goal * 1.0 - heading_diff * 0.5 + velocity_cost * 1.0 
                
                # Add a small penalty for sharp turns if desired, or prefer straight lines
                # score -= abs(omega_sample) * 0.1 

                if score > best_score:
                    best_score = score
                    best_traj = traj
                    best_cmd = (v_sample, omega_sample)
        
        if best_cmd is None or best_traj is None:
            self.get_logger().warn("DWA failed: No valid trajectory found. Stopping robot.")
            # If no valid trajectory, send a stop command
            self.__pub_ackermann(0.0, 0.0, caller="DWA (No Best Cmd)") 
            return

        # Calculate steering angle from angular velocity and linear velocity
        # steer = atan2(omega * wheelbase, v)
        # Handle division by zero if best_cmd[0] (velocity) is zero
        if best_cmd[0] != 0:
            steering_angle_rad = math.atan2(best_cmd[1] * self.wheelbase, best_cmd[0])
        else:
            steering_angle_rad = 0.0 # If velocity is zero, steering doesn't matter or can be zeroed

        self.get_logger().info(f"DWA succeeded: Best score: {best_score:.2f}, cmd v={best_cmd[0]:.2f}, omega={best_cmd[1]:.2f}")
        self.get_logger().info(f"DWA: Steering {math.degrees(steering_angle_rad):.2f} deg, Speed {best_cmd[0]:.2f}")
        
        self.__pub_ackermann(steering_angle_rad, best_cmd[0], caller="DWA")
        self.publish_dwa_path(best_traj)

        
        
    def check_collision(self, x_local, y_local, yaw_local):
        """
        Checks for collision of the robot's footprint with the local costmap.
        x_local, y_local, yaw_local are coordinates and yaw of the predicted robot pose
        RELATIVE TO THE CURRENT base_link.
        """
        if self.costmap is None or self.costmap_info is None:
            return False

        half_length = self.robot_length / 2.0
        half_width = self.robot_width / 2.0

        # Robot corners in the robot's predicted local frame (relative to its own center)
        corners_robot_frame = np.array([
            [ half_length,  half_width],
            [ half_length, -half_width],
            [-half_length, -half_width],
            [-half_length,  half_width]
        ])

        # Rotation matrix for the predicted yaw_local (angle of predicted robot relative to current base_link)
        cos_yaw_local = math.cos(yaw_local)
        sin_yaw_local = math.sin(yaw_local)
        rot_local = np.array([
            [cos_yaw_local, -sin_yaw_local],
            [sin_yaw_local,  cos_yaw_local]
        ])

        # Transform corners from robot's predicted local frame to current base_link frame
        # (x_local, y_local) is the center of the predicted robot pose IN base_link frame
        transformed_corners_in_base_link_frame = (rot_local @ corners_robot_frame.T).T + np.array([x_local, y_local])

        grid_width_cells = self.costmap_info.width
        grid_height_cells = self.costmap_info.height
        costmap_res = self.costmap_resolution
        costmap_origin_x = self.costmap_origin[0] # This is the origin of the costmap in laser_frmae
        costmap_origin_y = self.costmap_origin[1] # This is the origin of the costmap in laser_frmae
        
        # IMPORTANT: If costmap is in 'laser_frmae', transformed_corners_in_base_link_frame
        # needs to be transformed to 'laser_frmae' before mapping to grid.
        # This current logic assumes transformed_corners_in_base_link_frame is already in the costmap's frame.
        # For now, I'm leaving it as is, but this is the point of failure if you don't reconfigure costmap to base_link.
        for cx_bl, cy_bl in transformed_corners_in_base_link_frame:
            # Convert base_link coordinates (cx_bl, cy_bl) to grid coordinates (gx, gy)
            # using the costmap's origin and resolution.
            # The costmap origin is the bottom-left corner of the grid in laser_frmae.
            gx = int((cx_bl - costmap_origin_x) / costmap_res)
            gy = int((cy_bl - costmap_origin_y) / costmap_res)

            # Check if the grid coordinates are within the costmap bounds
            if 0 <= gx < grid_width_cells and 0 <= gy < grid_height_cells:
                # Access costmap data as costmap[row, column] which corresponds to [gy, gx]
                if self.costmap[gy, gx] == 1: # Check if the cell is occupied (1)
                    # self.get_logger().debug(f"Collision at local_base_link ({cx_bl:.2f}, {cy_bl:.2f}), grid ({gx}, {gy}) - Occupied cell")
                    return True  # Obstacle at corner
            else:
                # If the predicted point goes outside the bounds of the local costmap,
                # it's usually treated as a collision or "unknown" for safety.
                # This ensures the robot stays within the known area of the costmap.
                # self.get_logger().debug(f"Trajectory out of bounds at local_base_link ({cx_bl:.2f}, {cy_bl:.2f})")
                return True # Out of bounds is treated as collision

        return False  # No collisions

        
    
   
    
    def publish_dwa_path(self, trajectory):
        if not trajectory:
            self.get_logger().debug("DWA: No trajectory to publish or print.")
            return

        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = "map" # This is already set to "map"
        
        # Print the path points
        self.get_logger().info("DWA Generated Path:")
        for i, state in enumerate(trajectory):
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = state[0]  # x
            pose.pose.position.y = state[1]  # y
            pose.pose.position.z = 0.0 # Assuming 2D motion
            
            # Convert yaw to quaternion for PoseStamped
            quaternion = self.yaw_to_quaternion(state[2])
            pose.pose.orientation = quaternion
            path_msg.poses.append(pose)
            
            # Print each point
            self.get_logger().info(f"  Point {i}: x={state[0]:.2f}, y={state[1]:.2f}, yaw={math.degrees(state[2]):.2f} deg")

        self.dwa_path_pub.publish(path_msg)

    def yaw_to_quaternion(self, yaw):
        """Converts a yaw angle to a Quaternion message."""
        quaternion = Quaternion()
        quaternion.x = 0.0
        quaternion.y = 0.0
        quaternion.z = math.sin(yaw / 2.0)
        quaternion.w = math.cos(yaw / 2.0)
        return quaternion
                           
    
        
    def control_loop(self):
        # Highest priority check: Traffic Red Light
        if self.traffic_red_light:
            self.get_logger().info("Traffic light is RED. Car stopped.")
            self.__pub_ackermann(0.0, 0.0, caller="Traffic Red Light", override_stop=True)
            return # Stop and exit immediately
 
        # Essential checks for data availability
        if self.cur_position is None or self.last_waypoints is None or not self.last_waypoints:
            self.get_logger().debug("Control loop: No current position or waypoints yet received. Stopping.")
            self.__pub_ackermann(0.0, 0.0, caller="Control Loop (No Data)", override_stop=True)
            return
 
        if self.current_index >= len(self.last_waypoints):
            self.get_logger().debug("Control loop: End of path, stopping.")
            self.__pub_ackermann(0.0, 0.0, caller="Control Loop (End Path)", override_stop=True)
            return
 
        previous_mode = self.mode # Store the mode before potential change
 
        # Determine the effective controller mode for this loop iteration
        effective_mode = self.mode # Default to the configured mode
 
        # Check for conditions that override the default mode to DWA
        obstacle_detected = self.detect_obstacle_for_dwa_trigger()
 
        if self.run_dwa_override:
            self.get_logger().info("Emergency Stop active. Forcing DWA.")
            effective_mode = 3
        elif obstacle_detected:
            self.get_logger().warn("Obstacle detected. Forcing DWA.")
            effective_mode = 3
        if self.cur_position is not None:
            if self.cur_position.x < 2.0 and self.cur_position.y > 0.0:
                self.get_logger().debug("Robot in restricted region (X < 2.0, Y > 0.0).")
                self.mode = 2
                effective_mode=2
                self.get_logger().debug("Calling Stanley controller.")
                self.stanley_control()
 
 
 
        # Log mode changes only when they actually happen
        if effective_mode == 3 and previous_mode != 3:
            self.get_logger().warn("Switching to DWA controller due to override.")
        elif effective_mode != 3 and previous_mode == 3:
            # ONLY when switching *back* from DWA to a path following controller
            self.get_logger().info("No override active. Switching back from DWA.")
            if self.cur_position is not None and self.last_waypoints is not None:
                # Re-evaluate the current_index to find the closest valid waypoint on the path
                # after the DWA maneuver.
                new_current_index = self.find_closest_path_waypoint(
                    self.cur_position.x, self.cur_position.y, self.yaw
                )
                if new_current_index != self.current_index:
                    self.get_logger().info(f"Re-evaluating waypoint index after DWA. Old: {self.current_index}, New: {new_current_index}")
                    self.current_index = new_current_index
            else:
                self.get_logger().warn("Cannot re-evaluate waypoint index: Missing robot pose or path.")
            
        # Update the actual mode for the next iteration (important for persistent changes)
        self.mode = effective_mode
        self.get_logger().debug(f"Executing controller for mode: {self.mode}")
 
        # Execute the chosen controller
        if self.mode == 1:
            self.get_logger().debug("Calling Pure Pursuit controller.")
            self.pure_pursuit()
        elif self.mode == 2:
            self.get_logger().debug("Calling Stanley controller.")
            self.stanley_control()
        elif self.mode == 3:
            self.get_logger().debug("Calling DWA controller.")
            self.run_dwa()
        else:
            self.get_logger().error(f"Unknown controller mode: {self.mode}. Stopping robot.")
            self.__pub_ackermann(0.0, 0.0, caller="Unknown Mode")
        
        self.get_logger().debug("Control loop iteration finished.")
       
def main(args=None):
    rclpy.init(args=args)
    control_node = Control()
    rclpy.spin(control_node)
    control_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
