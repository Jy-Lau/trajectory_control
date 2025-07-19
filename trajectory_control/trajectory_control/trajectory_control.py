#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from custom_msg.msg import PathStage
from ackermann_msgs.msg import AckermannDrive
from tf_transformations import euler_from_quaternion
import numpy as np
from nav_msgs.msg import Odometry, OccupancyGrid
rom nav_msgs.msg import Odometry , Path
import math
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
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
        # Load robot dimensions (rectangle shape)['robot_width']
        self.robot_length = controller_params['robot_length']  # meters
        self.robot_width = controller_params['robot_width']    # meters
        
        self.max_accel = controller_params['max_accel']
        self.max_decel = controller_params['max_decel']
        self.dwa_max_speed = controller_params['max_speed']
        self.dwa_min_speed = controller_params['min_speed']
        self.velocity_samples = controller_params['velocity_samples']
        self.steer_samples = controller_params['steer_samples']
        self.dt = controller_params['dt']
        self.predict_time = controller_params['predict_time']
        self.v_res=controller_params['v_res']
        self.omega_res=controller_params['omega_res']
        
        

        self.declare_parameter('controller_mode', 2)
        self.mode = self.get_parameter('controller_mode').get_parameter_value().integer_value
        self.wheelbase = controller_params['wheelbase']
        self.dwa_flag=False
        self.path_points=None
        self.cur_position = None
        self.last_waypoints = None
        self.current_index = 0
        self.costmap = None
        self.is_final_dest = False
        self.cur_linear_velocities = None
        self.yaw = 0.0
        self.create_timer(1.0 / 30.0, self.update_waypoint_index)
        self.create_timer(1.0 / 30.0, self.control_loop)
 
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

        # Emergency stop service
        self.srv = self.create_service(SetBool, '/emergency_stop', self.emergency_stop_request)
        self.get_logger().info('emergency_stop service is ready.')
        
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
        #self.is_final_dest=msg.is_final_stage
        self.current_index = 0
        
    def callback_cost_map(self, msg):
        self.costmap_info = msg.info
        self.costmap_resolution = msg.info.resolution
        self.costmap_origin = (msg.info.origin.position.x, msg.info.origin.position.y)
        width = msg.info.width
        height = msg.info.height
        data = np.array(msg.data).reshape((height, width))
        self.costmap = np.where(data > 50, 1, 0)
        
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

    def __pub_ackermann(self, steering_angle, velocity=None):
        msg = AckermannDrive()
        steering_angle_deg = np.clip(math.degrees(-steering_angle), -self.max_steer, self.max_steer)
        msg.steering_angle = steering_angle_deg
 
        if velocity is None:
            normalized_steering = abs(steering_angle_deg) / self.max_steer
            velocity = self.max_velocity - (self.max_velocity - self.min_velocity) * normalized_steering
 
        msg.speed = 0.0 if self.emergency_stop else velocity
        self.publisher_cmd_ackermann.publish(msg)
        self.get_logger().info(f'Steering: {steering_angle_deg:.2f} deg, Speed: {msg.speed:.2f}')
     
     
     
   
    def run_dwa(self):
        if self.costmap is None or self.cur_position is None or self.cur_linear_velocities is None:
            return
        if self.last_waypoints is None or self.current_index >= len(self.last_waypoints):
            return
 
        self.get_logger().info("######## DWA #######")
 
        # State: [x, y, yaw, v, omega]
        x = self.cur_position.x
        y = self.cur_position.y
        yaw = self.yaw
        v = np.hypot(self.cur_linear_velocities.x, self.cur_linear_velocities.y)
        omega = 0.0
 
        best_score = -np.inf
        best_traj = None
        best_cmd = None  # Changed from (0.0, 0.0) to None to properly check failure
 
        for v_sample in np.arange(0.0, self.max_velocity + self.v_res, self.v_res):
            for omega_sample in np.arange(-1.5, 1.5 + self.omega_res, self.omega_res):
                traj = []
                px, py, pyaw, pv = x, y, yaw, v_sample
                collision = False
 
                for _ in np.arange(0, self.predict_time, self.dt):
                    px += pv * math.cos(pyaw) * self.dt
                    py += pv * math.sin(pyaw) * self.dt
                    pyaw += omega_sample * self.dt
                    traj.append((px, py, pyaw))
 
                    if self.check_collision(px, py, pyaw):
                        collision = True
                        break
 
                if collision:
                    continue
 
                goal_x, goal_y = self.last_waypoints[self.current_index]
                dist_to_goal = np.hypot(goal_x - px, goal_y - py)
                heading = math.atan2(goal_y - py, goal_x - px)
                heading_diff = abs(math.atan2(math.sin(heading - pyaw), math.cos(heading - pyaw)))
 
                score = - dist_to_goal - heading_diff  # Minimize distance and angle
 
                if score > best_score:
                    best_score = score
                    best_traj = traj
                    best_cmd = (v_sample, omega_sample)
 
        if best_cmd is None or best_traj is None:
            self.get_logger().warn(" DWA failed: No valid trajectory found.")
        # Optionally, publish an empty path or stop command here
            return
 
        steering_angle = math.atan2(self.wheelbase * best_cmd[1], best_cmd[0])
        self.__pub_ackermann(steering_angle, best_cmd[0])
        self.get_logger().info(f"DWA succeeded: Best trajectory score: {best_score:.2f}")
        self.get_logger().info(f"DWA: steering {math.degrees(steering_angle):.2f} deg, velocity {best_cmd[0]:.2f}")
        self.get_logger().info(f"Trajectory length: {len(best_traj)} points")
 
        for i, state in enumerate(best_traj):
            self.get_logger().info(f"  [{i}] x={state[0]:.2f}, y={state[1]:.2f}, θ={math.degrees(state[2]):.2f} deg")
 
     # Publish trajectory to RViz
        self.publish_dwa_path(best_traj)
        
        
    def check_collision(self, x, y, yaw):
        if self.costmap is None:
            return False
 
        half_length = self.robot_length / 2.0
        half_width = self.robot_width / 2.0
 
        # Robot corners in robot frame (counterclockwise starting front-right)
        corners = np.array([
            [ half_length,  half_width],
        [ half_length, -half_width],
        [-half_length, -half_width],
        [-half_length,  half_width]
        ])
 
        # Rotation matrix
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        rot = np.array([
        [cos_yaw, -sin_yaw],
        [sin_yaw,  cos_yaw]
    ])
 
        # Transform corners to world frame
        world_corners = (rot @ corners.T).T + np.array([x, y])
 
        # Check each corner against the costmap
        for cx, cy in world_corners:
            gx = int((cx - self.costmap_origin[0]) / self.costmap_resolution)
            gy = int((cy - self.costmap_origin[1]) / self.costmap_resolution)
 
            if 0 <= gx < self.costmap.shape[1] and 0 <= gy < self.costmap.shape[0]:
                if self.costmap[gy, gx] == 1:
                    return True  # Obstacle at corner
            else:
                return True  # Out of bounds treated as collision
 
        return False  # No collisions
        
    def simulate_trajectory(self, velocity, steer):
        x = self.cur_position.x
        y = self.cur_position.y
        yaw = self.yaw
        dt = 0.1
        time_horizon = 2.0
        steps = int(time_horizon / dt)
        score = 0.0
 
        for _ in range(steps):
            x += velocity * math.cos(yaw) * dt
            y += velocity * math.sin(yaw) * dt
            yaw += velocity / self.wheelbase * math.tan(steer) * dt
 
            if self.is_occupied(x, y):
                return -float('inf'), True
 
            if self.last_waypoints:
                goal_x, goal_y = self.last_waypoints[-1]
                dist_to_goal = math.hypot(goal_x - x, goal_y - y)
                score -= dist_to_goal
 
        return score, False

    

    def is_occupied(self, x, y):
        if self.cost_map is None:
            return False
 
        map_data = self.cost_map.data
        resolution = self.cost_map.info.resolution
        origin = self.cost_map.info.origin.position
        width = self.cost_map.info.width
        height = self.cost_map.info.height
 
        ix = int((x - origin.x) / resolution)
        iy = int((y - origin.y) / resolution)
 
        if ix < 0 or iy < 0 or ix >= width or iy >= height:
            return True
 
        idx = iy * width + ix
        return map_data[idx] > 50
 
    def publish_dwa_path(self, trajectory):
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = "map"  
 
        for state in trajectory:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = state[0]  # x
            pose.pose.position.y = state[1]  # y
            pose.pose.position.z = 0.0
            pose.pose.orientation = self.yaw_to_quaternion(state[2])  # theta → quaternion
 
            path_msg.poses.append(pose)  
 
        self.dwa_path_pub.publish(path_msg)
 
    def yaw_to_quaternion(self, yaw):
        q = Quaternion()
        q.w = math.cos(yaw / 2.0)
        q.x = 0.0
        q.y = 0.0
        q.z = math.sin(yaw / 2.0)
        return q

    def detect_obstacle(self):
        if self.costmap is None or self.cur_position is None:
            return False
 
        grid_x = int((self.cur_position.x - self.costmap_origin[0]) / self.costmap_resolution)
        grid_y = int((self.cur_position.y - self.costmap_origin[1]) / self.costmap_resolution)
 
        height, width = self.costmap.shape
        radius_cells = int(self.robot_radius / self.costmap_resolution)
 
        # Search forward region
        for dx in range(0, radius_cells * 3):
            for dy in range(-radius_cells, radius_cells):
                x = grid_x + dx
                y = grid_y + dy
                if 0 <= x < width and 0 <= y < height:
                    if self.costmap[y, x] == 1:
                        self.get_logger().info("Obstacle detected in costmap ahead.")
                        return True
        return False
        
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
    # Prioritize emergency stop
        if self.emergency_stop and self.dwa_flag == False:
            self.get_logger().info("Switching to DWA (Emergency or Obstacle detected)")
            self.dwa_flag=True
            self.run_dwa()
            #self.stanley_control_0()
 
        else:
            self.get_logger().info("Using Stanley controller (Normal operation)")
            #self.dwa_flag = False
            self.stanley_control()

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
