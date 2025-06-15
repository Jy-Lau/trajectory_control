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
        self.max_steer = controller_params['max_steer']
        self.max_velocity = controller_params['max_velocity']
        self.min_velocity = controller_params['min_velocity']
        self.threshold = controller_params['threshold']

        # Controller parameters
        self.declare_parameter('controller_mode', 2)
        self.mode = self.get_parameter('controller_mode').get_parameter_value().integer_value
        self.wheelbase=controller_params['wheelbase']
        if self.mode == 1: # Run pure pursuit control algorithm
            self.get_logger().info('Pure pursuit initialized!')
            self.create_timer(1.0 / 30.0, self.pure_pursuit)
        elif self.mode==2: # Run stanley control algorithm
            self.get_logger().info('Stanley initialized!')
            self.k_gain=controller_params['k_gain']
            self.path_yaw = None
            self.create_timer(1.0 / 30.0, self.stanley_control)
        else:
            self.get_logger().error(f"Error: Invalid controller mode {self.mode}")
            rclpy.shutdown()
            sys.exit(1)

        # Waypoint tracking parameters
        self.cur_position = None
        self.last_waypoints =None
        self.current_index = 0 # Pointer on current waypoint
        self.is_final_dest = False
        self.create_timer(1.0 / 30.0, self.update_waypoint_index)

        self.subscription_odom = self.create_subscription(Odometry, '/odom', self.callbackOdom, 10)
        self.subscription_path = self.create_subscription(PathStage, '/path_stage', self.callbackPath, 10)
        self.publisher_cmd_ackermann = self.create_publisher(AckermannDrive,'/ackermann_drive',30)
        self.publisher_dest_reached = self.create_publisher(Bool,'/dest_reached',10)

        self.emergency_stop = False
        self.srv = self.create_service(SetBool, '/emergency_stop', self.emergency_stop_request)
        self.get_logger().info('emergency_stop service is ready.')

    def callbackOdom(self, msg):
        self.cur_position = msg.pose.pose.position
        cur_orientation = msg.pose.pose.orientation
        self.cur_linear_velocities = msg.twist.twist.linear
        _, _, self.yaw = euler_from_quaternion([cur_orientation.x, cur_orientation.y, cur_orientation.z, cur_orientation.w])  # Extract roll, pitch, yaw
        self.get_logger().debug(f'Ego-vehicle - Position: (x: {self.cur_position.x}, y: {self.cur_position.y}, z: {self.cur_position.z})')
        self.get_logger().debug(f'Ego-vehicle - Orientation: (x: {cur_orientation.x}, y: {cur_orientation.y}, z: {cur_orientation.z}, w: {cur_orientation.w})')
        
    def callbackPath(self, msg):
        waypoints = [(pose.pose.position.x, pose.pose.position.y) for pose in msg.poses]
        if waypoints == self.last_waypoints:
            self.get_logger().info(f'Same wp: {waypoints} received, ignored')
            return
        self.last_waypoints = waypoints
        self.is_final_dest=msg.is_final_stage
        self.current_index = 0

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

    def emergency_stop_request(self, request, response):
        self.emergency_stop = request.data
        msg = "Emergency stop activated" if self.emergency_stop else "Emergency stop cleared"
        response.message = msg
        response.success = True
        self.get_logger().info(msg)
        return response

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
