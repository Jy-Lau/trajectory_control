#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from custom_msg.msg import TrajectoryPoint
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
        package_path = get_package_share_directory('control')
        yaml_file = os.path.join(package_path, 'config', 'controller_params.yaml')
        try:
            with open(yaml_file, 'r') as f:
                controller_params = yaml.safe_load(f)
        except FileNotFoundError:
            self.get_logger().error(f"Error: File not found at {yaml_file}")
            rclpy.shutdown()
            sys.exit(1)
        
        self.declare_parameter('controller_mode', 1)
        self.mode = self.get_parameter('controller_mode').get_parameter_value().integer_value
        self.max_steer = controller_params['max_steer']
        self.subscription_odom = self.create_subscription(Odometry, '/odom', self.callbackOdom, 10)
        self.subscription_path = self.create_subscription(TrajectoryPoint, '/trajectory_point', self.callbackPath, 10)
        self.publisher_cmd_ackermann = self.create_publisher(AckermannDrive,'/ackermann_drive',30)
        self.add_on_set_parameters_callback(self.parameter_update_callback)

        self.cur_position = None

        # Controller parameters
        self.max_speed = controller_params['max_velocity']
        self.lookahead_distance = controller_params['pure_pursuit']['lookahead_distance']
        self.wheelbase=controller_params['pure_pursuit']['wheelbase']
        self.k_gain=controller_params['stanley']['k_gain']

        self.srv = self.create_service(SetBool, '/emergency_stop', self.emergency_stop_request)
        self.emergency_stop = False
        self.get_logger().info('emergency_stop service is ready.')

    def callbackOdom(self, msg):
        self.cur_position = msg.pose.pose.position
        self.cur_orientation = msg.pose.pose.orientation
        self.cur_linear_velocities = msg.twist.twist.linear
        self.get_logger().debug(f'Ego-vehicle - Position: (x: {self.cur_position.x}, y: {self.cur_position.y}, z: {self.cur_position.z})')
        self.get_logger().debug(f'Ego-vehicle - Orientation: (x: {self.cur_orientation.x}, y: {self.cur_orientation.y}, z: {self.cur_orientation.z}, w: {self.cur_orientation.w})')
        
    def callbackPath(self, msg):
        steering_angle=0.0
        velocity=msg.velocities[0].twist.linear.x
        if self.mode == 1: #Run pure pursuit algorithm
            steering_angle, velocity = self.pure_pursuit(msg.poses,msg.velocities)
        elif self.mode==2:
            steering_angle, velocity = self.stanley_control(msg.poses, msg.velocities)
        self.get_logger().info(f'Steering angle: {steering_angle}, Velocity: {velocity.twist.linear.x}')
        msg_ack = AckermannDrive()
        msg_ack.steering_angle = steering_angle
        msg_ack.speed = 0.0 if self.emergency_stop else velocity.twist.linear.x
        self.publisher_cmd_ackermann.publish(msg_ack)
        
    def pure_pursuit(self, poses, velocities):
        pose=poses[-1]
        velocity=velocities[-1]
        for i in range(len(poses)):
            position = poses[i].pose.position
            dx = position.x - self.cur_position.x
            dy = position.y - self.cur_position.y
            distance = np.hypot(dx, dy)
            if distance >= self.lookahead_distance:
                pose=poses[i]
                velocity=velocities[i]
                break
        dx = pose.pose.position.x - self.cur_position.x
        dy = pose.pose.position.y - self.cur_position.y
        _, _, yaw = euler_from_quaternion([self.cur_orientation.x, self.cur_orientation.y, self.cur_orientation.z, self.cur_orientation.w])  # Extract roll, pitch, yaw
        theta_lookahead = math.atan2(dy, dx)
        alpha = theta_lookahead - yaw #angle difference between lookahead point and current vehicle's yaw angle
        alpha = math.atan2(math.sin(alpha), math.cos(alpha)) #normalize
        steering_angle = math.atan2(2 * self.wheelbase * math.sin(alpha), self.lookahead_distance)
        self.get_logger().info(f'Lookahead pose: x:{pose.pose.position.x}, y:{pose.pose.position.y}')
        return np.clip(math.degrees(-steering_angle), -self.max_steer, self.max_steer), velocity

    def stanley_control(self, poses, velocities):

        _, _, yaw = self.euler_from_quaternion(self.cur_orientation)

        # Find closest path point, stanley assume localization at front axle
        dx = [pose.pose.position.x - (self.cur_position.x + 0.5 *math.cos(yaw)) for pose in poses]
        dy = [pose.pose.position.y - (self.cur_position.y + 0.5 *math.sin(yaw)) for pose in poses]
        dists = np.hypot(dx, dy) # Cross-track distance to path
        closest_idx = np.argmin(dists)
        cross_track_error = dists[closest_idx] # Cross-track error

        # Heading error
        _, _, path_yaw = self.euler_from_quaternion(poses[closest_idx].pose.orientation)
        alpha= path_yaw - yaw
        heading_error = math.atan2(math.sin(alpha), math.cos(alpha)) #normalize

        # Current velocity magnitude
        speed = np.hypot(self.cur_linear_velocities.x, self.cur_linear_velocities.y)
        if speed < 0.1:  # Prevent division by near-zero at standstill
            speed = 0.1

        # Stanley control law
        cross_track_steering = np.arctan2(self.k_gain * cross_track_error, speed)
        steering_angle = heading_error + cross_track_steering
        steering_angle = math.atan2(math.sin(steering_angle), math.cos(steering_angle))
        self.get_logger().info(f'Closest pose: x:{poses[closest_idx].pose.position.x}, y:{poses[closest_idx].pose.position.y}')
        return np.clip(math.degrees(-steering_angle), -self.max_steer, self.max_steer), velocities[closest_idx]

    def parameter_update_callback(self, params):
        for param in params:
            if param.name == 'controller_mode':
                # Update the local brake_limit value
                self.mode = param.value
                self.get_logger().info(f'Controller mode updated to: {self.mode}')
        return SetParametersResult(successful=True)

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