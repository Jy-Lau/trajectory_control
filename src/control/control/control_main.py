#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from custom_msg.msg import TrajectoryPoint
from ackermann_msgs.msg import AckermannDrive
from tf_transformations import euler_from_quaternion
import math
import numpy as np
from ament_index_python.packages import get_package_share_directory
import yaml
import os

class Control(Node):

    def __init__(self):
        super().__init__('control')
        package_path = get_package_share_directory('control')
        yaml_file = os.path.join(package_path, 'config', 'controller_params.yaml')
        try:
            with open(yaml_file, 'r') as f:
                controller_params = yaml.safe_load(f)
        except FileNotFoundError:
            print(f"Error: File not found at {yaml_file}")
        
        self.declare_parameter('controller_mode', 0)
        self.mode = math.radians(self.get_parameter('controller_mode').get_parameter_value().integer_value)
        self.max_steer = math.radians(controller_params['max_steer'])
        self.subscription_odom = self.create_subscription(Odometry, '/odom', self.callbackOdom, 10)
        self.subscription_path = self.create_subscription(TrajectoryPoint, '/trajectory_point', self.callbackPath, 10)
        self.publisher_cmd_ackermann = self.create_publisher(AckermannDrive,'/ackermann_drive',1)
        self.add_on_set_parameters_callback(self.parameter_update_callback)

        self.cur_position = None

        # Controller parameters
        self.max_speed = controller_params['max_velocity']
        if self.mode ==1:
            self.lookahead_distance = controller_params['pure_pursuit']['lookahead_distance']
            self.wheelbase=controller_params['pure_pursuit']['wheelbase']

    def callbackOdom(self, msg):
        self.cur_position = msg.pose.pose.position
        self.get_logger().info(f'Ego-vehicle - Position: (x: {self.cur_position.x}, y: {self.cur_position.y}, z: {self.cur_position.z})')
        self.cur_orientation = msg.pose.pose.orientation
        self.get_logger().info(f'Ego-vehicle - Orientation: (x: {self.cur_orientation.x}, y: {self.cur_orientation.y}, z: {self.cur_orientation.z}, w: {self.cur_orientation.w})')
    
    def callbackPath(self, msg):
        if self.cur_position is None:
            return None
        self.get_logger().info(f'Received TrajectoryPoint message with {len(msg.poses)} of poses and {len(msg.velocities)} of velocities')
        steering_angle=0.0
        if self.mode == 1: #Run pure pursuit algorithm
            lookahead_pose,lookahead_velocity = self.find_lookahead_point(msg.poses,msg.velocities)
            steering_angle = self.calculate_steering_angle(lookahead_pose)
        elif self.mode == 2: #Run stanley algorithm
            pass
        else:
            pass
        msg_ack = AckermannDrive()
        msg_ack.steering_angle = steering_angle  # in radians
        msg_ack.speed = msg.velocities.twist.linear.x  # lookahead_velocity.twist.linear.x
        msg_ack.steering_angle_velocity= msg.velocities.twist.angular.z # lookahead_velocity.twist.angular.z
        msg_ack.acceleration = 0.0               # acceleration (can be zero or calculated dynamically)
        msg_ack.jerk = 0.0                       # jerk (can be zero or calculated dynamically)
        self.publisher_cmd_ackermann.publish(msg_ack)

    def find_lookahead_point(self,poses,velocities):
        for i in range(len(poses)):
            position = poses[i].pose.position
            distance = math.sqrt((position.x - self.cur_position.x) ** 2 + (position.y - self.cur_position.y) ** 2)

            if distance >= self.lookahead_distance:
                return poses[i],velocities[i]

        return poses[-1],velocities[-1]  # No valid lookahead point found

    def calculate_steering_angle(self, lookahead_point):
        """
        Calculate the steering angle required to drive the vehicle towards the lookahead point
        based on the current position and orientation.
        """
        dx = lookahead_point.pose.position.x - self.cur_position.x
        dy = lookahead_point.pose.position.y - self.cur_position.y
        _, _, yaw = euler_from_quaternion([self.cur_orientation.x, self.cur_orientation.y, self.cur_orientation.z, self.cur_orientation.w])  # Extract roll, pitch, yaw
        theta_lookahead = math.atan2(dy, dx)
        alpha = theta_lookahead - yaw #angle difference between lookahead point and current vehicle's yaw angle

        # Formula: steering_angle = atan(2 * L * sin(alpha) / lookahead_distance)
        steering_angle = math.atan2(2 * self.wheelbase * math.sin(alpha), self.lookahead_distance)
        return np.clip(steering_angle, -self.max_steer, self.max_steer)  # Limit steering range

    def parameter_update_callback(self, params):
        for param in params:
            if param.name == 'controller_mode':
                # Update the local brake_limit value
                self.mode = param.value
                self.get_logger().info(f'Controller mode updated to: {self.mode}')
        return SetParametersResult(successful=True)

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