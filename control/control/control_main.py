#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point, Quaternion
from rcl_interfaces.msg import SetParametersResult
from custom_msg.msg import TrajectoryPoint
from ackermann_msgs.msg import AckermannDrive
from tf_transformations import euler_from_quaternion, quaternion_from_euler
import math
import numpy as np
from ament_index_python.packages import get_package_share_directory
import yaml
import os
import sys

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
        self.marker_lookahead = self.create_publisher(Marker, '/marker_lookahead', 30)
        self.marker_steering = self.create_publisher(Marker, '/marker_steering', 30)
        self.add_on_set_parameters_callback(self.parameter_update_callback)

        self.cur_position = None

        # Controller parameters
        self.max_speed = controller_params['max_velocity']
        self.lookahead_distance = controller_params['pure_pursuit']['lookahead_distance']
        self.wheelbase=controller_params['pure_pursuit']['wheelbase']

    def callbackOdom(self, msg):
        self.cur_position = msg.pose.pose.position
        self.cur_orientation = msg.pose.pose.orientation

    def pubSteeringAngle(self, lookahead_point, steering_angle):
        steering_angle_rad = math.radians(steering_angle)

        quat = quaternion_from_euler(0, 0, steering_angle_rad)

        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "steering_arrow"
        marker.id = 0
        marker.type = Marker.ARROW
        marker.action = Marker.ADD

        # Starting point (e.g., front of vehicle)
        marker.pose.position = Point(lookahead_point.pose.position.x, lookahead_point.pose.position.y, 0.0)
        marker.pose.orientation = Quaternion(x=quat[0], y=quat[1], z=quat[2], w=quat[3])

        # Arrow dimensions
        marker.scale.x = 0.3
        marker.scale.y = 0.3
        marker.scale.z = 0.3

        # Color (e.g., blue)
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        marker.lifetime.sec = 1  # Stay until manually deleted
        self.marker_steering.publish(marker)

    def pubLookAhead(self, lookahead_point):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "lookahead_point"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position = Point(lookahead_point.pose.position.x, lookahead_point.pose.position.y, 0.0)
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.3
        marker.scale.y = 0.3
        marker.scale.z = 0.3

        marker.color.r = 0.0
        marker.color.g = 0.0
        marker.color.b = 1.0
        marker.color.a = 1.0

        marker.lifetime.sec = 1
        self.marker_lookahead.publish(marker)
        
    def callbackPath(self, msg):
        steering_angle=0.0
        lookahead_velocity=msg.velocities[0].twist.linear.x
        lookahead_pose = None
        if self.mode == 1: #Run pure pursuit algorithm
            lookahead_pose,lookahead_velocity = self.find_lookahead_point(msg.poses,msg.velocities)
            steering_angle = self.calculate_steering_angle(lookahead_pose)
        self.get_logger().info(f'Lookahead pose: x-{lookahead_pose.pose.position.x}, y-{lookahead_pose.pose.position.y}')
        self.get_logger().info(f'Steering angle: {steering_angle}')
        if lookahead_pose is not None:
            self.pubLookAhead(lookahead_pose)
            self.pubSteeringAngle(lookahead_pose, steering_angle)
        msg_ack = AckermannDrive()
        msg_ack.steering_angle = steering_angle
        msg_ack.speed = lookahead_velocity.twist.linear.x
        self.publisher_cmd_ackermann.publish(msg_ack)

    def find_lookahead_point(self,poses,velocities):
        for i in range(len(poses)):
            position = poses[i].pose.position
            distance = math.sqrt((position.x - self.cur_position.x) ** 2 + (position.y - self.cur_position.y) ** 2)

            if distance >= self.lookahead_distance:
                return poses[i],velocities[i]
        return poses[0],velocities[0]

    def calculate_steering_angle(self, lookahead_point):
        dx = lookahead_point.pose.position.x - self.cur_position.x
        dy = lookahead_point.pose.position.y - self.cur_position.y
        _, _, yaw = euler_from_quaternion([self.cur_orientation.x, self.cur_orientation.y, self.cur_orientation.z, self.cur_orientation.w])  # Extract roll, pitch, yaw
        theta_lookahead = math.atan2(dy, dx)
        alpha = theta_lookahead - yaw #angle difference between lookahead point and current vehicle's yaw angle

        # Formula: steering_angle = atan(2 * L * sin(alpha) / lookahead_distance)
        steering_angle = math.atan2(2 * self.wheelbase * math.sin(alpha), self.lookahead_distance)
        return np.clip(math.degrees(steering_angle), -self.max_steer, self.max_steer)  # Limit steering range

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