#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import SetParametersResult
from custom_msg.msg import TrajectoryPoint
from ackermann_msgs.msg import AckermannDrive

class LateralControl(Node):

    def __init__(self):
        super().__init__('lateral_control')
        self.declare_parameter('steering_angle_limit', 10.0)
        self.steering_angle_limit = self.get_parameter('steering_angle_limit').get_parameter_value().double_value
        self.get_logger().info(f"steering_angle_limit: {self.steering_angle_limit}")
        self.subscription_odom = self.create_subscription(Odometry, '/odom', self.callbackOdom, 10)
        self.subscription_path = self.create_subscription(TrajectoryPoint, '/trajectory_point', self.callbackPath, 10)
        self.publisher_cmd_ackermann = self.create_publisher(AckermannDrive,'/cmd_ackermann',1)
        self.add_on_set_parameters_callback(self.parameter_update_callback)
                    
        self.timer_period = 1  #1 second
        self.timer = self.create_timer(self.timer_period, self.publish_message)
    
    def publish_message(self):
        msg = AckermannDrive()
        msg.steering_angle = self.steering_angle_limit # desired virtual angle (radians)
        msg.steering_angle_velocity=1.0 # desired rate of change (radians/s), keep at 1 for component demo
        msg.speed=1.0                   # desired forward speed (m/s), keep at 1 for component demo
        msg.acceleration=1.0           # desired acceleration (m/s^2), keep at 1 for component demo
        msg.jerk=1.0                    # desired jerk (m/s^3), keep at 1 for component demo
        self.publisher_cmd_ackermann.publish(msg)
        self.get_logger().info(f'Published steering angle: {msg.data}')

    def callbackOdom(self, msg):
        position = msg.pose.pose.position
        self.get_logger().info(f'Ego-vehicle - Position: (x: {position.x}, y: {position.y}, z: {position.z})')
        orientation = msg.pose.pose.orientation
        self.get_logger().info(f'Ego-vehicle - Orientation: (x: {orientation.x}, y: {orientation.y}, z: {orientation.z}, w: {orientation.w})')
    
    def callbackPath(self, msg):
        self.get_logger().info(f'Received TrajectoryPoint message with {len(msg.poses)} of poses and {len(msg.velocities)} of velocities')
        
        for i, pose in enumerate(msg.poses):
            position = pose.pose.position
            orientation = pose.pose.orientation
            self.get_logger().info(f'Pose {i} - Position: (x: {position.x}, y: {position.y}, z: {position.z})')
            self.get_logger().info(f'Pose {i} - Orientation: (x: {orientation.x}, y: {orientation.y}, z: {orientation.z}, w: {orientation.w})')
        for i, velocity in enumerate(msg.velocities):
            linear = velocity.twist.linear
            angular = velocity.twist.angular
            self.get_logger().info(f'Linear {i} - Linear velocity: (x: {linear.x}, y: {linear.y}, z: {linear.z})')
            self.get_logger().info(f'Angular {i} - Angular velocity: (x: {angular.x}, y: {angular.y}, z: {angular.z})')

    def parameter_update_callback(self, params):
        for param in params:
            if param.name == 'steering_angle_limit':
                # Update the local brake_limit value
                self.steering_angle_limit = param.value
                self.get_logger().info(f'Steering angle limit updated to: {self.steering_angle_limit}')
        return SetParametersResult(successful=True)

def main(args=None):
    rclpy.init(args=args)
    node = LateralControl()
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