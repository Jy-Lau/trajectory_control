import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped, TwistStamped
from ackermann_msgs.msg import AckermannDrive
from std_msgs.msg import Int32, String
from std_srvs.srv import SetBool
import numpy as np
import math

class Control(Node):
    def __init__(self):
        super().__init__('control')

        # Publishers and Subscribers
        self.publisher_cmd_ackermann = self.create_publisher(AckermannDrive, '/ackermann_drive', 10)
        self.publisher_status = self.create_publisher(String, '/trajectory_status', 10)
        self.subscription_path = self.create_subscription(Path, '/trajectory_point', self.callbackPath, 10)
        self.subscription_odom = self.create_subscription(Odometry, '/odom', self.callbackOdom, 10)
        #self.subscription_mode = self.create_subscription(Int32, '/mode', self.callbackMode, 10)

        # Service Server for /emergency_stop
        self.emergency_stop_srv = self.create_service(
            SetBool, '/emergency_stop', self.emergency_stop_callback
        )

        # State Variables
        self.latest_trajectory = None
        self.current_target_index = 0
        self.mode = 2
        self.cur_position = None
        self.cur_orientation = None
        self.cur_velocity = 0.0
        self.prev_steering_angle = 0.0
        self.emergency_stop = False

        # Control Timer
        self.control_timer = self.create_timer(0.1, self.publish_control_command)  # 10 Hz

        # Predefined stops for pickup points
        self.special_checkpoints = {
            (150, 45): 'Reached Pickup Point 1',
            (550, 215): 'Reached Pickup Point 2',
            (325, 750): 'Reached Hospital',
            (150, 475): 'Reached School'
        }
        self.visited_checkpoints = set()
        self.predefined_stops = [
            (150, 45),  # Pickup Point 1
            (550, 215),  # Pickup Point 2
            (325, 750),  # Hospital
            (150, 475)   # School
        ]
        self.stop_duration = 5  # seconds
        self.stopped_at = None

        self.get_logger().info('Control Node initialized with /emergency_stop service')

    def callbackPath(self, msg):
        self.latest_trajectory = msg
        self.current_target_index = 0

    def callbackOdom(self, msg):
        self.cur_position = msg.pose.pose.position
        self.cur_orientation = msg.pose.pose.orientation
        self.cur_velocity = msg.twist.twist.linear.x

    def callbackMode(self, msg):
        self.mode = msg.data

    def emergency_stop_callback(self, request, response):
        """
        Handle /emergency_stop service requests.
        - request.data = True: Set velocity to 0 and stop the vehicle.
        - request.data = False: Resume normal operation.
        """
        try:
            if request.data:
                self.get_logger().info('Emergency stop requested')
                self.emergency_stop = True
                # Immediately publish zero velocity
                msg_ack = AckermannDrive()
                msg_ack.steering_angle = self.prev_steering_angle  # Maintain last steering angle
                msg_ack.speed = 0.0
                self.publisher_cmd_ackermann.publish(msg_ack)
                response.success = True
                response.message = 'Emergency stop executed successfully'
            else:
                self.get_logger().info('Resuming normal operation')
                self.emergency_stop = False
                response.success = True
                response.message = 'Normal operation resumed successfully'
        except Exception as e:
            self.get_logger().error(f'Failed to process emergency stop request: {e}')
            response.success = False
            response.message = f'Error: {str(e)}'
        
        return response

    def get_yaw(self, orientation):
        siny_cosp = 2 * (orientation.w * orientation.z + orientation.x * orientation.y)
        cosy_cosp = 1 - 2 * (orientation.y ** 2 + orientation.z ** 2)
        return math.atan2(siny_cosp, cosy_cosp)

    def stanley_control(self, poses, velocities):
        if not poses:
            return 0.0, TwistStamped()

        min_dist = float('inf')
        target_index = self.current_target_index

        for i in range(self.current_target_index, len(poses)):
            dx = poses[i].pose.position.x - self.cur_position.x
            dy = poses[i].pose.position.y - self.cur_position.y
            dist = np.hypot(dx, dy)
            if dist < min_dist:
                min_dist = dist
                target_index = i

        self.current_target_index = target_index
        target_pose = poses[target_index].pose.position
        target_yaw = self.get_yaw(poses[target_index].pose.orientation)

        dx = target_pose.x - self.cur_position.x
        dy = target_pose.y - self.cur_position.y

        heading_error = target_yaw - self.get_yaw(self.cur_orientation)
        heading_error = math.atan2(math.sin(heading_error), math.cos(heading_error))

        cross_track_error = dy * math.cos(self.get_yaw(self.cur_orientation)) - dx * math.sin(self.get_yaw(self.cur_orientation))

        k = 1.0
        v = max(self.cur_velocity, 0.1)
        cross_track_steering = math.atan2(k * cross_track_error, v)

        if v > 1.0:
            cross_track_steering *= 0.5  # smooth at higher speed

        steering = heading_error + cross_track_steering
        steering = max(min(steering, 0.4189), -0.4189)

        velocity = TwistStamped()
        velocity.twist.linear.x = velocities[target_index].twist.linear.x if target_index < len(velocities) else 0.2

        return steering, velocity

    def publish_control_command(self):
        if not self.cur_position or not self.latest_trajectory:
            return

        poses = self.latest_trajectory.poses
        velocities = self.latest_trajectory.velocities

        if self.current_target_index >= len(poses):
            self.publisher_status.publish(String(data="Destination reached"))
            return

        # Check and log special checkpoint arrivals
        for (x, y), label in self.special_checkpoints.items():
            if np.hypot(x - self.cur_position.x, y - self.cur_position.y) < 0.5:
                if label not in self.visited_checkpoints:
                    self.visited_checkpoints.add(label)
                    self.get_logger().info(label)

        # Check if at any predefined checkpoint
        for stop in self.predefined_stops:
            if np.hypot(stop[0] - self.cur_position.x, stop[1] - self.cur_position.y) < 0.5:
                if not self.stopped_at:
                    self.stopped_at = self.get_clock().now()
                    self.publisher_status.publish(String(data=f"Stopped at checkpoint ({stop[0]}, {stop[1]})"))
                    return
                elif (self.get_clock().now() - self.stopped_at).nanoseconds < self.stop_duration * 1e9:
                    return
                else:
                    self.stopped_at = None

        # Control mode
        if self.mode == 2:
            steering_angle, velocity = self.stanley_control(poses, velocities)
        else:
            steering_angle, velocity = 0.0, TwistStamped()  # Placeholder for pure pursuit

        msg_ack = AckermannDrive()
        msg_ack.steering_angle = steering_angle
        msg_ack.speed = 0.0 if self.emergency_stop else velocity.twist.linear.x
        self.prev_steering_angle = steering_angle  # Store steering angle for use during emergency stop

        self.publisher_cmd_ackermann.publish(msg_ack)
        self.publisher_status.publish(String(data=f"Tracking waypoint {self.current_target_index}"))

        # Advance to next waypoint if close
        target_pose = poses[self.current_target_index].pose.position
        if np.hypot(target_pose.x - self.cur_position.x, target_pose.y - self.cur_position.y) < 0.5:
            self.current_target_index += 1

def main(args=None):
    rclpy.init(args=args)
    node = Control()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()