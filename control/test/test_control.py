import pytest
import rclpy
from unittest.mock import MagicMock
from nav_msgs.msg import Odometry
from custom_msg.msg import TrajectoryPoint
from ackermann_msgs.msg import AckermannDrive
from control.control_main import Control
from geometry_msgs.msg import PoseStamped, Point, TwistStamped, Twist
from builtin_interfaces.msg import Time
from std_msgs.msg import Header
from rcl_interfaces.msg import SetParametersResult

@pytest.fixture
def control_node():
    # Initialize the ROS 2 node for testing
    rclpy.init()
    node = Control()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_initialization(control_node): #Optional test case not mentioned in the template
    # Test if the Control node initializes with the correct parameters
    assert control_node.mode == 1  # Default value should be 1 (Pure Pursuit mode)
    assert control_node.max_steer == 30.0
    assert control_node.lookahead_distance == 0.5
    assert control_node.wheelbase == 0.5

def test_parameter_update_callback(control_node): #Optional test case not mentioned in the template
    # Create a mock parameter with an integer value
    param = MagicMock()
    param.name = 'controller_mode'
    param.value = 1  # example mode value

    # Patch the logger
    mock_logger = MagicMock()
    control_node.get_logger = MagicMock(return_value=mock_logger)

    # Call the method
    result = control_node.parameter_update_callback([param])

    # Assertions
    assert control_node.mode == 1
    mock_logger.info.assert_any_call('Controller mode updated to: 1')
    assert isinstance(result, SetParametersResult)
    assert result.successful is True

def test_callbackOdom(control_node): #ID: TC_C001
    # Create a mock Odometry message
    mock_odom = Odometry()
    mock_odom.pose.pose.position.x = 1.0
    mock_odom.pose.pose.position.y = 2.0
    mock_odom.pose.pose.position.z = 0.0
    mock_odom.pose.pose.orientation.x = 0.0
    mock_odom.pose.pose.orientation.y = 0.0
    mock_odom.pose.pose.orientation.z = 0.0
    mock_odom.pose.pose.orientation.w = 1.0
    
    # Use MagicMock to spy on logger
    mock_logger = MagicMock()
    control_node.get_logger = MagicMock(return_value=mock_logger)

    # Call the callback function
    control_node.callbackOdom(mock_odom)

    # Check if the position is logged
    mock_logger.debug.assert_any_call('Ego-vehicle - Position: (x: 1.0, y: 2.0, z: 0.0)')
    mock_logger.debug.assert_any_call('Ego-vehicle - Orientation: (x: 0.0, y: 0.0, z: 0.0, w: 1.0)')

def test_find_lookahead_point(control_node): #ID: TC_C002
    # Create mock data for poses and velocities
    mock_poses = [MagicMock()]
    mock_poses[0].pose.position.x = 1.0
    mock_poses[0].pose.position.y = 1.0

    mock_velocities = [MagicMock()]
    mock_velocities[0].twist.linear.x = 1.0

    # Set the current position for the control node
    control_node.cur_position = MagicMock()
    control_node.cur_position.x = 0.0
    control_node.cur_position.y = 0.0

    # Test the find_lookahead_point method
    lookahead_pose, lookahead_velocity = control_node.find_lookahead_point(mock_poses, mock_velocities)

    assert lookahead_pose == mock_poses[0]  # It should return the first pose
    assert lookahead_velocity == mock_velocities[0]  # It should return the first velocity

def test_calculate_steering_angle(control_node): #ID: TC_C003
    # Create a mock lookahead point
    mock_lookahead = MagicMock()
    mock_lookahead.pose.position.x = 1.49
    mock_lookahead.pose.position.y = 1.08

    # Set the current position and orientation for the control node
    control_node.wheelbase = 0.5
    control_node.lookahead_distance = 0.5
    control_node.max_steer = 30.0
    control_node.cur_position = MagicMock()
    control_node.cur_position.x = 1.0
    control_node.cur_position.y = 1.0
    control_node.cur_orientation = MagicMock()
    control_node.cur_orientation.x = 0.0
    control_node.cur_orientation.y = 0.0
    control_node.cur_orientation.z = 0.0
    control_node.cur_orientation.w = 1.0  # Assuming a simple quaternion (no rotation)

    # Test the calculate_steering_angle method
    steering_angle = control_node.calculate_steering_angle(mock_lookahead)
    assert steering_angle == pytest.approx(-17.8, abs=1e-1)

def test_callbackPath(control_node): #ID: TC_C004
    # Create a mock TrajectoryPoint message
    mock_trajectory = TrajectoryPoint()
    pose_stamped = PoseStamped()
    pose_stamped.header = Header(
        stamp=Time(sec=0, nanosec=0),
        frame_id="map"
    )
    pose_stamped.pose.position = Point(x=5.0, y=5.0, z=0.0)
    mock_trajectory.poses = [pose_stamped]  # Array of PoseStamped
    twist_stamped = TwistStamped()
    twist_stamped.header = Header(
        stamp=Time(sec=0, nanosec=0),
        frame_id="map"
    )
    twist_stamped.twist = Twist()
    twist_stamped.twist.linear.x = 1.0
    mock_trajectory.velocities = [twist_stamped]
    control_node.cur_position = MagicMock()
    control_node.cur_position.x = 1.0
    control_node.cur_position.y = 1.0
    control_node.cur_orientation = MagicMock()
    control_node.cur_orientation.x = 0.0
    control_node.cur_orientation.y = 0.0
    control_node.cur_orientation.z = 0.0
    control_node.cur_orientation.w = 1.0
    # Spy on publisher to check if messages are published
    mock_publisher = MagicMock()
    control_node.publisher_cmd_ackermann = mock_publisher

    # Call the callback function
    control_node.callbackPath(mock_trajectory)

    # Check if an AckermannDrive message is published
    mock_publisher.publish.assert_called_once()
    ack_msg = mock_publisher.publish.call_args[0][0]  # Extract the first argument (AckermannDrive message)
    assert isinstance(ack_msg, AckermannDrive)
    assert ack_msg.speed == 1.0  # Ensure speed is set correctly







if __name__ == '__main__':
    pytest.main()
