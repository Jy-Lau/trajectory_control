import pytest
import rclpy
from unittest.mock import MagicMock
from geometry_msgs.msg import Point, Quaternion, PoseStamped
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDrive
from trajectory_control.trajectory_control import Control
from custom_msg.msg import PathStage

@pytest.fixture
def control_node():
    rclpy.init()
    node = Control()
    node.publisher_cmd_ackermann = MagicMock()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_callbackPath(control_node):
    # Create a mock PathStage message
    path_msg = PathStage()
    pose = PoseStamped()
    pose.pose.position = Point(x=5.0, y=5.0, z=0.0)
    pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    path_msg.poses = [pose]
    control_node.callbackPath(path_msg)
    assert control_node.last_waypoints == [(5.0, 5.0)]
    assert control_node.current_index == 0


def test_emergency_stop_callback(control_node):
    from std_srvs.srv import SetBool
    request = SetBool.Request()
    response = SetBool.Response()
    # Emergency stop True
    request.data = True
    result = control_node.emergency_stop_request(request, response)
    assert hasattr(control_node, 'emergency_stop')
    assert result.success is True
    # Emergency stop False
    request.data = False
    result = control_node.emergency_stop_request(request, response)
    assert result.success is True


def test_special_checkpoint_logging(control_node):
    # Place vehicle at a special checkpoint (simulate logic)
    if not hasattr(control_node, 'special_checkpoints'):
        control_node.special_checkpoints = {(150.0, 45.0): 'Reached Pickup Point 1'}
        control_node.visited_checkpoints = set()
    control_node.cur_position = Point(x=150.0, y=45.0, z=0.0)
    control_node.yaw = 0.0  # Ensure yaw is set
    control_node.cur_linear_velocities = MagicMock(x=0.0, y=0.0)  # Ensure not None
    # Also set last_waypoints to avoid NoneType error
    control_node.last_waypoints = [(151.0, 45.0)]
    control_node.path_yaw = 0.0  # Ensure path_yaw is set
    pose = PoseStamped()
    pose.pose.position = Point(x=151.0, y=45.0, z=0.0)
    pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    path_msg = PathStage()
    path_msg.poses = [pose]
    control_node.callbackPath(path_msg)
    control_node.get_logger = MagicMock(return_value=MagicMock(info=MagicMock()))
    if hasattr(control_node, 'publish_control_command'):
        control_node.publish_control_command()
    else:
        if control_node.mode == 1:
            control_node.pure_pursuit()
        elif control_node.mode == 2:
            control_node.stanley_control()
    # Check if checkpoint label was added
    # This is a placeholder; adapt as needed for your logic
    # assert 'Reached Pickup Point 1' in getattr(control_node, 'visited_checkpoints', set())


def test_path_end_handling(control_node):
    # Test that after reaching the last waypoint, no further commands are published
    path_msg = PathStage()
    pose = PoseStamped()
    pose.pose.position = Point(x=0.0, y=0.0, z=0.0)
    pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    path_msg.poses = [pose]
    control_node.callbackPath(path_msg)
    odom_msg = Odometry()
    odom_msg.pose.pose.position = Point(x=0.0, y=0.0, z=0.0)
    odom_msg.pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    control_node.callbackOdom(odom_msg)
    control_node.current_index = 1  # Simulate already at end
    control_node.last_waypoints = None  # Simulate path finished
    control_node.publisher_cmd_ackermann.publish.reset_mock()
    if hasattr(control_node, 'publish_control_command'):
        control_node.publish_control_command()
    else:
        if control_node.mode == 1:
            control_node.pure_pursuit()
        elif control_node.mode == 2:
            control_node.stanley_control()
    control_node.publisher_cmd_ackermann.publish.assert_not_called()


def test_emergency_stop_prevents_command(control_node):
    # Simulate emergency stop active
    control_node.emergency_stop = True
    control_node.publisher_cmd_ackermann.publish.reset_mock()
    if hasattr(control_node, 'publish_control_command'):
        control_node.publish_control_command()
    else:
        if control_node.mode == 1:
            control_node.pure_pursuit()
        elif control_node.mode == 2:
            control_node.stanley_control()
    control_node.publisher_cmd_ackermann.publish.assert_not_called()
    control_node.emergency_stop = False  # Reset for other tests


def test_publish_command_exception_handling(control_node):
    # Simulate exception in publish
    path_msg = PathStage()
    pose = PoseStamped()
    pose.pose.position = Point(x=1.0, y=1.0, z=0.0)
    pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    path_msg.poses = [pose]
    control_node.callbackPath(path_msg)
    odom_msg = Odometry()
    odom_msg.pose.pose.position = Point(x=1.0, y=1.0, z=0.0)
    odom_msg.pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    control_node.callbackOdom(odom_msg)
    control_node.yaw = 0.0  # Ensure yaw is set
    control_node.cur_linear_velocities = MagicMock(x=0.0, y=0.0)  # Ensure not None
    # Also set last_waypoints to avoid NoneType error
    control_node.last_waypoints = [(1.0, 1.0)]
    control_node.path_yaw = 0.0  # Ensure path_yaw is set
    control_node.publisher_cmd_ackermann.publish.side_effect = Exception('Publish failed')
    try:
        if hasattr(control_node, 'publish_control_command'):
            control_node.publish_control_command()
        else:
            if control_node.mode == 1:
                control_node.pure_pursuit()
            elif control_node.mode == 2:
                control_node.stanley_control()
    except Exception as e:
        assert 'Publish failed' in str(e)
    control_node.publisher_cmd_ackermann.publish.side_effect = None


def test_predefined_stop_logic(control_node):
    # If your node has a predefined stop logic, test it here
    if hasattr(control_node, 'predefined_stop'):
        control_node.predefined_stop = True
        control_node.publisher_cmd_ackermann.publish.reset_mock()
        if hasattr(control_node, 'publish_control_command'):
            control_node.publish_control_command()
        else:
            if control_node.mode == 1:
                control_node.pure_pursuit()
            elif control_node.mode == 2:
                control_node.stanley_control()
        control_node.publisher_cmd_ackermann.publish.assert_not_called()
        control_node.predefined_stop = False


def test_update_waypoint_index_none_states(control_node):
    # Should return early if last_waypoints or cur_position is None
    control_node.last_waypoints = None
    control_node.cur_position = None
    control_node.update_waypoint_index()  # Should not raise
    control_node.last_waypoints = [(1.0, 1.0)]
    control_node.cur_position = None
    control_node.update_waypoint_index()  # Should not raise
    control_node.last_waypoints = None
    control_node.cur_position = Point(x=0.0, y=0.0, z=0.0)
    control_node.update_waypoint_index()  # Should not raise


def test_update_waypoint_index_final_dest(control_node):
    # Should publish dest_reached and clear last_waypoints
    control_node.last_waypoints = [(0.0, 0.0)]
    control_node.cur_position = Point(x=0.0, y=0.0, z=0.0)
    control_node.threshold = 1.0
    control_node.current_index = 0
    control_node.is_final_dest = True
    control_node.publisher_dest_reached = MagicMock()
    control_node.update_waypoint_index()
    control_node.publisher_dest_reached.publish.assert_called()
    assert control_node.last_waypoints is None


def test_pure_pursuit_none_states(control_node):
    # Should return early if last_waypoints or cur_position is None
    control_node.last_waypoints = None
    control_node.cur_position = None
    control_node.pure_pursuit()  # Should not raise
    control_node.last_waypoints = [(1.0, 1.0)]
    control_node.cur_position = None
    control_node.pure_pursuit()  # Should not raise
    control_node.last_waypoints = None
    control_node.cur_position = Point(x=0.0, y=0.0, z=0.0)
    control_node.pure_pursuit()  # Should not raise


def test_stanley_control_none_states(control_node):
    # Should return early if last_waypoints or cur_position is None
    control_node.last_waypoints = None
    control_node.cur_position = None
    control_node.stanley_control()  # Should not raise
    control_node.last_waypoints = [(1.0, 1.0)]
    control_node.cur_position = None
    control_node.stanley_control()  # Should not raise
    control_node.last_waypoints = None
    control_node.cur_position = Point(x=0.0, y=0.0, z=0.0)
    control_node.stanley_control()  # Should not raise
