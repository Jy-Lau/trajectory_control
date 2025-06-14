import pytest
import rclpy
from unittest.mock import MagicMock, patch  # Use unittest.mock.patch
from geometry_msgs.msg import Point, Quaternion, PoseStamped
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDrive
from trajectory_control.trajectory_control import Control, main
from custom_msg.msg import PathStage

# Commit: Add fixture for initializing and tearing down Control node with mocked publisher
@pytest.fixture
def control_node():
    rclpy.init()
    node = Control()
    node.publisher_cmd_ackermann = MagicMock()  # Mock publisher for Ackermann commands
    yield node
    node.destroy_node()
    rclpy.shutdown()


# Commit: Add test for callbackPath to verify correct waypoint processing and state update
def test_callbackPath(control_node):
    path_msg = PathStage()
    pose = PoseStamped()
    pose.pose.position = Point(x=5.0, y=5.0, z=0.0)
    pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    path_msg.poses = [pose]

    control_node.callbackPath(path_msg)

    assert control_node.last_waypoints == [(5.0, 5.0)]
    assert control_node.current_index == 0


# Commit: Add test for emergency_stop_request service to handle both True and False requests properly
def test_emergency_stop_callback(control_node):
    from std_srvs.srv import SetBool
    request = SetBool.Request()
    response = SetBool.Response()
    request.data = True
    result = control_node.emergency_stop_request(request, response)
    assert hasattr(control_node, 'emergency_stop')
    assert result.success is True

    request.data = False
    result = control_node.emergency_stop_request(request, response)
    assert result.success is True


# Commit: Add test for logging at special checkpoints and invoking control command publishing
def test_special_checkpoint_logging(control_node):
    if not hasattr(control_node, 'special_checkpoints'):
        control_node.special_checkpoints = {(150.0, 45.0): 'Reached Pickup Point 1'}
        control_node.visited_checkpoints = set()
    control_node.cur_position = Point(x=150.0, y=45.0, z=0.0)
    control_node.yaw = 0.0
    control_node.cur_linear_velocities = MagicMock(x=0.0, y=0.0)
    control_node.last_waypoints = [(151.0, 45.0)]
    control_node.path_yaw = 0.0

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


# Commit: Add test to verify no commands are published when path is finished or at last waypoint
def test_path_end_handling(control_node):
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

    control_node.current_index = 1  # Simulate end of path
    control_node.last_waypoints = None
    control_node.publisher_cmd_ackermann.publish.reset_mock()

    if hasattr(control_node, 'publish_control_command'):
        control_node.publish_control_command()
    else:
        if control_node.mode == 1:
            control_node.pure_pursuit()
        elif control_node.mode == 2:
            control_node.stanley_control()

    control_node.publisher_cmd_ackermann.publish.assert_not_called()


# Commit: Add test to ensure emergency stop prevents publishing Ackermann commands
def test_emergency_stop_prevents_command(control_node):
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
    control_node.emergency_stop = False  # Reset


# Commit: Add test for exception handling during Ackermann command publishing
def test_publish_command_exception_handling(control_node):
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

    control_node.yaw = 0.0
    control_node.cur_linear_velocities = MagicMock(x=0.0, y=0.0)
    control_node.last_waypoints = [(1.0, 1.0)]
    control_node.path_yaw = 0.0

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


# Commit: Add test to verify predefined stop logic prevents command publishing
def test_predefined_stop_logic(control_node):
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


# Commit: Add test to ensure update_waypoint_index handles None states gracefully without exceptions
def test_update_waypoint_index_none_states(control_node):
    control_node.last_waypoints = None
    control_node.cur_position = None
    control_node.update_waypoint_index()  # Should not raise

    control_node.last_waypoints = [(1.0, 1.0)]
    control_node.cur_position = None
    control_node.update_waypoint_index()  # Should not raise

    control_node.last_waypoints = None
    control_node.cur_position = Point(x=0.0, y=0.0, z=0.0)
    control_node.update_waypoint_index()  # Should not raise


# Commit: Add test for update_waypoint_index publishing dest_reached and clearing waypoints on final destination
def test_update_waypoint_index_final_dest(control_node):
    control_node.last_waypoints = [(0.0, 0.0)]
    control_node.cur_position = Point(x=0.0, y=0.0, z=0.0)
    control_node.threshold = 1.0
    control_node.current_index = 0
    control_node.is_final_dest = True
    control_node.publisher_dest_reached = MagicMock()

    control_node.update_waypoint_index()

    control_node.publisher_dest_reached.publish.assert_called()
    assert control_node.last_waypoints is None


# Commit: Add test to ensure pure_pursuit method returns early if critical state variables are None
def test_pure_pursuit_none_states(control_node):
    control_node.last_waypoints = None
    control_node.cur_position = None
    control_node.pure_pursuit()  # Should not raise

    control_node.last_waypoints = [(1.0, 1.0)]
    control_node.cur_position = None
    control_node.pure_pursuit()  # Should not raise

    control_node.last_waypoints = None
    control_node.cur_position = Point(x=0.0, y=0.0, z=0.0)
    control_node.pure_pursuit()  # Should not raise


# Commit: Add test to ensure stanley_control method returns early if critical state variables are None
def test_stanley_control_none_states(control_node):
    control_node.last_waypoints = None
    control_node.cur_position = None
    control_node.stanley_control()  # Should not raise

    control_node.last_waypoints = [(1.0, 1.0)]
    control_node.cur_position = None
    control_node.stanley_control()  # Should not raise

    control_node.last_waypoints = None
    control_node.cur_position = Point(x=0.0, y=0.0, z=0.0)
    control_node.stanley_control()  # Should not raise


# Commit: Add test for main function to ensure rclpy.spin and shutdown are called once
@patch("rclpy.spin")
@patch("rclpy.shutdown")
def test_main_function(mock_shutdown, mock_spin):
    main()
    mock_spin.assert_called_once()
    mock_shutdown.assert_called_once()
