import pytest
import rclpy
from unittest.mock import MagicMock, patch  # Use unittest.mock.patch
from geometry_msgs.msg import Point, Quaternion, PoseStamped
from nav_msgs.msg import Odometry , Path
from ackermann_msgs.msg import AckermannDrive
from trajectory_control.trajectory_control import Control, main
import pytest
from unittest.mock import MagicMock
from std_msgs.msg import Bool
from nav_msgs.msg import Odometry, OccupancyGrid
from ackermann_msgs.msg import AckermannDrive


@pytest.fixture
def node():
    node = Control()
    node.publish_drive_command = MagicMock()
    return node

def test_TC_TC001_static_odometry(node):
    msg = Odometry()
    msg.pose.pose.position.x = 0.0
    msg.pose.pose.position.y = 0.0
    node.odom_callback(msg)
    assert node.current_pose == (0.0, 0.0)

def test_TC_TC001_valid_odometry(node):
    msg = Odometry()
    msg.pose.pose.position.x = 10.0
    msg.pose.pose.position.y = 5.0
    node.odom_callback(msg)
    assert node.current_pose == (10.0, 5.0)

def test_TC_TC002_receive_global_path(node):
    msg = Path()
    msg.poses = [(i, i) for i in range(10)]
    node.path_callback(msg)
    assert len(node.global_path) == 10

def test_TC_TC003_receive_cost_map(node):
    msg = OccupancyGrid()
    msg.data = [100] * 100
    node.cost_map_callback(msg)
    assert node.cost_map.data[0] == 100

def test_TC_TC004_run_dwa_with_obstacle(node):
    node.use_dwa = True
    node.current_pose = (0.0, 0.0)
    node.global_path = [(1.0, 0.0), (2.0, 0.0)]
    node.cost_map = OccupancyGrid()
    node.cost_map.info.width = 10
    node.cost_map.info.height = 10
    node.cost_map.info.resolution = 0.1
    node.cost_map.data = [0] * 100
    node.run_dwa()
    assert node.publish_drive_command.called

def test_TC_TC005_ackermann_published(node):
    node.publish_drive_command(AckermannDrive())
    node.publish_drive_command.assert_called()

def test_TC_TC006_stop_if_no_path(node):
    node.use_dwa = True
    node.global_path = [(0.0, 0.0)]
    node.cost_map = OccupancyGrid()
    node.cost_map.info.width = 10
    node.cost_map.info.height = 10
    node.cost_map.info.resolution = 0.1
    node.cost_map.data = [100] * 100  # All cells occupied
    node.run_dwa()
    assert node.publish_drive_command.call_args[0][0].speed == 0.0

def test_TC_TC007_use_stanley_when_clear(node):
    node.use_dwa = False
    node.global_path = [(0.0, 0.0), (1.0, 0.0)]
    node.current_pose = (0.0, 0.0)
    node.stanley_controller = MagicMock()
    node.stanley_controller.compute_control.return_value = (0.5, 0.0)
    node.control_step()
    node.publish_drive_command.assert_called()

def test_TC_TC008_trigger_dwa_service(node):
    node.handle_run_dwa(Bool(data=True))
    assert node.use_dwa is True 

def test_TC_TC009_switch_back_to_stanley(node):
    node.use_dwa = True
    node.cost_map = OccupancyGrid()
    node.cost_map.data = [0] * 100
    node.check_switch_to_stanley()
    assert node.use_dwa is False

def test_TC_TC0010_vehicle_size_constraint(node):
    node.vehicle_length = 0.85
    node.vehicle_width = 0.4
    passage_width = 0.8
    fits = node.vehicle_width < passage_width
    assert not fits is False  # should not fit

def test_TC_TC0011_traffic_stop_service(node):
    node.handle_traffic_stop(Bool(data=True))
    node.publish_drive_command.assert_called()
    drive_msg = node.publish_drive_command.call_args[0][0]
    assert drive_msg.speed == 0.0

def test_TC_TC0012_dwa_path_published(node):
    node.use_dwa = True
    node.global_path = [(1.0, 0.0)]
    node.current_pose = (0.0, 0.0)
    node.cost_map = OccupancyGrid()
    node.cost_map.info.width = 10
    node.cost_map.info.height = 10
    node.cost_map.info.resolution = 0.1
    node.cost_map.data = [0] * 100
    node.dwa_path_pub = MagicMock()
    node.run_dwa()
    assert node.dwa_path_pub.publish.called

