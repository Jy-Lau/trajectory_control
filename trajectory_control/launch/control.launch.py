from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import LogInfo
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    task_arg = DeclareLaunchArgument(
        'controller_mode',  
        default_value='1',
        description='Controller mode for the control module (0 for without controller, 1 for Pure Pursuit, 2 for Stanley)'
    )
    return LaunchDescription([
        task_arg,
        Node(
            package='trajectory_control',
            executable='control',
            name='control',
            output='screen',
            parameters=[{'controller_mode': LaunchConfiguration('controller_mode')}]
        ),
        LogInfo(msg="Control node launched successfully!")
    ])
