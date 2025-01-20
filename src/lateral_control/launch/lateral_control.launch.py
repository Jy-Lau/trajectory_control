from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import LogInfo
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    task_arg = DeclareLaunchArgument(
        'steering_angle_limit',  
        default_value='10.0',
        description='Steering angle limit for the lateral control module'
    )
    return LaunchDescription([
        task_arg,
        Node(
            package='lateral_control',
            executable='lateral_control',
            name='lateral_control',
            output='screen',
            parameters=[{'steering_angle_limit': LaunchConfiguration('steering_angle_limit')}]
        ),
        LogInfo(msg="Lateral control node launched successfully!")
    ])
