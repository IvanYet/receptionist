"""ROS 2 face bridge. Tk restores calibrated mini display and auto-fullscreens."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='tk'),
        DeclareLaunchArgument('display_index', default_value='1'),
        DeclareLaunchArgument('initial_expression', default_value='sleep'),
        DeclareLaunchArgument('expression_topic', default_value='/robot/face/expression'),
        DeclareLaunchArgument('task_event_topic', default_value='/robot/face/task_event'),
        Node(package='weiheng_face_bridge', executable='face_display',
             name='weiheng_yellow_face_display', output='screen',
             parameters=[{
               'backend': LaunchConfiguration('backend'),
               'display_index': ParameterValue(LaunchConfiguration('display_index'),value_type=int),
               'initial_expression': LaunchConfiguration('initial_expression'),
               'expression_topic': LaunchConfiguration('expression_topic'),
               'task_event_topic': LaunchConfiguration('task_event_topic'),
             }]),
    ])
