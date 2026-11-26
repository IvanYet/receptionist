from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dry_run', default_value='true'),
        DeclareLaunchArgument('serial_port', default_value='/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_50:78:7D:17:3B:84-if00'),
        DeclareLaunchArgument('approval_file', default_value=''),
        DeclareLaunchArgument('plan_file', default_value=''),
        DeclareLaunchArgument('console_joint_hz', default_value='2.0'),
        Node(package='receptionist_arm', executable='receptionist_arm_node',
             name='wei_heng_receptionist_arm', output='screen',
             parameters=[{
                 'dry_run': ParameterValue(LaunchConfiguration('dry_run'), value_type=bool),
                 'serial_port': LaunchConfiguration('serial_port'),
                 'approval_file': LaunchConfiguration('approval_file'),
                 'plan_file': LaunchConfiguration('plan_file'),
                 'console_joint_hz': ParameterValue(LaunchConfiguration('console_joint_hz'), value_type=float),
             }]),
    ])
