from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import re
import socket


def get_station_number():
    # Hostnames look like robotics-education-lab<N>; returns 0 if no match
    match = re.search(r'robotics-education-lab(\d+)(?:\..*)?$', socket.gethostname())
    return int(match.group(1)) if match else 0


def generate_launch_description():
    # Declare the launch arguments
    can_port_arg = DeclareLaunchArgument(
        'can_port',
        default_value='can0',
        description='CAN port to be used by the Piper node.'
    )
    auto_enable_arg = DeclareLaunchArgument(
        'auto_enable',
        default_value='true',
        description='Automatically enable the Piper node.'
    )

    rviz_ctrl_flag_arg = DeclareLaunchArgument(
        'rviz_ctrl_flag',
        default_value='false',
        description='Start rviz flag.'
    )

    gripper_exist_arg = DeclareLaunchArgument(
        'gripper_exist',
        default_value='true',
        description='gripper'
    )

    gripper_val_mutiple_arg = DeclareLaunchArgument(
        'gripper_val_mutiple',
        default_value='1',
        description='gripper'
    )

    domain_id_arg = DeclareLaunchArgument(
        'domain_id',
        default_value=str(get_station_number()),
        description='ROS_DOMAIN_ID the broadcast node runs on (0-232). '
                    'Defaults to this station\'s number from the hostname (0 if it has none).'
    )

    # Define the node
    broadcast_node = Node(
        package='piper',
        executable='piper_broadcast_master',
        name='piper_broadcast_master',
        output='screen',
        arguments=['--domain-id', LaunchConfiguration('domain_id')],
        parameters=[{
            'can_port': LaunchConfiguration('can_port'),
            'auto_enable': LaunchConfiguration('auto_enable'),
            'gripper_val_mutiple': LaunchConfiguration('gripper_val_mutiple'),
            'gripper_exist': LaunchConfiguration('gripper_exist'),
        }],
        # remappings=[
        #     ('joint_ctrl_single', '/joint_states'),
        # ]
    )

    # Return the LaunchDescription
    return LaunchDescription([
        can_port_arg,
        auto_enable_arg,
        gripper_exist_arg,
        gripper_val_mutiple_arg,
        domain_id_arg,
        broadcast_node
    ])
