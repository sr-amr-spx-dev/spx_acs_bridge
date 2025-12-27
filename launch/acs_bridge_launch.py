# =============================================================================
# @file acs_bridge_launch.py
# @brief ROS2 launch file for ACS Bridge Node
# @author SPX Development Team
# @date 2025-12-27
#
# @copyright Copyright (c) 2025 Syscon Robotics
# @license Apache-2.0
# =============================================================================

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, EnvironmentVariable
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Get package share directory
    pkg_share = get_package_share_directory('spx_acs_bridge')
    
    # Declare launch arguments
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=os.path.join(pkg_share, 'config', 'acs_bridge_config.yaml'),
        description='Path to the configuration file'
    )
    
    robot_id_arg = DeclareLaunchArgument(
        'robot_id',
        default_value=EnvironmentVariable('ROS_HOSTNAME', default_value='R_001'),
        description='Robot identifier'
    )
    
    broker_uri_arg = DeclareLaunchArgument(
        'broker_uri',
        default_value='tcp://192.168.20.36:1883',
        description='MQTT broker URI'
    )
    
    # ACS Bridge Node
    acs_bridge_node = Node(
        package='spx_acs_bridge',
        executable='acs_bridge_node_exe',
        name='acs_bridge_node',
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {
                'robot_id': LaunchConfiguration('robot_id'),
                'mqtt.broker_uri': LaunchConfiguration('broker_uri'),
            }
        ],
    )
    
    return LaunchDescription([
        config_file_arg,
        robot_id_arg,
        broker_uri_arg,
        acs_bridge_node,
    ])
