import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    svse_mhe_dir = get_package_share_directory('svse_mhe')
    
    config_file = os.path.join(svse_mhe_dir, 'config', 'svse_mhe_config.yaml')

    return LaunchDescription([
        Node(
            package='svse_mhe',
            executable='svse_mhe',
            name='svse_mhe',
            namespace='svse_mhe',
            output='screen',
            parameters=[config_file]
        )
    ])