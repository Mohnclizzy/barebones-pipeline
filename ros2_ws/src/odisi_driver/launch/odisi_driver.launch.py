from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('odisi_driver')
    params_file = os.path.join(pkg_share, 'config', 'params.yaml')
    env_overrides = {
        'host': os.environ.get('LUNA_HOST', '127.0.0.1'),
        'port': int(os.environ.get('LUNA_PORT', '50000')),
    }
    params_list = [params_file] if os.path.isfile(params_file) else []
    params_list.append(env_overrides)
    return LaunchDescription([
        Node(
            package='odisi_driver',
            executable='driver',
            name='odisi_driver',
            output='screen',
            parameters=params_list
        )
    ])
