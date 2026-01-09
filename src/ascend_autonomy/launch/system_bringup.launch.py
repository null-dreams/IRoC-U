import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import AppendEnvironmentVariable
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    env_name = 'asc_env'
    user_home = os.path.expanduser('~')
    workspace_root = os.path.join(user_home, 'ross', 'IRoC-U')
    venv_site_packages = os.path.join(
        workspace_root,
        env_name,
        'lib',
        'python3.12',
        'site-packages'
    )
    perception_env = os.environ.copy()

    current_pythonpath = perception_env.get('PYTHONPATH', '')
    perception_env['PYTHONPATH'] = f"{venv_site_packages}:{current_pythonpath}"

    return LaunchDescription([
        Node(
            package='ascend_autonomy',
            executable='vio_bridge',
            name='vio_bridge_node',
            output='screen'
        ),

        Node(
            package='ascend_autonomy',
            executable='perception',
            name='perception_node',
            output='screen',
            parameters=[{'model_path': 'yolov8n.pt'}],
            env=perception_env
        ),

        Node(
            package='ascend_autonomy',
            executable='mission_control',
            name='mission_control',
            output='screen'
        )
    ])