import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    share = get_package_share_directory('delta_juhdi')
    urdf = open(os.path.join(share, 'urdf', 'irb390.urdf')).read()
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        Node(package='delta_juhdi', executable='delta_demo.py', output='screen'),
        Node(package='rviz2', executable='rviz2'),
    ])
