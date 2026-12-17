import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('fanuc_description')

    # Read the URDF file into a text string
    urdf_path = os.path.join(pkg, 'urdf', 'fanuc.urdf')
    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    rviz_config = os.path.join(pkg, 'rviz', 'view_robot.rviz')

    return LaunchDescription([
        # Publishes the URDF on /robot_description and the TF of every link
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        # A window with one slider per moving joint; publishes /joint_states
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
        ),
        # The 3-D viewer
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
        ),
    ])

