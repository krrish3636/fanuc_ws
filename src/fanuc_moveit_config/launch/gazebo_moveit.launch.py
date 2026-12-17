# Gazebo + MoveIt + RViz together (the full cell launch comes later)
import os
 
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
 
 
def generate_launch_description():
    pkg = get_package_share_directory('fanuc_moveit_config')
 
    moveit_config = (
        MoveItConfigsBuilder('fanuc', package_name='fanuc_moveit_config')
        .robot_description(file_path='config/fanuc.gazebo.urdf.xacro')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )
 
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'gazebo.launch.py')),
        launch_arguments={'gazebo_gui': LaunchConfiguration('gazebo_gui')}.items(),
    )
 
    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[moveit_config.to_dict(), {'use_sim_time': True,
                    # lets MTC run its plans through move_group (Step 8)
                    'capabilities': 'move_group/ExecuteTaskSolutionCapability'}],
    )
 
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg, 'config', 'moveit.rviz')],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {'use_sim_time': True},
        ],
    )
 
    # Keeps Gazebo's grasp joints in step with MoveIt (Step 7)
    grasp_bridge = Node(
        package='fanuc_gripper_control',
        executable='gazebo_grasp_bridge',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )
 
    return LaunchDescription([
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        gazebo, move_group, rviz, grasp_bridge,
    ])
