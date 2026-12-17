# Starts the pick-and-place brain (fanuc_mtc task_manager).
# Start the robot first (Gazebo: gazebo_moveit.launch.py, or mock: demo.launch.py), then this.
#   ros2 launch fanuc_mtc task_manager.launch.py                 (with Gazebo)
#   ros2 launch fanuc_mtc task_manager.launch.py gazebo:=false   (with demo.launch.py)
import os
 
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
 
 
def launch_setup(context):
    gazebo = LaunchConfiguration('gazebo').perform(context).lower() in ('true', '1', 'yes')
    auto_start = LaunchConfiguration('auto_start').perform(context).lower() in ('true', '1', 'yes')
 
    # The SAME robot model as move_group uses
    urdf = 'config/fanuc.gazebo.urdf.xacro' if gazebo else 'config/fanuc.urdf.xacro'
    moveit_config = (
        MoveItConfigsBuilder('fanuc', package_name='fanuc_moveit_config')
        .robot_description(file_path=urdf)
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )
 
    task_yaml = os.path.join(get_package_share_directory('fanuc_mtc'), 'config', 'task.yaml')
 
    task_manager = Node(
        package='fanuc_mtc',
        executable='task_manager',
        name='fanuc_task_manager',
        output='screen',
        parameters=[
            moveit_config.to_dict(),
            task_yaml,
            {
                'use_sim_time': gazebo,
                # world name in fanuc_workcell.sdf; '' = no Gazebo (reset_scene only resets MoveIt)
                'gazebo_world': 'fanuc_workcell' if gazebo else '',
                # true = run one pick-and-place cycle by itself after start-up (Step 9)
                'auto_start': auto_start,
            },
        ],
    )
    return [task_manager]
 
 
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gazebo', default_value='true', description='true = Gazebo, false = mock (demo.launch.py)'),
        DeclareLaunchArgument('auto_start', default_value='false', description='true = start a cycle by itself'),
        OpaqueFunction(function=launch_setup),
    ])
