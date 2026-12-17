# fanuc_cell.launch.py: the WHOLE cell with one command (guide Chapter 11)
#
#   ros2 launch fanuc_mtc fanuc_cell.launch.py                     Gazebo + MoveIt + RViz + bridge + brain
#   ros2 launch fanuc_mtc fanuc_cell.launch.py auto_start:=true    ... and run one cycle by itself
#   ros2 launch fanuc_mtc fanuc_cell.launch.py gazebo_gui:=false   Gazebo without its window (faster)
#   ros2 launch fanuc_mtc fanuc_cell.launch.py gazebo:=false       no Gazebo: mock robot (demo.launch.py)
#
# It only INCLUDES the launch files you already tested:
#   gazebo_moveit.launch.py (Step 5-7) or demo.launch.py (Step 4), and task_manager.launch.py (Step 8).
import os
 
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
 
 
def generate_launch_description():
    moveit_pkg = get_package_share_directory('fanuc_moveit_config')
    mtc_pkg = get_package_share_directory('fanuc_mtc')
 
    gazebo = LaunchConfiguration('gazebo')
 
    # 1. The robot: Gazebo + MoveIt + RViz + grasp bridge ...
    robot_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(moveit_pkg, 'launch', 'gazebo_moveit.launch.py')),
        launch_arguments={'gazebo_gui': LaunchConfiguration('gazebo_gui')}.items(),
        condition=IfCondition(gazebo),
    )
    # ... or the mock robot (MoveIt + RViz, no physics)
    robot_mock = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(moveit_pkg, 'launch', 'demo.launch.py')),
        condition=UnlessCondition(gazebo),
    )
 
    # 2. The brain, a few seconds later so its log does not get lost in the start-up flood.
    #    (It waits for move_group by itself anyway.)
    brain = TimerAction(period=5.0, actions=[
        LogInfo(msg='Starting the task manager (fanuc_mtc) ...'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(mtc_pkg, 'launch', 'task_manager.launch.py')),
            launch_arguments={
                'gazebo': gazebo,
                'auto_start': LaunchConfiguration('auto_start'),
            }.items(),
        ),
    ])
 
    return LaunchDescription([
        DeclareLaunchArgument('gazebo', default_value='true', description='true = Gazebo, false = mock robot'),
        DeclareLaunchArgument('gazebo_gui', default_value='true', description='show the Gazebo window'),
        DeclareLaunchArgument('auto_start', default_value='false', description='run one cycle by itself'),
        robot_gazebo,
        robot_mock,
        brain,
    ])
