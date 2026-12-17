# Gazebo + robot + controllers (guide: launch/gazebo.launch.py)
import os
 
import yaml
 
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
 
 
def launch_setup(context):
    pkg = get_package_share_directory('fanuc_moveit_config')
    world = LaunchConfiguration('world').perform(context)
    gui = LaunchConfiguration('gazebo_gui').perform(context) == 'true'
 
    # The Gazebo version of the robot description
    moveit_config = (
        MoveItConfigsBuilder('fanuc', package_name='fanuc_moveit_config')
        .robot_description(file_path='config/fanuc.gazebo.urdf.xacro')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )
 
    # 1. Start Gazebo. -r = run at once, -s = server only (no window)
    gz_args = f'-r -v 1 {world}' if gui else f'-r -s -v 1 {world}'
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args}.items(),
    )
 
    # 2. Publish the robot description on /robot_description (and TF)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[moveit_config.robot_description, {'use_sim_time': True}],
    )
 
    # 3. Read /robot_description and create the robot inside Gazebo
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'fanuc'],
        output='screen',
    )
 
    # 4. Bridge between Gazebo and ROS (guide Chapter 7):
    #    the clock (Gazebo -> ROS), and for each part: attach + detach (ROS -> Gazebo), state (Gazebo -> ROS).
    #    The part names are read from workcell.yaml at RUN time. fanuc_moveit_config does not depend
    #    on fanuc_pick_place on purpose, to avoid a dependency circle (guide Chapter 12).
    bridge_args = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    try:
        workcell = os.path.join(get_package_share_directory('fanuc_pick_place'), 'config', 'workcell.yaml')
        with open(workcell) as f:
            part_ids = yaml.safe_load(f)['parts']['ids']
    except Exception as e:  # package not built yet
        print(f'[gazebo.launch.py] no parts bridged: {e}')
        part_ids = []
    for p in part_ids:
        bridge_args += [f'/fanuc/{p}/attach@std_msgs/msg/Empty]gz.msgs.Empty',
                        f'/fanuc/{p}/detach@std_msgs/msg/Empty]gz.msgs.Empty',
                        f'/fanuc/{p}/state@std_msgs/msg/String[gz.msgs.StringMsg']
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=bridge_args,
        output='screen',
    )
 
    # 5. Start the controllers one after the other, after the robot exists
    def spawner(name):
        return Node(package='controller_manager', executable='spawner', arguments=[name])
 
    jsb = spawner('joint_state_broadcaster')
    arm = spawner('fanuc_controller')
    grip = spawner('gripper_controller')
    chain = [
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm])),
        RegisterEventHandler(OnProcessExit(target_action=arm, on_exit=[grip])),
    ]
 
    return [gazebo, robot_state_publisher, spawn, bridge] + chain
 
 
def generate_launch_description():
    pkg = get_package_share_directory('fanuc_moveit_config')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'config', 'fanuc_workcell.sdf')),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
