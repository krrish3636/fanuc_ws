# MoveIt + mock hardware, no Gazebo (guide: launch/demo.launch.py)
import os
 
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
 
 
def generate_launch_description():
    pkg = get_package_share_directory('fanuc_moveit_config')
 
    # Reads config/fanuc.urdf.xacro, fanuc.srdf, kinematics.yaml, joint_limits.yaml,
    # ompl_planning.yaml and moveit_controllers.yaml into one set of parameters
    moveit_config = (
        MoveItConfigsBuilder('fanuc', package_name='fanuc_moveit_config')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )
 
    # 1. The robot is bolted to the world: publish world -> base_link
    world_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--frame-id', 'world', '--child-frame-id', 'base_link'],
    )
 
    # 2. Publishes the TF of every link from /joint_states
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[moveit_config.robot_description],
    )
 
    # 3. ros2_control with the fake hardware
    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[moveit_config.robot_description,
                    os.path.join(pkg, 'config', 'ros2_controllers.yaml')],
        remappings=[('~/robot_description', '/robot_description')],
    )
 
    # 4. Start the three controllers
    spawners = [
        Node(package='controller_manager', executable='spawner', arguments=[name])
        for name in ['joint_state_broadcaster', 'fanuc_controller', 'gripper_controller']
    ]
 
    # 5. MoveIt's main node
    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[moveit_config.to_dict(),
                    # lets MTC run its plans through move_group (Step 8)
                    {'capabilities': 'move_group/ExecuteTaskSolutionCapability'}],
    )
 
    # 6. RViz with the MotionPlanning display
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
        ],
    )
 
    return LaunchDescription(
        [world_tf, robot_state_publisher, ros2_control_node, move_group, rviz] + spawners
    )
