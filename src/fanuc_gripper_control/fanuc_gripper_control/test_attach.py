"""test_attach: attach or detach a part IN MOVEIT ONLY, to test the grasp bridge.
 
    ros2 run fanuc_gripper_control test_attach attach lamp_socket
    ros2 run fanuc_gripper_control test_attach detach lamp_socket
 
It never talks to Gazebo. If Gazebo follows, the bridge did its job.
"""
import sys
 
import rclpy
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
 
 
def main():
    if len(sys.argv) < 3 or sys.argv[1] not in ('attach', 'detach'):
        print('usage: test_attach attach|detach <part_name>')
        return
    action, part = sys.argv[1], sys.argv[2]
 
    rclpy.init()
    node = rclpy.create_node('test_attach')
    client = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
    if not client.wait_for_service(timeout_sec=10.0):
        print('move_group is not running (/apply_planning_scene not found)')
        return
 
    aco = AttachedCollisionObject()
    aco.link_name = 'gripper_tcp'
    aco.object.id = part
    aco.object.header.frame_id = 'gripper_tcp'
    scene = PlanningScene(is_diff=True)
    scene.robot_state.is_diff = True
 
    if action == 'attach':
        # A small 5 cm cube held at the TCP, allowed to touch the fingers
        box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.05, 0.05, 0.05])
        aco.object.primitives = [box]
        aco.object.primitive_poses = [aco.object.pose]  # identity pose
        aco.object.operation = CollisionObject.ADD
        aco.touch_links = ['left_finger', 'right_finger', 'gripper_base']
        scene.robot_state.attached_collision_objects = [aco]
    else:
        # Detach from the robot, then remove the object from the world too
        aco.object.operation = CollisionObject.REMOVE
        scene.robot_state.attached_collision_objects = [aco]
        remove = CollisionObject(id=part, operation=CollisionObject.REMOVE)
        scene.world.collision_objects = [remove]
 
    future = client.call_async(ApplyPlanningScene.Request(scene=scene))
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    ok = future.result() is not None and future.result().success
    print(f'{action} {part} in MoveIt: {"OK" if ok else "FAILED"}')
    node.destroy_node()
    rclpy.try_shutdown()
 
 
if __name__ == '__main__':
    main()
