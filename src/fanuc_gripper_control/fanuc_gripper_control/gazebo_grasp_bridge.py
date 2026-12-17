"""gazebo_grasp_bridge: makes Gazebo agree with MoveIt about which part is held (guide Chapter 10).
 
MoveIt is the ONE authority. Every 1/20 s we ask move_group which objects are attached to the
robot. As soon as that changes (and again every 0.5 s while Gazebo disagrees) we send
/fanuc/<part>/attach or /detach.
At start-up MoveIt holds nothing, so every part gets "detach" until Gazebo answers "detached".
"""
import os
 
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from rclpy.node import Node
from std_msgs.msg import Empty, String
 
 
class Part:
    """What we know about one part."""
 
    def __init__(self, name):
        self.name = name
        self.moveit_attached = False   # what MoveIt says (the truth)
        self.gazebo_state = 'unknown'  # what Gazebo last told us: attached / detached / unknown
        self.requests_sent = 0
 
 
class GazeboGraspBridge(Node):
 
    def __init__(self):
        super().__init__('gazebo_grasp_bridge')
 
        # Part names: from the parameter, or else from workcell.yaml.
        # An empty list default must be declared BY TYPE: rclpy cannot guess the type of []
        # (guide Chapter 12, "Empty list parameter crashed").
        self.declare_parameter(
            'object_ids', descriptor=ParameterDescriptor(type=ParameterType.PARAMETER_STRING_ARRAY))
        try:
            ids = list(self.get_parameter('object_ids').value)
        except rclpy.exceptions.ParameterUninitializedException:
            ids = []  # declared without a value: nobody set it
        ids = ids or self.read_ids_from_workcell()
        self.parts = {name: Part(name) for name in ids}
 
        self.attach_pub, self.detach_pub = {}, {}
        for name in self.parts:
            self.attach_pub[name] = self.create_publisher(Empty, f'/fanuc/{name}/attach', 10)
            self.detach_pub[name] = self.create_publisher(Empty, f'/fanuc/{name}/detach', 10)
            self.create_subscription(
                String, f'/fanuc/{name}/state',
                lambda msg, n=name: self.on_gazebo_state(n, msg), 10)
        self.status_pub = self.create_publisher(String, '/fanuc/grasp_state', 10)
 
        self.scene_client = self.create_client(GetPlanningScene, '/get_planning_scene')
        self.pending = None   # the MoveIt request we are waiting for, if any
        self.create_timer(0.05, self.ask_moveit)     # 20 Hz
        self.create_timer(0.5, self.sync_gazebo)     # 2 Hz
        self.get_logger().info(f'Watching parts: {", ".join(self.parts)}')
 
    def read_ids_from_workcell(self):
        path = os.path.join(get_package_share_directory('fanuc_pick_place'), 'config', 'workcell.yaml')
        with open(path) as f:
            return yaml.safe_load(f)['parts']['ids']
 
    # ---------- Gazebo -> us ----------
    def on_gazebo_state(self, name, msg):
        part = self.parts[name]
        if part.gazebo_state != msg.data:
            self.get_logger().info(f'Gazebo: {name} is now {msg.data}')
        part.gazebo_state = msg.data
        part.requests_sent = 0
 
    # ---------- MoveIt -> us ----------
    def ask_moveit(self):
        if self.pending is not None or not self.scene_client.service_is_ready():
            return  # still waiting for the last answer, or MoveIt is not up yet
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        self.pending = self.scene_client.call_async(request)
        self.pending.add_done_callback(self.on_moveit_answer)
 
    def on_moveit_answer(self, future):
        self.pending = None
        try:
            scene = future.result().scene
        except Exception as e:
            self.get_logger().warn(f'get_planning_scene failed: {e}')
            return
        attached_ids = {a.object.id for a in scene.robot_state.attached_collision_objects}
        changed = False
        for part in self.parts.values():
            now = part.name in attached_ids
            if now != part.moveit_attached:
                changed = True
                part.requests_sent = 0
            part.moveit_attached = now
        if changed:
            self.sync_gazebo()  # tell Gazebo at once: the arm is about to move (Step 8)
 
    # ---------- us -> Gazebo ----------
    def sync_gazebo(self):
        lines = []
        for part in self.parts.values():
            want = 'attached' if part.moveit_attached else 'detached'
            if part.gazebo_state != want:
                # Gazebo disagrees (or has not told us yet): send the command again
                (self.attach_pub if part.moveit_attached else self.detach_pub)[part.name].publish(Empty())
                part.requests_sent += 1
                if part.requests_sent == 1:
                    self.get_logger().info(f'MoveIt says {part.name} is {want}: telling Gazebo')
            lines.append(f'{part.name}: moveit={want} gazebo={part.gazebo_state}')
        self.status_pub.publish(String(data=' | '.join(lines)))
 
 
def main():
    rclpy.init()
    node = GazeboGraspBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
 
 
if __name__ == '__main__':
    main()
