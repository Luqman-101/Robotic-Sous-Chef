import rclpy
import yaml
import json
from rclpy.action import ActionClient
from rclpy.node   import Node
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints, JointConstraint, PositionConstraint,
    OrientationConstraint, BoundingVolume)
from shape_msgs.msg    import SolidPrimitive
from geometry_msgs.msg import Pose, Point, Quaternion
from std_msgs.msg      import Bool, Float32, String
from gazebo_msgs.srv   import DeleteEntity
from enum import Enum, auto

FRAME_ID      = 'wx250/base_link'
ARM_GROUP     = 'interbotix_arm'
GRIPPER_GROUP = 'interbotix_gripper'
EE_LINK       = 'wx250/ee_gripper_link'

GRIPPER_OPEN   = 0.037
GRIPPER_CLOSED = 0.022

POSE_HOME = {
    'position':    (0.30, 0.0, 0.25),
    'orientation': (0.0, 0.707, 0.0, 0.707)
}
POSE_HANDOFF = {
    'position':    (0.20, 0.15, 0.30),
    'orientation': (0.0, 0.707, 0.0, 0.707)
}

APPROACH_HEIGHT = 0.18

class State(Enum):
    IDLE             = auto()
    INVENTORY_CHECK  = auto()
    FETCH_INGREDIENT = auto()
    HANDOFF_WAIT     = auto()
    CLEANUP          = auto()
    SAFETY_HOLD      = auto()

class SousChefNode(Node):

    def __init__(self):
        super().__init__('sous_chef_node')

        self._ac = ActionClient(self, MoveGroup, '/move_action')
        self.get_logger().info('Waiting for /move_action ...')
        self._ac.wait_for_server()
        self.get_logger().info('MoveIt connected.')

        self._delete_client = self.create_client(
            DeleteEntity, '/gazebo/delete_entity')

        self.create_subscription(
            String, '/detected_ingredients', self._ingredients_cb, 10)
        self.create_subscription(
            Bool, '/handoff_ack', self._handoff_ack_cb, 10)
        self.create_subscription(
            Bool, '/cleanup_signal', self._cleanup_cb, 10)
        self.create_subscription(
            String, '/recipe_path', self._recipe_cb, 10)
        self.create_subscription(
            Bool, '/safety_alert', self._safety_cb, 10)
        self.create_subscription(
            Float32, '/speed_override', self._speed_cb, 10)

        self._state_pub   = self.create_publisher(String, '/fsm_state',      10)
        self._handoff_pub = self.create_publisher(String, '/handoff_status', 10)

        self.state             = State.IDLE
        self.recipe_steps      = []
        self.step_idx          = 0
        self.detected          = {}
        self.original_poses    = {}
        self.fetched_order     = []
        self._speed            = 1.0
        self._pre_safety_state = State.IDLE
        self._timers           = []
        self._seq_steps        = []
        self._seq_idx          = 0
        self._seq_done_cb      = None

        self.get_logger().info('SousChefNode ready. Waiting for /recipe_path')
        self._pub_state()
        self.create_timer(1.0, self._pub_state)

    def _ingredients_cb(self, msg):
        try:
            self.detected = json.loads(msg.data)
        except Exception:
            pass

    def _recipe_cb(self, msg):
        if self.state != State.IDLE:
            self.get_logger().warn('Recipe received but FSM not idle – ignoring.')
            return
        self._load_recipe(msg.data.strip())

    def _handoff_ack_cb(self, msg):
        if self.state == State.HANDOFF_WAIT and msg.data:
            self.get_logger().info('Handoff acknowledged.')
            self.step_idx += 1
            self._transition(State.FETCH_INGREDIENT)
            self._run_recipe_step()

    def _cleanup_cb(self, msg):
        if msg.data and self.state == State.IDLE:
            self._transition(State.CLEANUP)
            self._do_cleanup()

    def _safety_cb(self, msg):
        if msg.data and self.state not in (State.SAFETY_HOLD, State.IDLE):
            self._pre_safety_state = self.state
            self._transition(State.SAFETY_HOLD)
        elif not msg.data and self.state == State.SAFETY_HOLD:
            self.get_logger().info('Workspace clear – resuming.')
            self._transition(self._pre_safety_state)
            self._run_recipe_step()

    def _speed_cb(self, msg):
        self._speed = max(0.0, min(1.0, float(msg.data)))

    def _transition(self, new_state):
        self.get_logger().info(
            f'FSM: {self.state.name} -> {new_state.name}')
        self.state = new_state
        self._pub_state()

    def _pub_state(self):
        m = String(); m.data = self.state.name
        self._state_pub.publish(m)

    def _load_recipe(self, path):
        self._transition(State.INVENTORY_CHECK)
        try:
            with open(path, 'r') as f:
                recipe = yaml.safe_load(f)
        except Exception as e:
            self.get_logger().error(f'Cannot open recipe: {e}')
            self._transition(State.IDLE); return

        self.recipe_steps  = recipe.get('steps', [])
        self.step_idx      = 0
        self.fetched_order = []

        missing = []
        for step in self.recipe_steps:
            if step.get('action') == 'fetch':
                name = step['ingredient']
                if name not in self.detected:
                    missing.append(name)
                else:
                    self.original_poses[name] = self.detected[name]

        if missing:
            self.get_logger().error(
                f'INVENTORY FAIL – missing: {missing}. '
                f'Detected: {list(self.detected.keys())}')
            self._transition(State.IDLE); return

        self.get_logger().info(
            f'Inventory OK – {len(self.recipe_steps)} steps. Starting.')
        self._transition(State.FETCH_INGREDIENT)
        self._run_recipe_step()

    def _run_recipe_step(self):
        if self.state == State.SAFETY_HOLD:
            return

        if self.step_idx >= len(self.recipe_steps):
            self.get_logger().info('Recipe complete. Returning home.')
            self._run_sequence(
                [('arm', POSE_HOME), ('gripper', GRIPPER_OPEN)],
                done_cb=lambda: self._transition(State.IDLE))
            return

        step   = self.recipe_steps[self.step_idx]
        action = step['action']

        if action == 'fetch':
            name  = step['ingredient']
            label = step.get('label', name)
            self.get_logger().info(
                f"Step {self.step_idx+1}: fetch '{label}' ({name})")
            self._transition(State.FETCH_INGREDIENT)
            self._fetch(name)

        elif action == 'cleanup':
            self._transition(State.CLEANUP)
            self._do_cleanup()

    def _fetch(self, name):
        if name not in self.detected:
            self.get_logger().error(f'{name} not detected – cannot fetch.')
            return

        x, y, z = self.detected[name]

        approach = {'position': (x, y, z + APPROACH_HEIGHT),
                    'orientation': (0.0, 1.0, 0.0, 0.0)}
        grasp    = {'position': (x, y, z + 0.01),
                    'orientation': (0.0, 1.0, 0.0, 0.0)}

        sequence = [
            ('arm',     approach),
            ('gripper', GRIPPER_OPEN),
            ('arm',     grasp),
            ('gripper', GRIPPER_CLOSED),
            ('arm',     approach),
            ('arm',     POSE_HANDOFF),
        ]

        self.fetched_order.append(name)
        self._run_sequence(sequence, done_cb=self._arrive_handoff)

    def _delete_jar(self, name):
        req = DeleteEntity.Request()
        req.name = name
        self._delete_client.call_async(req)
        self.get_logger().info(f'Deleted {name} from Gazebo')

    def _arrive_handoff(self):
        self._transition(State.HANDOFF_WAIT)
        if self.fetched_order:
            self._delete_jar(self.fetched_order[-1])
        m = String(); m.data = f'Ready at step {self.step_idx+1}'
        self._handoff_pub.publish(m)
        self.get_logger().info(
            'At handoff zone – waiting for /handoff_ack (true) ...')

    def _do_cleanup(self):
        self.get_logger().info('Cleanup: returning home.')
        self.fetched_order = []
        self._run_sequence(
            [('arm', POSE_HOME), ('gripper', GRIPPER_OPEN)],
            done_cb=lambda: self._transition(State.IDLE))

    def _run_sequence(self, steps, done_cb=None):
        self._seq_steps   = steps
        self._seq_idx     = 0
        self._seq_done_cb = done_cb
        self._timers      = []
        self._exec_step()

    def _exec_step(self):
        if self._seq_idx >= len(self._seq_steps):
            if self._seq_done_cb:
                self._seq_done_cb()
            return

        stype, sdata = self._seq_steps[self._seq_idx]
        n = self._seq_idx + 1
        self.get_logger().info(
            f'  Motion {n}/{len(self._seq_steps)}: {stype}')

        if stype == 'arm':
            goal = self._build_arm_goal(sdata)
        else:
            goal = self._build_gripper_goal(sdata)

        fut = self._ac.send_goal_async(goal)
        fut.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future):
        gh = future.result()
        if not gh.accepted:
            self.get_logger().warn('Goal rejected – retrying in 2 s ...')
            t = self.create_timer(2.0, self._retry)
            self._timers.append(t)
            return
        rf = gh.get_result_async()
        rf.add_done_callback(self._result_cb)

    def _retry(self):
        for t in self._timers: self.destroy_timer(t)
        self._timers = []
        self._exec_step()

    def _result_cb(self, future):
        res = future.result()
        n   = self._seq_idx + 1
        if res.status == 4:
            self.get_logger().info(f'  Step {n} succeeded.')
        else:
            self.get_logger().warn(f'  Step {n} status={res.status}')
        self._seq_idx += 1
        self._exec_step()

    def _build_arm_goal(self, pose_dict):
        px, py, pz      = pose_dict['position']
        qx, qy, qz, qw = pose_dict['orientation']

        goal = MoveGroup.Goal()
        req  = goal.request
        req.group_name              = ARM_GROUP
        req.num_planning_attempts   = 20
        req.allowed_planning_time   = 15.0
        req.max_velocity_scaling_factor     = self._speed * 0.3
        req.max_acceleration_scaling_factor = self._speed * 0.3

        pc = PositionConstraint()
        pc.header.frame_id = FRAME_ID
        pc.link_name       = EE_LINK
        pc.target_point_offset.x = 0.0
        pc.target_point_offset.y = 0.0
        pc.target_point_offset.z = 0.0

        bv  = BoundingVolume()
        sp  = SolidPrimitive()
        sp.type       = SolidPrimitive.SPHERE
        sp.dimensions = [0.05]
        bv.primitives.append(sp)
        spose = Pose()
        spose.position = Point(x=px, y=py, z=pz)
        bv.primitive_poses.append(spose)
        pc.constraint_region = bv
        pc.weight = 1.0

        oc = OrientationConstraint()
        oc.header.frame_id           = FRAME_ID
        oc.link_name                 = EE_LINK
        oc.orientation               = Quaternion(x=qx, y=qy, z=qz, w=qw)
        oc.absolute_x_axis_tolerance = 0.8
        oc.absolute_y_axis_tolerance = 0.8
        oc.absolute_z_axis_tolerance = 0.8
        oc.weight                    = 0.5

        constraint = Constraints()
        constraint.position_constraints.append(pc)
        constraint.orientation_constraints.append(oc)
        req.goal_constraints.append(constraint)

        goal.planning_options.plan_only       = False
        goal.planning_options.replan          = True
        goal.planning_options.replan_attempts = 3
        return goal

    def _build_gripper_goal(self, gripper_pos):
        goal = MoveGroup.Goal()
        req  = goal.request
        req.group_name                      = GRIPPER_GROUP
        req.num_planning_attempts           = 5
        req.allowed_planning_time           = 5.0
        req.max_velocity_scaling_factor     = 0.5
        req.max_acceleration_scaling_factor = 0.5

        jc = JointConstraint()
        jc.joint_name      = 'left_finger'
        jc.position        = gripper_pos
        jc.tolerance_above = 0.005
        jc.tolerance_below = 0.005
        jc.weight          = 1.0

        constraint = Constraints()
        constraint.joint_constraints.append(jc)
        req.goal_constraints.append(constraint)

        goal.planning_options.plan_only = False
        goal.planning_options.replan    = False
        return goal


def main(args=None):
    rclpy.init(args=args)
    node = SousChefNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
