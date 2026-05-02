import rclpy
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import Pose
from std_msgs.msg import Bool, Float32
from moveit_msgs.msg import CollisionObject, PlanningScene
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener, LookupException, ExtrapolationException

BASE_FRAME   = 'wx250/base_link'
CAMERA_FRAME = 'astra_depth_optical_frame'
EE_FRAME     = 'wx250/ee_gripper_link'

SLOW_DIST = 0.30
STOP_DIST = 0.05

# Known static object positions in base frame – excluded from safety detection
STATIC_OBJECTS = [
    (0.01,  0.00, 0.05),
    (0.12,  0.29, 0.30),
    (0.50,  0.00, 0.05),
]
STATIC_RADIUS  = 0.08
TABLE_Z_MAX    = 0.06
MIN_HUMAN_PTS  = 30
CLUSTER_TOL    = 0.06


class SafetyControllerNode(Node):
    def __init__(self):
        super().__init__('safety_controller_node')
        self.tf_buffer   = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._ee_pos     = None
        self._cam_tf     = None

        self.create_subscription(
            PointCloud2, '/camera/astra/points', self.cloud_cb, 10)

        self._alert_pub = self.create_publisher(Bool,          '/safety_alert',  10)
        self._speed_pub = self.create_publisher(Float32,       '/speed_override', 10)
        self._scene_pub = self.create_publisher(PlanningScene, '/planning_scene', 10)

        self.create_timer(0.1, self._update_tf)
        self.get_logger().info(
            f'SafetyController ready. Slow at {SLOW_DIST} m | Stop at {STOP_DIST} m')

    def _update_tf(self):
        try:
            self._cam_tf = self.tf_buffer.lookup_transform(
                BASE_FRAME, CAMERA_FRAME, rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.05))
            ee_tf = self.tf_buffer.lookup_transform(
                BASE_FRAME, EE_FRAME, rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.05))
            t = ee_tf.transform.translation
            self._ee_pos = (t.x, t.y, t.z)
        except (LookupException, ExtrapolationException):
            pass

    def cloud_cb(self, msg):
        if self._cam_tf is None or self._ee_pos is None:
            return

        pts = point_cloud2.read_points_numpy(
            msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if pts.shape[0] == 0:
            return

        # Transform to base frame
        tr = self._cam_tf.transform.translation
        q  = self._cam_tf.transform.rotation
        r  = self._quat_to_matrix(q.x, q.y, q.z, q.w)

        dynamic = []
        for pt in pts:
            cx, cy, cz = pt
            bx = r[0][0]*cx + r[0][1]*cy + r[0][2]*cz + tr.x
            by = r[1][0]*cx + r[1][1]*cy + r[1][2]*cz + tr.y
            bz = r[2][0]*cx + r[2][1]*cy + r[2][2]*cz + tr.z
            if not self._is_static(bx, by, bz):
                dynamic.append((bx, by, bz))

        if len(dynamic) < MIN_HUMAN_PTS:
            self._publish_clear()
            return

        clusters  = self._cluster(dynamic)
        ex, ey, ez = self._ee_pos
        min_dist  = float('inf')
        closest   = None

        for cl in clusters:
            if len(cl) < MIN_HUMAN_PTS:
                continue
            n   = len(cl)
            ccx = sum(p[0] for p in cl) / n
            ccy = sum(p[1] for p in cl) / n
            ccz = sum(p[2] for p in cl) / n
            d   = ((ccx-ex)**2 + (ccy-ey)**2 + (ccz-ez)**2) ** 0.5
            if d < min_dist:
                min_dist, closest = d, cl

        if closest is None or min_dist > SLOW_DIST:
            self._publish_clear()
            return

        if min_dist <= STOP_DIST:
            speed = 0.0; alert = True
            self.get_logger().warn(
                f'EMERGENCY STOP – human {min_dist:.3f} m from gripper')
        else:
            speed = (min_dist - STOP_DIST) / (SLOW_DIST - STOP_DIST)
            alert = False
            self.get_logger().info(
                f'Human {min_dist:.3f} m -> speed {speed:.2f}',
                throttle_duration_sec=1.0)

        a = Bool();    a.data = alert;         self._alert_pub.publish(a)
        s = Float32(); s.data = float(speed);  self._speed_pub.publish(s)
        if closest:
            self._publish_collision_box(closest)

    def _is_static(self, bx, by, bz):
        if bz < TABLE_Z_MAX:
            return True
        for (sx, sy, sz) in STATIC_OBJECTS:
            if (bx-sx)**2 + (by-sy)**2 + (bz-sz)**2 < STATIC_RADIUS**2:
                return True
        return False

    def _publish_clear(self):
        a = Bool();    a.data = False; self._alert_pub.publish(a)
        s = Float32(); s.data = 1.0;  self._speed_pub.publish(s)

    def _publish_collision_box(self, cluster):
        xs = [p[0] for p in cluster]
        ys = [p[1] for p in cluster]
        zs = [p[2] for p in cluster]
        mn = (min(xs), min(ys), min(zs))
        mx = (max(xs), max(ys), max(zs))
        centre = ((mn[0]+mx[0])/2, (mn[1]+mx[1])/2, (mn[2]+mx[2])/2)
        size   = (mx[0]-mn[0]+0.05, mx[1]-mn[1]+0.05, mx[2]-mn[2]+0.05)

        co = CollisionObject()
        co.header.frame_id = BASE_FRAME
        co.header.stamp    = self.get_clock().now().to_msg()
        co.id              = 'human_hand'
        co.operation       = CollisionObject.ADD

        box = SolidPrimitive()
        box.type       = SolidPrimitive.BOX
        box.dimensions = [float(s) for s in size]
        co.primitives.append(box)

        p = Pose()
        p.position.x = centre[0]
        p.position.y = centre[1]
        p.position.z = centre[2]
        p.orientation.w = 1.0
        co.primitive_poses.append(p)

        scene = PlanningScene()
        scene.world.collision_objects.append(co)
        scene.is_diff = True
        self._scene_pub.publish(scene)

    def _cluster(self, pts):
        visited  = [False] * len(pts)
        clusters = []
        for i in range(len(pts)):
            if visited[i]:
                continue
            cl = []; q = [i]; visited[i] = True
            while q:
                idx = q.pop(); cl.append(pts[idx])
                px, py, pz = pts[idx]
                for j, p2 in enumerate(pts):
                    if not visited[j]:
                        dx = p2[0]-px; dy = p2[1]-py; dz = p2[2]-pz
                        if dx*dx + dy*dy + dz*dz < CLUSTER_TOL**2:
                            visited[j] = True; q.append(j)
            clusters.append(cl)
        return clusters

    def _quat_to_matrix(self, qx, qy, qz, qw):
        return [
            [1-2*(qy*qy+qz*qz), 2*(qx*qy-qz*qw),   2*(qx*qz+qy*qw)],
            [2*(qx*qy+qz*qw),   1-2*(qx*qx+qz*qz), 2*(qy*qz-qx*qw)],
            [2*(qx*qz-qy*qw),   2*(qy*qz+qx*qw),   1-2*(qx*qx+qy*qy)],
        ]


def main(args=None):
    rclpy.init(args=args)
    node = SafetyControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
