import rclpy
import json
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs

CAMERA_FRAME = 'astra_depth_optical_frame'
BASE_FRAME   = 'wx250/base_link'

ROI_X = (-0.80, 0.80)
ROI_Y = (-0.80, 0.80)
ROI_Z = (0.20, 0.90)

CLUSTER_TOLERANCE = 0.06
MIN_CLUSTER_SIZE  = 10

# Shelf slot positions in robot base frame.
# These match the detected centroid values for this camera setup.
SHELF_SLOTS = {
    'jar_A': (0.01,  0.00, 0.05),
    'jar_B': (0.12,  0.29, 0.30),
    'jar_C': (0.50,  0.00, 0.05),
}
SLOT_RADIUS = 0.20
MIN_POINTS  = 1

class PerceptionNode(Node):
    def __init__(self):
        super().__init__('perception_node')
        self.tf_buffer   = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.sub = self.create_subscription(
            PointCloud2,
            '/camera/astra/points',
            self.cloud_callback,
            10)
        self.pub = self.create_publisher(String, '/detected_ingredients', 10)
        self.create_timer(0.5, self.publish_latest)
        self._latest = {}
        self.get_logger().info('PerceptionNode ready.')

    def cloud_callback(self, msg):
        pts = point_cloud2.read_points_numpy(
            msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if pts.shape[0] == 0:
            return

        mask = (
            (pts[:, 0] > ROI_X[0]) & (pts[:, 0] < ROI_X[1]) &
            (pts[:, 1] > ROI_Y[0]) & (pts[:, 1] < ROI_Y[1]) &
            (pts[:, 2] > ROI_Z[0]) & (pts[:, 2] < ROI_Z[1])
        )
        roi = pts[mask]

        self.get_logger().info(
            f"points={pts.shape[0]}, roi={roi.shape[0]}",
            throttle_duration_sec=2.0)

        if roi.shape[0] > 6000:
            step = max(1, roi.shape[0] // 6000)
            roi = roi[::step]

        if roi.shape[0] < MIN_CLUSTER_SIZE:
            return

        clusters = self._cluster(roi)
        self.get_logger().info(
            f"clusters found: {len(clusters)}", throttle_duration_sec=2.0)

        centroids = []
        for cl in clusters:
            if len(cl) < MIN_CLUSTER_SIZE:
                continue
            cx = float(np.mean(cl[:, 0]))
            cy = float(np.mean(cl[:, 1]))
            cz = float(np.mean(cl[:, 2]))

            ps = PoseStamped()
            ps.header.stamp    = self.get_clock().now().to_msg()
            ps.header.frame_id = CAMERA_FRAME
            ps.pose.position.x = cx
            ps.pose.position.y = cy
            ps.pose.position.z = cz
            ps.pose.orientation.w = 1.0

            try:
                ps_base = self.tf_buffer.transform(
                    ps, BASE_FRAME,
                    timeout=rclpy.duration.Duration(seconds=0.1))
            except Exception as e:
                self.get_logger().warn(f'TF transform failed: {e}')
                continue

            bx = float(ps_base.pose.position.x)
            by = float(ps_base.pose.position.y)
            bz = float(ps_base.pose.position.z)

            self.get_logger().info(
                f"centroid base: x={bx:.3f}, y={by:.3f}, z={bz:.3f}")

            centroids.append((bx, by, bz))

        # Slot-prior detection
        result = {}
        for label, (sx, sy, sz) in SHELF_SLOTS.items():
            nearby = [
                (bx, by, bz) for (bx, by, bz) in centroids
                if ((bx-sx)**2 + (by-sy)**2 + (bz-sz)**2) < SLOT_RADIUS**2
            ]
            if len(nearby) >= MIN_POINTS:
                n  = len(nearby)
                cx = sum(p[0] for p in nearby) / n
                cy = sum(p[1] for p in nearby) / n
                cz = sum(p[2] for p in nearby) / n
                result[label] = [round(cx, 4), round(cy, 4), round(cz, 4)]

        self.get_logger().info(f"final detections: {result}")
        if result:
            self._latest.update(result)

    def publish_latest(self):
        if self._latest:
            msg = String()
            msg.data = json.dumps(self._latest)
            self.pub.publish(msg)
            self.get_logger().info(
                f'Detected: {self._latest}', throttle_duration_sec=5.0)

    def _cluster(self, pts):
        visited  = np.zeros(len(pts), dtype=bool)
        clusters = []
        for seed in range(len(pts)):
            if visited[seed]:
                continue
            cluster = []
            queue   = [seed]
            visited[seed] = True
            while queue:
                idx = queue.pop()
                cluster.append(pts[idx])
                dists = np.linalg.norm(pts - pts[idx], axis=1)
                nbrs  = np.where((dists < CLUSTER_TOLERANCE) & ~visited)[0]
                for n in nbrs:
                    visited[n] = True
                    queue.append(n)
            clusters.append(np.array(cluster))
        return clusters


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
