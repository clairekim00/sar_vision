"""직접 구현한 스캔 정합(src/autonomy/slam.py ScanMatcher) + 점유 격자(grid.py)를 ROS 2 노드로.

구독: /scan, /odometry/filtered (EKF — 스캔 사이 예측에 씀)
발행: /map (OccupancyGrid, 2 Hz), /slam/pose (PoseStamped, map), TF map → odom
루프 클로저(loop.py)는 아직 연결하지 않음 (Unity 실주행 성공 0회 원인 조사가 먼저, docs/FINDINGS.md).
"""

import math
import os
import sys

sys.path.insert(0, os.environ.get("SAR_VISION_ROOT", os.path.expanduser("~/sar_vision")))

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseStamped, Quaternion, TransformStamped  # noqa: E402
from nav_msgs.msg import OccupancyGrid as GridMsg  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from tf2_ros import TransformBroadcaster  # noqa: E402

from src.autonomy.grid import OccupancyGrid  # noqa: E402
from src.autonomy.mapping import DEFAULT_AREA  # noqa: E402
from src.autonomy.sensors import Scan  # noqa: E402
from src.autonomy.slam import ScanMatcher, compose, relative  # noqa: E402


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def quat(yaw: float) -> Quaternion:
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def grid_to_msg(g: OccupancyGrid, stamp) -> GridMsg:
    m = GridMsg()
    m.header.stamp, m.header.frame_id = stamp, "map"
    m.info.resolution = float(g.cell)
    m.info.width, m.info.height = g.w, g.h
    m.info.origin.position.x, m.info.origin.position.y = float(g.origin[0]), float(g.origin[1])
    m.info.origin.orientation.w = 1.0
    d = np.clip(np.rint(g.probability() * 100), 0, 100).astype(np.int8)
    d[~g.seen] = -1
    m.data = d.ravel().tolist()
    return m


class SlamNode(Node):
    def __init__(self):
        super().__init__("custom_slam_node")
        cell = float(self.declare_parameter("cell", 0.5).value)
        (x0, y0), (x1, y1) = DEFAULT_AREA
        self.grid = OccupancyGrid((x0, y0), (x1 - x0, y1 - y0), cell)
        self.matcher = ScanMatcher((x0, y0), (x1 - x0, y1 - y0))
        self.odoms: dict[int, np.ndarray] = {}         # 타임스탬프(ns) → EKF 위치. 브리지가 스캔과 같은 시각으로 냄
        self.pending: list[LaserScan] = []             # 짝이 되는 EKF 위치가 아직 안 온 스캔
        self.pose: np.ndarray | None = None
        self.seq = 0
        self.tf = TransformBroadcaster(self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_map = self.create_publisher(GridMsg, "/map", latched)
        self.pub_pose = self.create_publisher(PoseStamped, "/slam/pose", 10)
        self.create_subscription(Odometry, "/odometry/filtered", self.on_odom, 20)
        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
        self.create_timer(0.5, self.publish_map)

    @staticmethod
    def _ns(stamp) -> int:
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def on_odom(self, m: Odometry) -> None:
        self.odoms[self._ns(m.header.stamp)] = np.array([m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation)])
        if len(self.odoms) > 50:
            del self.odoms[min(self.odoms)]
        self._drain()

    def on_scan(self, m: LaserScan) -> None:
        self.pending.append(m)
        self._drain()

    def _drain(self) -> None:
        """스캔과 같은 시각의 EKF 위치가 오면 순서대로 처리. 0.5초 넘게 짝이 없으면 가장 가까운 이전 위치로."""
        while self.pending:
            m = self.pending[0]
            t = self._ns(m.header.stamp)
            if t in self.odoms:
                odom = self.odoms[t]
            elif self.odoms and max(self.odoms) - t > 500_000_000:
                older = [k for k in self.odoms if k <= t]
                if not older:
                    self.pending.pop(0)
                    continue
                odom = self.odoms[max(older)]
            else:
                return
            self.pending.pop(0)
            self.process(m, odom)

    def process(self, m: LaserScan, odom: np.ndarray) -> None:
        self.odom = odom
        self.seq += 1
        r = np.array([x if math.isfinite(x) else 0.0 for x in m.ranges], np.float32)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        s = Scan(self.seq, t, self.odom.copy(), self.odom.copy(), m.angle_min, m.angle_increment, m.range_max, r)  # gt 자리는 안 씀
        self.pose = self.matcher.update(s)
        self.grid.integrate(s, self.pose)
        # map → odom = slam ⊕ odom⁻¹
        mo = compose(self.pose, relative(self.odom, np.zeros(3)))
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = m.header.stamp, "map", "odom"
        tf.transform.translation.x, tf.transform.translation.y = float(mo[0]), float(mo[1])
        tf.transform.rotation = quat(float(mo[2]))
        self.tf.sendTransform(tf)
        p = PoseStamped()
        p.header.stamp, p.header.frame_id = m.header.stamp, "map"
        p.pose.position.x, p.pose.position.y = float(self.pose[0]), float(self.pose[1])
        p.pose.orientation = quat(float(self.pose[2]))
        self.pub_pose.publish(p)

    def publish_map(self) -> None:
        if self.pose is not None:
            self.pub_map.publish(grid_to_msg(self.grid, self.get_clock().now().to_msg()))


def main(args=None):
    rclpy.init(args=args)
    node = SlamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
