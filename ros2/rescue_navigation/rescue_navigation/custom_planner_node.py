"""경계 탐색 + 전역 경로 (src/autonomy/explore.py Explorer, planner.py FrontierPlanner).

구독: /map (custom_slam_node), /slam/pose, /scan, /mission_state (EXPLORE일 때만 운전)
발행: /global_path (Path, map), /cmd_vel (Twist)

지금은 Explorer가 DWA(dwa.py)까지 한 객체로 묶고 있어 이 노드가 /cmd_vel도 낸다.
custom_dwa_node로 지역 회피를 떼어 내는 것은 로드맵 3단계(궤도형 DWA 튜닝)에서 한다.
지도는 /map 메시지(점유 확률 0~100, 모름 −1)에서 점유 격자를 다시 만든다 (확률 1 % 단위로 반올림).
"""

import math
import os
import sys

sys.path.insert(0, os.environ.get("SAR_VISION_ROOT", os.path.expanduser("~/sar_vision")))

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseStamped, Twist  # noqa: E402
from nav_msgs.msg import OccupancyGrid as GridMsg  # noqa: E402
from nav_msgs.msg import Path  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from src.autonomy.explore import Explorer  # noqa: E402
from src.autonomy.grid import OccupancyGrid  # noqa: E402
from src.autonomy.sensors import Scan  # noqa: E402


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def msg_to_grid(m: GridMsg) -> OccupancyGrid:
    w, h, cell = m.info.width, m.info.height, m.info.resolution
    g = OccupancyGrid((m.info.origin.position.x, m.info.origin.position.y), (w * cell, h * cell), cell)
    d = np.asarray(m.data, np.int16).reshape(h, w)
    g.seen = d >= 0
    p = np.clip(np.where(g.seen, d, 50) / 100.0, 0.01, 0.99)
    g.logodds = np.clip(np.log(p / (1 - p)), g.l_min, g.l_max).astype(np.float32)
    g.hits = (g.seen & (d > 50)).astype(np.uint16)
    return g


class PlannerNode(Node):
    def __init__(self):
        super().__init__("custom_planner_node")
        self.ex = Explorer(lambda m: True, local=self.declare_parameter("local", "dwa").value)
        self.grid: OccupancyGrid | None = None
        self.pose: np.ndarray | None = None
        self.state = "EXPLORE"
        self.seq = 0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GridMsg, "/map", self.on_map, latched)
        self.create_subscription(PoseStamped, "/slam/pose", self.on_pose, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
        self.create_subscription(String, "/mission_state", self.on_state, 10)
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_path = self.create_publisher(Path, "/global_path", 10)
        self.pub_done = self.create_publisher(String, "/explore/status", 10)

    def on_map(self, m: GridMsg) -> None:
        self.grid = msg_to_grid(m)

    def on_pose(self, m: PoseStamped) -> None:
        self.pose = np.array([m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation)])

    def on_state(self, m: String) -> None:
        self.state = m.data

    def on_scan(self, m: LaserScan) -> None:
        if self.grid is None or self.pose is None or self.state != "EXPLORE":
            return
        self.seq += 1
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        r = np.array([x if math.isfinite(x) else 0.0 for x in m.ranges], np.float32)
        s = Scan(self.seq, t, self.pose.copy(), self.pose.copy(), m.angle_min, m.angle_increment, m.range_max, r)
        c = self.ex.step(self.grid, self.pose, s, t)
        tw = Twist()
        tw.linear.x, tw.angular.z = float(c.lin), float(c.ang)
        self.pub_cmd.publish(tw)
        path = Path()
        path.header.stamp, path.header.frame_id = m.header.stamp, "map"
        for p in getattr(self.ex.follower, "path", []):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(p[0]), float(p[1])
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.pub_path.publish(path)
        if self.ex.finished:
            self.pub_done.publish(String(data=f"finished:{self.ex.end}"))


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
