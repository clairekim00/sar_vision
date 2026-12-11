"""요구조자 위치: 탐지(로봇 기준) → 스캔 정합 위치로 지도 좌표 → 같은 사람 관측을 군집 (src/autonomy/localize.py SurvivorMap).

구독: /victim_detections (vision_msgs/Detection3DArray, base_link — 지금은 sim2d 브리지가 냄), /slam/pose (map)
발행: /victims (MarkerArray, RViz2: 확정 = 초록 구, 의심 = 노란 구, 관측 수 글자), /victim_pose (PoseStamped, 군집이 확정될 때 한 번 → mission_manager)
확정·의심 기준은 sim2d·Unity 주행과 같음 (SurvivorMap.suspects: 관측 40번 이상 확정, 4 m 안 확정 군집은 한 사람).
Unity 소스: YOLO 탐지는 아직 기존 python main.py 파이프라인에서만 돎 (/camera/image_raw → 탐지 → /victim_detections 연결은 다음 단계).
"""

import math
import os
import sys

sys.path.insert(0, os.environ.get("SAR_VISION_ROOT", os.path.expanduser("~/sar_vision")))

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rclpy.node import Node  # noqa: E402
from vision_msgs.msg import Detection3DArray  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402

from src.autonomy.localize import SurvivorMap  # noqa: E402
from src.autonomy.slam import compose  # noqa: E402


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class VictimDetectorNode(Node):
    def __init__(self):
        super().__init__("victim_detector_node")
        self.map = SurvivorMap()
        self.pose: np.ndarray | None = None
        self.fid = 0
        self.reported: list[np.ndarray] = []           # /victim_pose로 이미 알린 위치
        self.merge_r = 4.0                              # 이 거리(m) 안 확정 군집은 한 사람 (explore.py rth_merge_r과 같음)
        self.pub_markers = self.create_publisher(MarkerArray, "/victims", 10)
        self.pub_victim = self.create_publisher(PoseStamped, "/victim_pose", 10)
        self.create_subscription(PoseStamped, "/slam/pose", self.on_pose, 10)
        self.create_subscription(Detection3DArray, "/victim_detections", self.on_dets, 20)
        self.create_timer(1.0, self.publish)

    def on_pose(self, m: PoseStamped) -> None:
        self.pose = np.array([m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation)])

    def on_dets(self, m: Detection3DArray) -> None:
        # shortcut: 가장 최근 /slam/pose (10 Hz)를 씀 — 탐지 시각과 최대 0.1초 차이, 빠르게 돌 때 오차가 크면 타임스탬프로 짝 맞추기
        if self.pose is None or not m.detections:
            return
        self.fid += 1
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        for d in m.detections:
            fx, ly = d.bbox.center.position.x, d.bbox.center.position.y
            conf = d.results[0].hypothesis.score if d.results else 0.5
            p = compose(self.pose, np.array([fx, ly, 0.0]))
            self.map.add(float(p[0]), float(p[1]), float(conf), float(math.hypot(fx, ly)), t, self.fid)

    def publish(self) -> None:
        sus, _ = self.map.suspects()
        # 한 사람의 관측이 군집 여러 개로 나뉘어 각각 확정되는 일이 있음 → merge_r 안끼리 한 사람 (Explorer._count_people과 같은 규칙)
        confirmed = []
        for c in self.map.confirmed():
            if all(math.hypot(c.x - r.x, c.y - r.y) > self.merge_r for r in confirmed):
                confirmed.append(c)
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for i, c in enumerate(confirmed):
            arr.markers += self._marker(i, "confirmed", c.x, c.y, 1.0, (0.1, 0.9, 0.2), stamp)
            arr.markers += self._marker(i, "label", c.x, c.y, 0.0, (1.0, 1.0, 1.0), stamp, text=f"{c.n}")
            if all(math.hypot(c.x - r[0], c.y - r[1]) > self.merge_r for r in self.reported):
                self.reported.append(np.array([c.x, c.y]))
                p = PoseStamped()
                p.header.stamp, p.header.frame_id = stamp, "map"
                p.pose.position.x, p.pose.position.y = c.x, c.y
                p.pose.orientation.w = 1.0
                self.pub_victim.publish(p)
                self.get_logger().info(f"요구조자 확정 {len(self.reported)}명째: ({c.x:.1f}, {c.y:.1f}), 관측 {c.n}번")
        for i, (x, y) in enumerate(sus):
            arr.markers += self._marker(i, "suspect", float(x), float(y), 0.6, (1.0, 0.85, 0.1), stamp)
        self.pub_markers.publish(arr)

    @staticmethod
    def _marker(i, ns, x, y, size, rgb, stamp, text=None) -> list[Marker]:
        m = Marker()
        m.header.stamp, m.header.frame_id, m.ns, m.id = stamp, "map", ns, i
        m.action = Marker.ADD
        m.pose.position.x, m.pose.position.y = float(x), float(y)
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b = rgb
        m.color.a = 0.9
        if text is None:
            m.type = Marker.SPHERE
            m.pose.position.z = size / 2
            m.scale.x = m.scale.y = m.scale.z = size
        else:
            m.type, m.text = Marker.TEXT_VIEW_FACING, text
            m.pose.position.z = 1.5
            m.scale.z = 0.8
        return [m]


def main(args=None):
    rclpy.init(args=args)
    node = VictimDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
