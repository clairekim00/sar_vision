"""센서 소스 ↔ ROS 2 토픽 브리지.

source:=unity  기존 TCP 5005 규약 그대로 (Unity FrameStreamer가 접속). Unity C# 쪽은 바꾸지 않는다.
source:=sim2d  Unity 없이 sim2d(2D 닫힌 루프 시뮬레이터)를 돌려 같은 토픽을 낸다 — WSL만으로 파이프라인 시험.

발행: /scan (LaserScan, base_link), /wheel/odom (Odometry, odom → base_link, 엔코더 주행 기록),
      /imu/data (Imu — sim2d, 또는 Unity 스캔 패킷 꼬리의 IMU 샘플 2026-12-07~), /camera/image_raw (Image, unity만),
      /ground_truth/odom (정답 위치 — 평가·RViz 비교용, 알고리즘 입력으로 쓰지 않음)
      sim2d만 (people:=true): /victim_detections (vision_msgs/Detection3DArray, base_link — sim2d 카메라 탐지 모델: 앞·왼쪽 m, 신뢰도),
      /ground_truth/victims (MarkerArray, 정답 요구조자 위치 — 평가·RViz 비교용)
구독: /cmd_vel (Twist) → Unity cmd_vel / sim2d 차체
"""

import math
import os
import sys

sys.path.insert(0, os.environ.get("SAR_VISION_ROOT", os.path.expanduser("~/sar_vision")))

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import Quaternion, Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from sensor_msgs.msg import Image, Imu, LaserScan  # noqa: E402
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402

from src.autonomy.sensors import KIND_EVENT, KIND_SCAN, Scan  # noqa: E402


def quat(yaw: float) -> Quaternion:
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))


class UnityBridge(Node):
    def __init__(self):
        super().__init__("unity_bridge_node")
        self.source = self.declare_parameter("source", "sim2d").value
        self.cmd = (0.0, 0.0)
        self.cmd_t = 0.0
        self.prev: Scan | None = None
        self.pub_scan = self.create_publisher(LaserScan, "/scan", 10)
        self.pub_odom = self.create_publisher(Odometry, "/wheel/odom", 10)
        self.pub_gt = self.create_publisher(Odometry, "/ground_truth/odom", 10)
        self.pub_imu = self.create_publisher(Imu, "/imu/data", 50)
        self.pub_img = self.create_publisher(Image, "/camera/image_raw", 2)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        if self.source == "sim2d":
            self._init_sim2d()
        elif self.source == "unity":
            self._init_unity()
        else:
            raise ValueError(f"source는 sim2d 또는 unity: {self.source}")

    # ── 공통 ──
    def on_cmd(self, m: Twist) -> None:
        self.cmd = (float(m.linear.x), float(m.angular.z))
        self.cmd_t = self.get_clock().now().nanoseconds * 1e-9

    def cmd_now(self) -> tuple[float, float]:
        """0.5초 넘게 명령이 없으면 정지 (Unity와 같은 규칙)."""
        if self.get_clock().now().nanoseconds * 1e-9 - self.cmd_t > 0.5:
            return 0.0, 0.0
        return self.cmd

    def publish_scan(self, s: Scan) -> None:
        stamp = self.get_clock().now().to_msg()
        m = LaserScan()
        m.header.stamp, m.header.frame_id = stamp, "laser_frame"
        m.angle_min, m.angle_increment = float(s.angle_min), float(s.angle_inc)
        m.angle_max = float(s.angle_min + s.angle_inc * (len(s.ranges) - 1))
        m.range_min, m.range_max = 0.05, float(s.range_max)
        m.scan_time = 0.1
        m.ranges = [float(r) if r > 0 else float("inf") for r in s.ranges]
        self.pub_odom.publish(self._odom(s.odom, "odom", stamp, s))
        self.pub_gt.publish(self._odom(s.gt, "world", stamp, None))
        self.pub_scan.publish(m)
        self.prev = s

    def _odom(self, p, frame: str, stamp, s: Scan | None) -> Odometry:
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, frame, "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y = float(p[0]), float(p[1])
        o.pose.pose.orientation = quat(float(p[2]))
        if s is not None and self.prev is not None and s.t > self.prev.t:
            dt = s.t - self.prev.t
            c, si = math.cos(self.prev.odom[2]), math.sin(self.prev.odom[2])
            dx, dy = s.odom[0] - self.prev.odom[0], s.odom[1] - self.prev.odom[1]
            o.twist.twist.linear.x = (c * dx + si * dy) / dt
            o.twist.twist.angular.z = math.remainder(float(s.odom[2] - self.prev.odom[2]), 2 * math.pi) / dt
        # 대각 공분산: 엔코더 슬립을 반영해 크게 (yaw 속도는 스키드 스티어라 믿지 않음 → ekf.yaml에서 끔)
        o.pose.covariance[0] = o.pose.covariance[7] = 0.05
        o.pose.covariance[35] = 0.1
        o.twist.covariance[0] = 0.02
        o.twist.covariance[35] = 0.5
        return o

    def publish_imu(self, samples) -> None:
        """[(gyro_z, acc_x)] → /imu/data. 스탬프는 지금 시각 (ekf_node는 샘플 간격을 스탬프 차로 계산하고 0이면 0.05초로 봄)."""
        stamp = self.get_clock().now().to_msg()
        for g, acc in samples:
            m = Imu()
            m.header.stamp, m.header.frame_id = stamp, "imu_link"
            m.orientation_covariance[0] = -1.0                # 방향은 안 줌 (자이로·가속도만)
            m.angular_velocity.z = float(g)
            m.angular_velocity_covariance[8] = 0.004 ** 2
            m.linear_acceleration.x = float(acc)
            m.linear_acceleration_covariance[0] = 0.05 ** 2
            self.pub_imu.publish(m)

    # ── sim2d ──
    def _init_sim2d(self) -> None:
        from src.autonomy import sim2d
        seed = int(self.declare_parameter("sim_seed", 0).value)
        slip = int(self.declare_parameter("slip_zones", 6).value)
        people = bool(self.declare_parameter("people", True).value)
        rate = float(self.declare_parameter("sim_rate", 1.0).value)     # 1.0 = 실시간, 2.0 = 2배속
        world = sim2d.make_world(seed=seed)
        self.sim = sim2d.Sim2D(world, seed=seed + 1, agents=sim2d.make_agents(),
                               slip=sim2d.make_slip_zones(world, slip, seed) if slip else np.zeros(world.occ.shape, bool),
                               people=sim2d.make_people(world, seed=seed) if people else None)
        if people:
            self.pub_det = self.create_publisher(Detection3DArray, "/victim_detections", 10)
            self.pub_gt_victims = self.create_publisher(
                MarkerArray, "/ground_truth/victims", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.publish_gt_victims()
        self.create_timer(0.1 / rate, self.tick_sim2d)
        self.get_logger().info(f"sim2d seed {seed}, 미끄러운 구역 {slip}개, {rate}배속")

    def tick_sim2d(self) -> None:
        s = self.sim.scan()
        self.publish_scan(s)
        self.publish_imu([(g, acc) for _, g, acc in self.sim.imu()])
        lin, ang = self.cmd_now()
        for _ in range(2):                               # 라이다 10 Hz, 물리 20 Hz, 카메라 20 fps (sim2d.run과 같음)
            self.sim.move(lin, ang, 0.05)
            if self.sim.people is not None:
                self.publish_detections(self.sim.detect_people())

    def publish_detections(self, dets) -> None:
        """sim2d 탐지 [(앞 m, 왼쪽 m, 신뢰도, 거리)] → /victim_detections (base_link). 지도 좌표 변환·군집은 victim_detector_node."""
        out = Detection3DArray()
        out.header.stamp, out.header.frame_id = self.get_clock().now().to_msg(), "base_link"
        for fx, ly, conf, _ in dets:
            d = Detection3D()
            d.header = out.header
            d.bbox.center.position.x, d.bbox.center.position.y = fx, ly
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id, h.hypothesis.score = "person", conf
            h.pose.pose.position.x, h.pose.pose.position.y = fx, ly
            d.results.append(h)
            out.detections.append(d)
        self.pub_det.publish(out)

    def publish_gt_victims(self) -> None:
        """정답 요구조자 위치 (회색 원기둥, 평가·RViz 비교 전용).
        shortcut: sim2d는 map 원점이 정답 좌표와 같아서(주행 기록이 정답 출발점에서 시작) 그대로 map 프레임에 그림, Unity 소스에 붙일 때는 정렬 필요"""
        pts, _, real = self.sim.people
        arr = MarkerArray()
        for i, p in enumerate(pts[real]):
            m = Marker()
            m.header.frame_id, m.ns, m.id = "map", "gt_victims", i
            m.type, m.action = Marker.CYLINDER, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(p[0]), float(p[1]), 0.5
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = 1.0, 1.0, 1.0
            m.color.r = m.color.g = m.color.b = 0.6
            m.color.a = 0.5
            arr.markers.append(m)
        self.pub_gt_victims.publish(arr)

    # ── unity ──
    def _init_unity(self) -> None:
        from src.video_source import UnitySource
        port = int(self.declare_parameter("port", 5005).value)
        self.src = UnitySource(port=port)
        self.src.open()
        self.create_timer(0.01, self.tick_unity)
        self.create_timer(0.1, self.send_cmd_unity)
        self.get_logger().info(f"Unity 접속 대기 (TCP {port})")

    def tick_unity(self) -> None:
        for kind, body in self.src.poll_sensors():
            if kind == KIND_SCAN:
                s = Scan.parse(body)
                self.publish_scan(s)
                if s.imu is not None:
                    self.publish_imu([(g, acc) for _, g, acc in s.imu])
            elif kind == KIND_EVENT:
                pass                                      # 정답 격자·깊이 등 이벤트는 다음 단계에서 토픽으로
        frame = self.src.read(timeout=0.0)
        if frame is not None:
            m = Image()
            m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), "camera_link"
            m.height, m.width = frame.shape[:2]
            m.encoding, m.step = "bgr8", frame.shape[1] * 3
            m.data = frame.tobytes()
            self.pub_img.publish(m)

    def send_cmd_unity(self) -> None:
        if self.cmd_t > 0:
            lin, ang = self.cmd_now()
            self.src.send_json({"type": "cmd_vel", "lin": lin, "ang": ang})


def main(args=None):
    rclpy.init(args=args)
    node = UnityBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
