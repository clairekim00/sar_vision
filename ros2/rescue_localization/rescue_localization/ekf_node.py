"""로컬 EKF (odom 좌표계): 엔코더 전진 거리 + IMU 자이로 회전 → /odometry/filtered, TF odom → base_link.

직접 구현한 src/autonomy/ekf.py의 Ekf2D 예측 단계를 쓴다. 스키드 스티어라 엔코더 회전량은 쓰지 않는다
(IMU가 안 들어오면 대신 엔코더 회전을 씀 — 지금 Unity에는 IMU가 없음).
스캔 정합 보정은 custom_slam_node가 map → odom TF로 한다 (ROS 표준 구성: 로컬 EKF는 연속, 전역 보정은 SLAM).
sim2d의 MappingSession(ekf=True)은 정합 결과로 EKF를 보정해 자이로 바이어스까지 추정한다 — 이 노드는 그 부분이 없다.

robot_localization과 비교하려면 launch에서 ekf:=robot_localization (설치 필요: sudo apt install ros-jazzy-robot-localization).
"""

import math
import os
import sys

sys.path.insert(0, os.environ.get("SAR_VISION_ROOT", os.path.expanduser("~/sar_vision")))

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import Quaternion, TransformStamped  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402
from tf2_ros import TransformBroadcaster  # noqa: E402

from src.autonomy.ekf import Ekf2D, EkfParams  # noqa: E402
from src.autonomy.slam import relative  # noqa: E402


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def quat(yaw: float) -> Quaternion:
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))


class EkfNode(Node):
    def __init__(self):
        super().__init__("ekf_node")
        p = EkfParams()
        for k in ("enc_sd", "slip_frac", "lat_frac", "gyro_sd", "bias_rw", "bias0_sd"):
            setattr(p, k, float(self.declare_parameter(k, getattr(p, k)).value))
        self.params = p
        self.publish_tf = bool(self.declare_parameter("publish_tf", True).value)
        self.ekf: Ekf2D | None = None
        self.odom_prev: np.ndarray | None = None
        self.gyro: list[tuple[float, float]] = []
        self.imu_t: float | None = None
        self.imu_seen = False
        self.pub = self.create_publisher(Odometry, "/odometry/filtered", 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Odometry, "/wheel/odom", self.on_odom, 20)
        self.create_subscription(Imu, "/imu/data", self.on_imu, 100)

    def on_imu(self, m: Imu) -> None:
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.imu_t is not None:
            self.gyro.append((float(m.angular_velocity.z), max(t - self.imu_t, 0.0) or 0.05))
        self.imu_t = t
        self.imu_seen = True

    def on_odom(self, m: Odometry) -> None:
        o = np.array([m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation)])
        if self.ekf is None:
            self.ekf = Ekf2D(o, self.params)
        else:
            d = relative(self.odom_prev, o)
            gyro = self.gyro if self.imu_seen else [(float(d[2]) / 0.1, 0.1)]   # IMU 없으면 엔코더 회전
            self.ekf.predict(d, gyro)
        self.gyro = []
        self.odom_prev = o
        x, y, th = self.ekf.pose
        out = Odometry()
        out.header.stamp, out.header.frame_id, out.child_frame_id = m.header.stamp, "odom", "base_link"
        out.pose.pose.position.x, out.pose.pose.position.y = float(x), float(y)
        out.pose.pose.orientation = quat(float(th))
        P = self.ekf.P
        for i, j in ((0, 0), (1, 1), (0, 1), (1, 0)):
            out.pose.covariance[i * 6 + j] = float(P[i, j])
        out.pose.covariance[35] = float(P[2, 2])
        out.twist = m.twist
        self.pub.publish(out)
        if self.publish_tf:
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = m.header.stamp, "odom", "base_link"
            t.transform.translation.x, t.transform.translation.y = float(x), float(y)
            t.transform.rotation = quat(float(th))
            self.tf.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = EkfNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
