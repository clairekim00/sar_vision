"""임무 상태 머신 (FSM): EXPLORE → FOUND → RETURN_HOME → DONE.

구독: /victim_pose (요구조자 위치), /explore/status (탐색 끝), /slam/pose
발행: /mission_state (String, 1 Hz + 바뀔 때), /goal_pose (RETURN_HOME에서 출발점)

지금 구현된 것: 상태 전이와 발행만. 출발점 복귀 경로 주행(planner가 /goal_pose를 따라가기)은 로드맵 4단계.
복귀 조건(로드맵): 모든 요구조자 발견 / 시간 한도 / 탐색 끝 — 첫 발견에서 바로 복귀하지 않음 (임무 지표는 600초 안 발견 수).
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import String


class MissionManager(Node):
    def __init__(self):
        super().__init__("mission_manager_node")
        self.expected = int(self.declare_parameter("expected_victims", 0).value)   # 0 = 모름 (시간·탐색 끝으로만 복귀)
        self.time_limit = float(self.declare_parameter("time_limit", 600.0).value)
        self.home: PoseStamped | None = None
        self.victims: list[PoseStamped] = []
        self.state = "EXPLORE"
        self.t0 = self.get_clock().now()
        self.pub_state = self.create_publisher(String, "/mission_state", 10)
        self.pub_goal = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.create_subscription(PoseStamped, "/victim_pose", self.on_victim, 10)
        self.create_subscription(String, "/explore/status", self.on_explore, 10)
        self.create_subscription(PoseStamped, "/slam/pose", self.on_pose, 10)
        self.create_timer(1.0, self.tick)

    def set(self, s: str) -> None:
        if s != self.state:
            self.get_logger().info(f"임무 상태 {self.state} → {s}")
            self.state = s
            if s == "RETURN_HOME" and self.home is not None:
                self.pub_goal.publish(self.home)
        self.pub_state.publish(String(data=self.state))

    def on_pose(self, m: PoseStamped) -> None:
        if self.home is None:
            self.home = m

    def on_victim(self, m: PoseStamped) -> None:
        self.victims.append(m)
        self.get_logger().info(f"요구조자 {len(self.victims)}명째 ({m.pose.position.x:.1f}, {m.pose.position.y:.1f})")
        if self.state == "EXPLORE":
            self.set("FOUND")

    def on_explore(self, m: String) -> None:
        if m.data.startswith("finished") and self.state in ("EXPLORE", "FOUND"):
            self.set("RETURN_HOME")

    def tick(self) -> None:
        el = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        if self.state == "FOUND":
            done = self.expected and len(self.victims) >= self.expected
            self.set("RETURN_HOME" if done else "EXPLORE")      # 위치를 기록했으면 탐색을 이어 감
        elif self.state == "EXPLORE" and el > self.time_limit:
            self.set("RETURN_HOME")
        else:
            self.set(self.state)


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
