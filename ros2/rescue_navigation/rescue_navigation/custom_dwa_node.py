"""궤도형 특화 DWA 지역 제어기 + 갇힘 탈출 — 자리만 만들어 둠 (로드맵 3단계에서 구현).

목표 인터페이스: 구독 /global_path, /scan, /slam/pose → 발행 /cmd_vel.
지금은 custom_planner_node 안의 Explorer가 DWA(src/autonomy/dwa.py)까지 돌려 /cmd_vel을 낸다.
3단계에서 dwa.py의 비용 함수(회전 가중치, 장애물 여유)를 궤도 슬립에 맞게 고치면서 이 노드로 떼어 낸다.
launch 기본 구성에는 들어 있지 않다.
"""

import rclpy
from rclpy.node import Node


class DwaNode(Node):
    def __init__(self):
        super().__init__("custom_dwa_node")
        self.get_logger().warn("아직 구현 전: 지역 회피는 custom_planner_node(Explorer)가 맡음")


def main(args=None):
    rclpy.init(args=args)
    node = DwaNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
