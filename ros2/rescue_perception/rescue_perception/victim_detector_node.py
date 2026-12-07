"""요구조자 탐지 — 자리만 만들어 둠 (로드맵 5~6단계에서 구현).

목표 인터페이스: 구독 /camera/image_raw, /camera/depth, TF(map → camera) → 발행 /victim_pose (PoseStamped, map), /victims (MarkerArray, RViz2).
쓸 코드: src/detector.py (YOLO, models/sar_person_neg.pt), src/autonomy/localize.py (박스 → 지도 좌표, 같은 사람 관측 합치기).
"""

import rclpy
from rclpy.node import Node


class VictimDetectorNode(Node):
    def __init__(self):
        super().__init__("victim_detector_node")
        self.get_logger().warn("아직 구현 전: 탐지는 기존 python main.py run 파이프라인에서 동작")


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
