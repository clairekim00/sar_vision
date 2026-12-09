"""SAR Vision 실행 진입점.

    python main.py                 # 탐지 파이프라인 (기본 입력: Unity 로봇 카메라)
    python main.py run --source data/videos/a.mp4 --seconds 60
    python main.py data            # Unity 합성 데이터 가져오기·검사·미리보기
    python main.py train           # 합성 데이터로 파인튜닝 → models/sar_person.pt
    python main.py eval            # yolo11n vs 파이프라인 기본 모델(sar_person_neg.pt) 비교
    python main.py run --drive     # 자율주행: 스캔 정합 지도 + 경계 탐색으로 로봇 운전
    python main.py map             # 자율주행: 가장 최근 센서 녹화로 지도 다시 만들기·평가 (logs/autonomy/)

다른 모델로 실행:  SAR_MODEL=yolo11n.pt python main.py   (또는 --model yolo11n.pt)
"""

from __future__ import annotations

import argparse
import signal
from pathlib import Path

from src.config import BASE_MODEL, DEFAULT_MODEL, UNITY_BRIDGE_DIR, Settings, setup_logging


def cmd_run(args, settings: Settings) -> None:
    from src.pipeline import Pipeline

    if args.source is not None:
        settings.source = args.source
    if args.conf is not None:
        settings.conf = args.conf
    if args.model is not None:
        settings.model = args.model
    if args.drive:
        settings.drive = True
    Pipeline(settings).run(seconds=args.seconds)


def cmd_data(args, settings: Settings) -> None:
    from src.dataset import check, import_unity, preview

    if args.check_only:
        check()
    else:
        import_unity(args.src)
    if args.preview:
        preview(n=args.preview)


def cmd_train(args, settings: Settings) -> None:
    from src.train import run

    run(args)


def cmd_eval(args, settings: Settings) -> None:
    from src.evaluate import run

    run(args.models, args.conf, args.skip_real, args.skip_views)


def cmd_map(args, settings: Settings) -> None:
    from src.autonomy.replay import run

    run(args.replay, cell=args.cell, out=args.out, every=args.every, ekf=args.ekf)


def main() -> None:
    settings = Settings.from_env()
    ap = argparse.ArgumentParser(description="SAR Vision: 수색·구조 인명 탐지")
    sub = ap.add_subparsers(dest="cmd")

    p = sub.add_parser("run", help="탐지 파이프라인 (기본)")
    p.add_argument("--source", help=f"입력 (기본 {settings.source}): unity, 영상 경로, 웹캠 번호, rtsp://")
    p.add_argument("--model", help=f"모델 (기본 {settings.model}), 예: {BASE_MODEL}")
    p.add_argument("--conf", type=float, help=f"탐지 임계값 (기본 {settings.conf})")
    p.add_argument("--seconds", type=float, help="이 시간 후 종료")
    p.add_argument("--drive", action="store_true", help="자율주행: Python 경계 탐색이 로봇을 운전 (SAR_DRIVE=1과 같음)")
    p.set_defaults(func=cmd_run)

    p = sub.add_parser("data", help="Unity 합성 데이터 가져오기·검사")
    p.add_argument("--src", type=Path, default=UNITY_BRIDGE_DIR / "dataset")
    p.add_argument("--check-only", action="store_true")
    p.add_argument("--preview", type=int, default=12, help="라벨 미리보기 이미지 수 (captures/dataset_preview/)")
    p.set_defaults(func=cmd_data)

    from src.train import add_args as add_train_args

    p = sub.add_parser("train", help="합성 데이터로 파인튜닝")
    add_train_args(p)
    p.set_defaults(func=cmd_train)

    p = sub.add_parser("eval", help="모델 비교 평가")
    p.add_argument("--models", nargs="+", default=[BASE_MODEL, DEFAULT_MODEL])
    p.add_argument("--conf", type=float, default=0.25)
    p.add_argument("--skip-real", action="store_true")
    p.add_argument("--skip-views", action="store_true")
    p.set_defaults(func=cmd_eval)

    p = sub.add_parser("map", help="자율주행: 센서 녹화(*.sarlog) 재생 → 지도·평가")
    p.add_argument("--replay", type=Path, help="녹화 파일 (기본: logs/autonomy/ 의 가장 최근 run_*.sarlog)")
    p.add_argument("--cell", type=float, default=settings.map_cell, help="지도 칸 크기 (m)")
    p.add_argument("--out", type=Path, help="지도 그림 (기본: 녹화 파일 이름.png)")
    p.add_argument("--every", type=int, default=0, help="N 스캔마다 중간 지표 출력 (0 = 끝에만)")
    p.add_argument("--ekf", action="store_true", help="EKF(엔코더 + IMU 자이로)를 스캔 정합 예측으로 (녹화에 IMU가 있어야 함)")
    p.set_defaults(func=cmd_map)

    args = ap.parse_args()
    if args.cmd is None:   # 인자 없이 실행 = 파이프라인
        args = ap.parse_args(["run"])
    setup_logging(settings.log_level)
    args.func(args, settings)


if __name__ == "__main__":
    # 백그라운드(`tools/bg.sh`, `cmd &`)로 띄우면 SIGINT가 무시(SIG_IGN) 상태로 넘어와 Python이 Ctrl+C 처리기를 안 건다
    # → 접속 대기 중 `kill -INT`로 안 끝남. 항상 KeyboardInterrupt로 받아 정상 종료 경로(자율주행 정지·녹화 닫기)를 타게 한다.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    main()
