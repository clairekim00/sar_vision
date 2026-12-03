"""Unity 합성 데이터로 YOLO 사람 탐지 모델을 파인튜닝한다.

    Unity SAR > Generate Training Data ─▶ SARBridge/dataset ─(가져오기·검사)─▶ data/sim ─┐
    COCO val2017 ─(사람 라벨만)─▶ data/coco_person ──────────────────────────────────────┴(학습)─▶ models/sar_person.pt

합성 데이터만으로 학습하면 실제 사진의 사람을 거의 못 잡게 된다 (2026-11-26: COCO AP50 0.79 → 0.005).
그래서 기본은 실사 사람 사진을 섞어 학습한다 (--sim-only 로 끌 수 있음).

COCO로 학습된 yolo11n에서 시작해 '사람' 한 클래스만 다시 학습한다. 출력 클래스 0 = person 이라
파이프라인 설정(classes=[0])을 바꾸지 않고 SAR_MODEL=sar_person.pt 로 바로 쓸 수 있다.

단독 실행:
    python -m src.train                      # 가져오기 + 실사 섞어 학습 (기본 30 epoch, imgsz 960)
    python -m src.train --sim-only           # 합성 데이터만 (비교 실험용)
    python -m src.train --skip-import        # data/sim 을 그대로 사용
    python -m src.train --epochs 50 --batch 16
    python -m src.train --resume             # 중단된 학습(runs/train/sar_person/weights/last.pt) 이어서
    python -m src.train --skip-import --freeze 10 --name sar_person_freeze10
    python -m src.train --skip-import --freeze 10 --coco-extra 4000 --name sar_person_real4k
                                             # 실사 비율 늘리기: COCO train2017 사람 사진 4,000장 추가
                                             # 앞 10개 층(backbone) 고정 → models/sar_person_freeze10.pt
    python -m src.train --skip-import --freeze 10 --coco-extra 4000 --negatives --name sar_person_neg
                                             # + 잔해를 겨냥한 사람 없는 장면 (Unity SAR > Generate Hard Negatives)
학습 후 비교: python -m src.evaluate
"""

from __future__ import annotations

import json
import shutil
from datetime import datetime
from pathlib import Path

from src.config import FINETUNED_MODEL, MODELS_DIR, NEG_DIR, RUNS_DIR, SIM_DIR, UNITY_BRIDGE_DIR, get_logger, resolve_device
from src.dataset import check, import_unity, prepare_coco, prepare_coco_extra, write_mix_yaml, write_yaml

log = get_logger(__name__)


def train(
    data_yaml: Path,
    base: str = "yolo11n.pt",
    epochs: int = 30,
    imgsz: int = 960,
    batch: int = 8,
    device: str = "auto",
    workers: int = 4,
    patience: int = 10,
    name: str = "sar_person",
    resume: bool = False,
    freeze: int | None = None,
) -> Path:
    """파인튜닝 후 best 가중치를 models/<name>.pt 로 복사하고 그 경로를 돌려준다.

    freeze=N 이면 앞 N개 층을 학습하지 않는다 (yolo11은 0~9번 층이 backbone → freeze=10 이면 backbone 전체 고정).
    COCO에서 배운 실사 특징을 그대로 두고 neck·head만 합성 데이터에 맞추므로 실사 성능이 덜 떨어진다.
    """
    from ultralytics import YOLO

    base_path = Path(base) if Path(base).exists() else MODELS_DIR / base
    device = resolve_device(device)
    log.info("학습 시작: %s ← %s (epochs %d, imgsz %d, batch %d, freeze %s, device %s)",
             name, base_path.name, epochs, imgsz, batch, freeze, device)

    if resume:
        last = RUNS_DIR / "train" / name / "weights" / "last.pt"
        if not last.exists():
            raise SystemExit(f"이어서 학습할 가중치가 없습니다: {last}")
        log.info("중단된 학습 이어서: %s", last)
        model = YOLO(str(last))
        model.train(resume=True)    # 데이터·epoch 등 설정은 last.pt에 저장된 그대로
        return _finish(model, data_yaml, base_path, epochs, imgsz, batch, name, freeze)

    model = YOLO(str(base_path))
    model.train(
        data=str(data_yaml),
        epochs=epochs,
        imgsz=imgsz,
        batch=batch,
        device=device,
        workers=workers,
        patience=patience,          # val 성능이 이만큼 안 오르면 조기 종료
        project=str(RUNS_DIR / "train"),
        name=name,
        exist_ok=True,
        cos_lr=True,
        close_mosaic=5,             # 마지막 5 epoch은 모자이크 없이 (실제 화면과 같은 구성으로 마무리)
        seed=0,
        freeze=freeze,
        plots=True,
        verbose=False,
    )
    return _finish(model, data_yaml, base_path, epochs, imgsz, batch, name, freeze)


def _finish(model, data_yaml: Path, base_path: Path, epochs: int, imgsz: int, batch: int,
            name: str, freeze: int | None) -> Path:
    best = Path(model.trainer.best)
    if not best.exists():
        raise RuntimeError(f"학습 결과 가중치가 없습니다: {best}")

    out = MODELS_DIR / (FINETUNED_MODEL if name == "sar_person" else f"{name}.pt")
    if out.exists():
        prev = out.with_suffix(".prev.pt")
        shutil.copy2(out, prev)
        log.info("이전 모델 백업: %s", prev.name)
    shutil.copy2(best, out)

    metrics = {k: round(float(v), 4) for k, v in (model.trainer.metrics or {}).items() if isinstance(v, (int, float))}
    info = {
        "created": datetime.now().isoformat(timespec="seconds"),
        "base": base_path.name,
        "data": str(data_yaml),
        "dataset_summary": _read_json(SIM_DIR / "summary.json"),
        "epochs": epochs, "imgsz": imgsz, "batch": batch, "freeze": freeze,
        "run_dir": str(best.parent.parent),
        "val_metrics": metrics,
    }
    out.with_suffix(".json").write_text(json.dumps(info, ensure_ascii=False, indent=2), encoding="utf-8")
    log.info("학습 완료 → %s  (val %s)", out, ", ".join(f"{k.split('/')[-1]} {v}" for k, v in metrics.items() if "metrics/" in k))
    log.info("기본 모델과 비교: python main.py eval   /  파이프라인에 사용: SAR_MODEL=%s python main.py", out.name)
    return out


def _read_json(path: Path):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (FileNotFoundError, json.JSONDecodeError):
        return None


def add_args(ap) -> None:
    ap.add_argument("--src", type=Path, default=UNITY_BRIDGE_DIR / "dataset", help="Unity 합성 데이터 폴더")
    ap.add_argument("--skip-import", action="store_true", help="Unity에서 다시 가져오지 않고 data/sim 사용")
    ap.add_argument("--base", default="yolo11n.pt", help="시작 가중치 (models/ 안의 파일명 또는 경로)")
    ap.add_argument("--epochs", type=int, default=30)
    ap.add_argument("--imgsz", type=int, default=960)
    ap.add_argument("--batch", type=int, default=8, help="RTX 3050 6GB + imgsz 960 기준 8 (메모리 부족하면 4)")
    ap.add_argument("--device", default="auto")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--freeze", type=int, default=None, help="앞 N개 층 고정 (10 = yolo11 backbone 전체)")
    ap.add_argument("--name", default="sar_person",
                    help="실행 이름: runs/train/<name>, 결과 models/<name>.pt (기본 sar_person)")
    ap.add_argument("--resume", action="store_true", help="중단된 학습을 last.pt에서 이어서 (--name 외 옵션 무시)")
    ap.add_argument("--sim-only", action="store_true", help="실사(COCO) 사람 사진을 섞지 않음")
    ap.add_argument("--coco-extra", type=int, default=0,
                    help="COCO train2017 사람 사진 N장(+ 없는 사진 N/8)을 학습에 더함 (검증 세트는 그대로)")
    ap.add_argument("--negatives", action="store_true",
                    help="잔해를 겨냥한 사람 없는 장면(--neg-src)을 data/sim_neg로 가져와 학습에 더함 (검증 세트는 그대로)")
    ap.add_argument("--neg-src", type=Path, default=UNITY_BRIDGE_DIR / "dataset_negatives",
                    help="Unity SAR > Generate Hard Negatives (Debris) 결과 폴더")


def run(args) -> Path:
    if args.resume:
        from ultralytics.utils import YAML

        run_args = YAML.load(RUNS_DIR / "train" / args.name / "args.yaml")
        return train(Path(run_args["data"]), base=Path(run_args["model"]).name, epochs=run_args["epochs"],
                     imgsz=run_args["imgsz"], batch=run_args["batch"], name=args.name,
                     freeze=run_args.get("freeze"), resume=True)
    if args.skip_import:
        if any(s.problems for s in check(SIM_DIR).values()):
            raise SystemExit("data/sim 검사 실패")
        data_yaml = write_yaml(SIM_DIR)
    else:
        data_yaml = import_unity(args.src, SIM_DIR)
    if not args.sim_only:
        extra = prepare_coco_extra(args.coco_extra) if args.coco_extra else None
        neg = None
        if args.negatives:
            import_unity(args.neg_src, NEG_DIR)
            neg = NEG_DIR
        data_yaml = write_mix_yaml(SIM_DIR, prepare_coco(), extra, neg)
    return train(data_yaml, base=args.base, epochs=args.epochs, imgsz=args.imgsz, batch=args.batch,
                 device=args.device, workers=args.workers, name=args.name, freeze=args.freeze)


if __name__ == "__main__":
    import argparse

    from src.config import setup_logging

    ap = argparse.ArgumentParser(description="합성 데이터로 YOLO 파인튜닝")
    add_args(ap)
    setup_logging()
    run(ap.parse_args())
