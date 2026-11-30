"""기본 YOLO와 파인튜닝 모델의 사람 탐지 성능 비교.

세 가지 시험을 같은 조건(파이프라인과 같은 Detector: imgsz 960, 어두우면 CLAHE)으로 돌린다.

  1. 합성 검증셋 (data/sim, 검증 시드 도시 — 학습에 안 쓴 도시)
     AP50, 운영 임계값에서의 재현율·정밀도·빈 장면 오탐, 자세·실내·깔림·보이는 비율·거리별 재현율
  2. 조난자 시점 (Unity SAR > Capture Victim Views 이미지, 기본 도시)
     화면 중앙의 조난자를 잡았는지 자세별로 (이전 실험 'LyingBack 1/19'과 같은 방식)
  3. 실사 사진 (COCO 128장, 처음 한 번 7 MB 다운로드)
     합성 데이터에 맞추다가 실제 사람을 못 잡게 되지 않았는지 확인 (AP50이 크게 떨어지면 과적합)

결과: 표를 출력하고 logs/eval_<시각>.json 으로 저장한다.

단독 실행:
    python -m src.evaluate                                  # yolo11n.pt vs 기본 모델(sar_person_real4k.pt)
    python -m src.evaluate --models yolo11n.pt yolo11s.pt sar_person.pt --conf 0.25
    python -m src.evaluate --skip-real                      # 실사 시험 생략 (오프라인)
"""

from __future__ import annotations

import json
import re
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from src.config import BASE_MODEL, DEFAULT_MODEL, FINETUNED_MODEL, LOGS_DIR, MODELS_DIR, NEG_DIR, REAL_DIR, SIM_DIR, UNITY_BRIDGE_DIR, Settings, get_logger
from src.dataset import load_meta
from src.detector import Detector

log = get_logger(__name__)

IOU_MATCH = 0.5
POSES = ["Standing", "Waving", "Sitting", "Curled", "LyingBack", "LyingFront"]
COCO128_URL = "https://github.com/ultralytics/assets/releases/download/v0.0.0/coco128.zip"


# ───────────────────────── 지표 계산 ─────────────────────────
def iou_matrix(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """a: (N,4), b: (M,4) xyxy → (N,M) IoU."""
    if len(a) == 0 or len(b) == 0:
        return np.zeros((len(a), len(b)))
    x1 = np.maximum(a[:, None, 0], b[None, :, 0])
    y1 = np.maximum(a[:, None, 1], b[None, :, 1])
    x2 = np.minimum(a[:, None, 2], b[None, :, 2])
    y2 = np.minimum(a[:, None, 3], b[None, :, 3])
    inter = np.clip(x2 - x1, 0, None) * np.clip(y2 - y1, 0, None)
    area_a = (a[:, 2] - a[:, 0]) * (a[:, 3] - a[:, 1])
    area_b = (b[:, 2] - b[:, 0]) * (b[:, 3] - b[:, 1])
    return inter / np.maximum(area_a[:, None] + area_b[None, :] - inter, 1e-9)


def greedy_match(gt: np.ndarray, pred: np.ndarray, conf: np.ndarray, iou_thr: float = IOU_MATCH) -> tuple[np.ndarray, np.ndarray]:
    """신뢰도 높은 예측부터 IoU가 가장 큰 남은 정답과 짝짓는다.
    반환: (예측별 TP 여부, 정답별 짝지어진 예측 index 또는 -1)"""
    order = np.argsort(-conf)
    ious = iou_matrix(pred, gt)
    tp = np.zeros(len(pred), bool)
    gt_match = np.full(len(gt), -1)
    for i in order:
        if len(gt) == 0:
            break
        cand = np.where(gt_match < 0, ious[i], -1)
        j = int(np.argmax(cand))
        if cand[j] >= iou_thr:
            tp[i] = True
            gt_match[j] = i
    return tp, gt_match


def average_precision(confs: np.ndarray, tps: np.ndarray, n_gt: int) -> float:
    """모든 점 보간 AP (VOC2010+/COCO 방식의 precision envelope)."""
    if n_gt == 0 or len(confs) == 0:
        return 0.0
    order = np.argsort(-confs)
    tp = np.cumsum(tps[order])
    fp = np.cumsum(~tps[order])
    recall = tp / n_gt
    precision = tp / np.maximum(tp + fp, 1e-9)
    mrec = np.concatenate([[0.0], recall, [1.0]])
    mpre = np.concatenate([[1.0], precision, [0.0]])
    mpre = np.maximum.accumulate(mpre[::-1])[::-1]
    idx = np.where(mrec[1:] != mrec[:-1])[0]
    return float(np.sum((mrec[idx + 1] - mrec[idx]) * mpre[idx + 1]))


@dataclass
class DetSetResult:
    """박스 단위 시험 결과 (합성 검증셋·실사)."""
    images: int = 0
    gt: int = 0
    ap50: float = 0.0
    recall: float = 0.0          # 운영 임계값(conf)에서
    precision: float = 0.0
    fp_per_image: float = 0.0
    empty_fp_rate: float = 0.0   # 사람 없는 장면 중 오탐이 하나라도 있는 비율
    groups: dict[str, list[int]] = field(default_factory=dict)   # 그룹 → [탐지, 전체]
    ms: float = 0.0


def evaluate_boxes(det: Detector, samples: list[tuple[Path, np.ndarray, list[dict]]], conf: float) -> DetSetResult:
    """samples: (이미지, 정답 박스 (N,4) xyxy, 정답별 속성 dict 목록)."""
    all_conf, all_tp = [], []
    n_gt = n_tp = n_pred = n_empty = n_empty_fp = 0
    groups: dict[str, list[int]] = defaultdict(lambda: [0, 0])
    ms = 0.0
    for path, gt, attrs in samples:
        img = cv2.imread(str(path))
        dets = det.detect(img)
        ms += det.last_inference_ms
        pred = np.array([d.bbox for d in dets], float).reshape(-1, 4)
        pc = np.array([d.conf for d in dets], float)

        tp, _ = greedy_match(gt, pred, pc)
        all_conf.append(pc)
        all_tp.append(tp)
        n_gt += len(gt)

        # 운영 임계값에서 다시 짝짓기 (임계값 아래 예측이 정답을 가로채지 않도록)
        keep = pc >= conf
        tp_op, gt_match = greedy_match(gt, pred[keep], pc[keep])
        n_tp += int(tp_op.sum())
        n_pred += int(keep.sum())
        if len(gt) == 0:
            n_empty += 1
            n_empty_fp += int(keep.sum() > 0)
        for a, m in zip(attrs, gt_match):
            for g in _groups(a):
                groups[g][0] += int(m >= 0)
                groups[g][1] += 1

    r = DetSetResult(images=len(samples), gt=n_gt, ms=ms / max(len(samples), 1))
    if samples:
        r.ap50 = average_precision(np.concatenate(all_conf), np.concatenate(all_tp), n_gt)
        r.recall = n_tp / max(n_gt, 1)
        r.precision = n_tp / max(n_pred, 1)
        r.fp_per_image = (n_pred - n_tp) / len(samples)
        r.empty_fp_rate = n_empty_fp / max(n_empty, 1)
    r.groups = dict(groups)
    return r


def _groups(a: dict) -> list[str]:
    """정답 속성 → 집계 그룹 이름들."""
    if "pose" not in a:
        return []
    g = [f"자세/{a['pose']}"]
    g.append("위치/실내" if a["indoor"] else "위치/실외")
    if a["buried"]:
        g.append("위치/깔림")
    v = a["vis"]
    g.append("보임/~30%" if v < 0.3 else "보임/30~70%" if v < 0.7 else "보임/70%~")
    d = a["dist"]
    g.append("거리/~8m" if d < 8 else "거리/8~16m" if d < 16 else "거리/16m~")
    return g


# ───────────────────────── 시험 데이터 ─────────────────────────
def sim_samples(root: Path = SIM_DIR, split: str = "val") -> list[tuple[Path, np.ndarray, list[dict]]]:
    """합성 검증셋: meta.jsonl의 라벨된 사람 = 정답 (라벨 파일과 같은 박스 + 자세 등 속성)."""
    meta = [m for m in load_meta(root) if m["split"] == split]
    if not meta:
        return []
    out = []
    for m in meta:
        persons = [p for p in m["persons"] if p["labeled"]]
        gt = np.array([p["box"] for p in persons], float).reshape(-1, 4)
        out.append((root / "images" / m["image"], gt, persons))
    return out


def real_samples(root: Path = REAL_DIR) -> list[tuple[Path, np.ndarray, list[dict]]]:
    """COCO 128장의 사람(클래스 0) 박스. 없으면 내려받는다."""
    img_dir = root / "images" / "train2017"
    if not img_dir.is_dir():
        from ultralytics.utils.downloads import download

        log.info("실사 확인용 COCO 128장 다운로드 (7 MB) → %s", root.parent)
        download(COCO128_URL, dir=root.parent, unzip=True, delete=True)
    out = []
    for img in sorted(img_dir.glob("*.jpg")):
        lbl = root / "labels" / "train2017" / (img.stem + ".txt")
        h, w = cv2.imread(str(img)).shape[:2]
        boxes = []
        if lbl.exists():
            for ln in lbl.read_text().splitlines():
                p = ln.split()
                if p and int(p[0]) == 0:
                    cx, cy, bw, bh = (float(v) for v in p[1:5])
                    boxes.append([(cx - bw / 2) * w, (cy - bh / 2) * h, (cx + bw / 2) * w, (cy + bh / 2) * h])
        out.append((img, np.array(boxes, float).reshape(-1, 4), [{} for _ in boxes]))
    return out


def evaluate_views(det: Detector, conf: float, views: Path = UNITY_BRIDGE_DIR / "views") -> dict[str, list[int]]:
    """조난자 시점 이미지: 화면 중앙(조난자)을 포함하는 사람 박스가 conf 이상이면 탐지 성공."""
    res: dict[str, list[int]] = defaultdict(lambda: [0, 0])
    pat = re.compile(r"_(" + "|".join(POSES) + r")((?:_Indoor|_Buried)*)_(\d+)m\.png$")
    for f in sorted(views.glob("Person_*.png")):
        m = pat.search(f.name)
        if not m:
            continue
        img = cv2.imread(str(f))
        h, w = img.shape[:2]
        cx, cy = w / 2, h / 2
        hit = False
        for d in det.detect(img):
            mx, my = (d.x2 - d.x1) * 0.15 + 8, (d.y2 - d.y1) * 0.15 + 8
            if d.conf >= conf and d.x1 - mx <= cx <= d.x2 + mx and d.y1 - my <= cy <= d.y2 + my:
                hit = True
                break
        for key in (f"자세/{m.group(1)}", f"거리/{m.group(3)}m", "전체"):
            res[key][0] += hit
            res[key][1] += 1
    return dict(res)


# ───────────────────────── 실행 ─────────────────────────
def make_detector(model: str) -> Detector:
    s = Settings.from_env()
    s.model = model
    s.conf = 0.01               # AP 계산용으로 낮게 받고, 운영 임계값은 따로 적용
    s.ignore_rescuers = False   # 시험 데이터에는 구조대원이 없음
    return Detector(s)


def run(models: list[str], conf: float = 0.25, skip_real: bool = False, skip_views: bool = False) -> dict:
    sim = sim_samples()
    views_dir = UNITY_BRIDGE_DIR / "views"
    has_views = not skip_views and any(views_dir.glob("Person_*.png"))
    real = []
    if not skip_real:
        try:
            real = real_samples()
        except Exception as e:  # 오프라인 등
            log.warning("실사 시험 생략: %s", e)

    if not sim:
        log.warning("합성 검증셋이 없습니다 (data/sim). 먼저 python main.py train 으로 데이터를 가져오세요.")
    # 잔해를 겨냥한 사람 없는 장면 (학습에 안 쓴 검증 도시 211): 오탐만 본다
    neg = sim_samples(NEG_DIR) if (NEG_DIR / "meta.jsonl").exists() else []

    report: dict = {"time": datetime.now().isoformat(timespec="seconds"), "conf": conf, "iou": IOU_MATCH, "models": {}}
    for name in models:
        path = Path(name) if Path(name).exists() else MODELS_DIR / name
        if not path.exists() and name in (FINETUNED_MODEL, DEFAULT_MODEL):
            log.warning("%s 가 없어 건너뜁니다 (학습 전)", name)
            continue
        log.info("── %s 평가 중", name)
        det = make_detector(name)
        r: dict = {}
        if sim:
            r["sim"] = asdict(evaluate_boxes(det, sim, conf))
        if has_views:
            r["views"] = evaluate_views(det, conf, views_dir)
        if real:
            r["real"] = asdict(evaluate_boxes(det, real, conf))
        if neg:
            r["neg"] = asdict(evaluate_boxes(det, neg, conf))
        report["models"][name] = r
        del det

    print_report(report)
    LOGS_DIR.mkdir(exist_ok=True)
    out = LOGS_DIR / f"eval_{datetime.now():%Y%m%d_%H%M%S}.json"
    out.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    log.info("평가 결과 저장: %s", out)
    return report


def print_report(report: dict) -> None:
    names = list(report["models"])
    if not names:
        return
    col = max(14, *(len(n) + 2 for n in names))
    conf = report["conf"]

    def row(label: str, vals: list[str]) -> None:
        print(f"  {label:<22}" + "".join(f"{v:>{col}}" for v in vals))

    def frac(g: list[int] | None) -> str:
        return f"{g[0]}/{g[1]} {g[0] / g[1]:4.0%}" if g and g[1] else "-"

    def section(key: str, title: str, group_order: list[str]) -> None:
        rs = [report["models"][n].get(key) for n in names]
        if not any(rs):
            return
        first = next(r for r in rs if r)
        print(f"\n[{title}] 이미지 {first['images']}장, 사람 {first['gt']}명, 운영 임계값 conf {conf}")
        row("", names)
        row("AP50", [f"{r['ap50']:.3f}" if r else "-" for r in rs])
        row("재현율", [f"{r['recall']:.1%}" if r else "-" for r in rs])
        row("정밀도", [f"{r['precision']:.1%}" if r else "-" for r in rs])
        row("오탐/장", [f"{r['fp_per_image']:.2f}" if r else "-" for r in rs])
        if any(r and r["empty_fp_rate"] for r in rs):
            row("빈 장면 오탐 비율", [f"{r['empty_fp_rate']:.1%}" if r else "-" for r in rs])
        row("추론 ms", [f"{r['ms']:.1f}" if r else "-" for r in rs])
        keys = [k for k in group_order if any(r and k in r["groups"] for r in rs)]
        keys += sorted({k for r in rs if r for k in r["groups"]} - set(keys))
        if keys:
            print("  재현율 (탐지/전체)")
            for k in keys:
                row("  " + k, [frac(r["groups"].get(k)) if r else "-" for r in rs])

    order = [f"자세/{p}" for p in POSES] + ["위치/실외", "위치/실내", "위치/깔림",
             "보임/~30%", "보임/30~70%", "보임/70%~", "거리/~8m", "거리/8~16m", "거리/16m~"]
    section("sim", "합성 검증셋 (학습에 안 쓴 도시)", order)

    vs = [report["models"][n].get("views") for n in names]
    if any(vs):
        print(f"\n[조난자 시점] Unity SAR > Capture Victim Views, 중앙 조난자 탐지 (conf {conf})")
        row("", names)
        keys = ["전체"] + [f"자세/{p}" for p in POSES] + sorted({k for v in vs if v for k in v if k.startswith("거리/")})
        for k in keys:
            if any(v and k in v for v in vs):
                row(k, [frac(v.get(k)) if v else "-" for v in vs])

    section("real", "실사 사진 COCO 128장 (성능 유지 확인)", [])

    ns = [report["models"][n].get("neg") for n in names]
    if any(ns):
        first = next(r for r in ns if r)
        print(f"\n[잔해 빈 장면] 사람 없이 잔해를 겨냥한 장면 {first['images']}장 (검증 도시), conf {conf}")
        row("", names)
        row("오탐/장", [f"{r['fp_per_image']:.2f}" if r else "-" for r in ns])
        row("오탐이 있는 장면 비율", [f"{r['empty_fp_rate']:.1%}" if r else "-" for r in ns])
    print()


if __name__ == "__main__":
    import argparse

    from src.config import setup_logging

    ap = argparse.ArgumentParser(description="기본 YOLO vs 파인튜닝 모델 비교")
    ap.add_argument("--models", nargs="+", default=[BASE_MODEL, DEFAULT_MODEL])
    ap.add_argument("--conf", type=float, default=0.25, help="재현율·정밀도를 볼 운영 임계값")
    ap.add_argument("--skip-real", action="store_true", help="실사(COCO 128) 시험 생략")
    ap.add_argument("--skip-views", action="store_true", help="조난자 시점 시험 생략")
    args = ap.parse_args()
    setup_logging()
    run(args.models, args.conf, args.skip_real, args.skip_views)
