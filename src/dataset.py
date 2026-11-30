"""Unity 합성 학습 데이터: 가져오기 → 검사 → 미리보기.

Unity 메뉴 SAR > Generate Training Data 가 만든 SARBridge/dataset/ 을 data/sim/ 으로 복사하고,
라벨 형식을 검사한 뒤 ultralytics용 data/sim/sim.yaml 을 만든다.

    data/sim/
    ├── images/{train,val}/s<시드>_<번호>.jpg
    ├── labels/{train,val}/s<시드>_<번호>.txt   # "0 cx cy w h" (0~1), 빈 파일 = 사람 없는 장면
    ├── meta.jsonl      # 장면·사람별 정보 (자세, 실내, 깔림, 거리, 보이는 비율) → 자세별 평가
    ├── summary.json    # Unity가 기록한 생성 요약
    └── sim.yaml

실사 섞기 (합성만으로 학습하면 실제 사진의 사람을 못 잡게 됨 — 2026-11-26 확인, COCO AP50 0.79 → 0.005):
    COCO val2017(5,000장)에서 사람 라벨만 남겨 data/coco_person/ 을 만들고, data/mix.yaml 로 합성과 함께 학습한다.
    평가용 COCO 128장(train2017)과 겹치지 않는다.
    실사 비율을 더 늘릴 때는 COCO train2017에서 사진을 골라 한 장씩 받아 data/coco_person_extra/ 에 둔다
    (학습 전용, 평가용 COCO 128장은 제외). 검증 세트는 그대로라 이전 실험과 점수를 비교할 수 있다.

단독 실행:
    python -m src.dataset                       # 가져오기 + 검사 + 미리보기 12장 (captures/dataset_preview/)
    python -m src.dataset --coco                # COCO 사람 데이터 준비 (처음 한 번 약 800 MB 다운로드)
    python -m src.dataset --coco-extra 4000     # train2017 사람 사진 4,000장 + 없는 사진 추가 (약 700 MB)
    python -m src.dataset --check-only          # data/sim 검사만
    python -m src.dataset --src "/mnt/c/.../SARBridge/dataset_test"
"""

from __future__ import annotations

import json
import random
import urllib.request
from concurrent.futures import ThreadPoolExecutor
import shutil
import zipfile
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path

import cv2

from src.config import CAPTURES_DIR, COCO_PERSON_DIR, DATA_DIR, REAL_DIR, SIM_DIR, UNITY_BRIDGE_DIR, get_logger

log = get_logger(__name__)

SPLITS = ("train", "val")
CLASS_NAMES = {0: "person"}


@dataclass
class SplitStats:
    images: int = 0
    empty: int = 0
    boxes: int = 0
    problems: list[str] = field(default_factory=list)


def import_unity(src: Path = UNITY_BRIDGE_DIR / "dataset", dst: Path = SIM_DIR) -> Path:
    """Unity가 만든 데이터를 dst로 복사하고 검사한 뒤 sim.yaml 경로를 돌려준다."""
    src, dst = Path(src), Path(dst)
    if not (src / "images" / "train").is_dir():
        raise FileNotFoundError(
            f"합성 데이터가 없습니다: {src}\n"
            "  Unity에서 메뉴 SAR > Generate Training Data 를 먼저 실행하세요."
        )
    summary = _read_json(src / "summary.json")
    if summary is None:
        raise RuntimeError(f"{src}/summary.json 이 없습니다. Unity 생성이 아직 진행 중이거나 비정상 종료됐습니다.")
    if not summary.get("complete", False):
        log.warning("Unity 생성이 중간에 취소된 데이터입니다 (summary.json complete=false). 그대로 사용합니다.")

    if dst.exists():
        # 실수로 다른 폴더를 지우지 않도록, 이전에 가져온 데이터 폴더인지 확인
        if not ((dst / "sim.yaml").exists() or not any(dst.iterdir())):
            raise RuntimeError(f"{dst} 가 합성 데이터 폴더가 아닌 것 같아 덮어쓰지 않습니다.")
        shutil.rmtree(dst)
    log.info("합성 데이터 복사: %s → %s", src, dst)
    shutil.copytree(src, dst)

    stats = check(dst)
    if any(s.problems for s in stats.values()):
        raise RuntimeError("라벨 검사에서 문제가 발견됐습니다 (위 로그 참고).")
    return write_yaml(dst)


def check(root: Path = SIM_DIR) -> dict[str, SplitStats]:
    """이미지·라벨 짝, 라벨 형식(클래스 0, 0~1 범위, 크기 > 0)을 검사하고 요약을 로그로 남긴다."""
    root = Path(root)
    result: dict[str, SplitStats] = {}
    for split in SPLITS:
        st = SplitStats()
        img_dir, lbl_dir = root / "images" / split, root / "labels" / split
        images = sorted(img_dir.glob("*.jpg")) if img_dir.is_dir() else []
        for img in images:
            st.images += 1
            lbl = lbl_dir / (img.stem + ".txt")
            if not lbl.exists():
                st.problems.append(f"라벨 없음: {lbl.name}")
                continue
            lines = [ln for ln in lbl.read_text().splitlines() if ln.strip()]
            if not lines:
                st.empty += 1
            for ln in lines:
                parts = ln.split()
                try:
                    cls, *xywh = int(parts[0]), *map(float, parts[1:])
                except ValueError:
                    st.problems.append(f"{lbl.name}: 숫자가 아님 '{ln}'")
                    continue
                if cls != 0 or len(xywh) != 4:
                    st.problems.append(f"{lbl.name}: 형식 오류 '{ln}'")
                elif not all(0.0 <= v <= 1.0 for v in xywh) or xywh[2] <= 0 or xywh[3] <= 0:
                    st.problems.append(f"{lbl.name}: 범위 오류 '{ln}'")
                else:
                    st.boxes += 1
        orphans = {p.stem for p in lbl_dir.glob("*.txt")} - {p.stem for p in images} if lbl_dir.is_dir() else set()
        st.problems += [f"이미지 없는 라벨: {o}.txt" for o in sorted(orphans)]
        result[split] = st

        log.info("%-5s 이미지 %4d장 (사람 없는 장면 %d, %.0f%%), 박스 %d개, 장당 %.1f개",
                 split, st.images, st.empty, 100 * st.empty / max(st.images, 1), st.boxes, st.boxes / max(st.images - st.empty, 1))
        for p in st.problems[:10]:
            log.error("  %s", p)
        if len(st.problems) > 10:
            log.error("  ... 외 %d건", len(st.problems) - 10)

    if result["train"].images == 0:
        result["train"].problems.append("학습 이미지가 없습니다")
        log.error("학습 이미지가 없습니다: %s", root / "images" / "train")

    poses = Counter(p["pose"] for m in load_meta(root) for p in m["persons"] if p["labeled"])
    if poses:
        log.info("자세별 라벨: %s", ", ".join(f"{k} {v}" for k, v in poses.most_common()))
    return result


def write_yaml(root: Path = SIM_DIR) -> Path:
    root = Path(root).resolve()
    yaml_path = root / "sim.yaml"
    names = "\n".join(f"  {k}: {v}" for k, v in CLASS_NAMES.items())
    yaml_path.write_text(
        "# Unity 합성 데이터 (src/dataset.py가 생성)\n"
        f"path: {root}\n"
        "train: images/train\n"
        "val: images/val\n"
        f"names:\n{names}\n",
        encoding="utf-8",
    )
    log.info("데이터 설정: %s", yaml_path)
    return yaml_path


def load_meta(root: Path = SIM_DIR) -> list[dict]:
    """meta.jsonl: 한 줄 = 이미지 하나. {"image": "val/s201_0001.jpg", "persons": [{"pose", "indoor", "buried", "dist", "vis", "box", "labeled"}, ...]}"""
    path = Path(root) / "meta.jsonl"
    if not path.exists():
        return []
    with path.open(encoding="utf-8") as f:
        return [json.loads(ln) for ln in f if ln.strip()]


def preview(root: Path = SIM_DIR, n: int = 12, split: str = "train", out_dir: Path = CAPTURES_DIR / "dataset_preview",
            seed: int = 0) -> list[Path]:
    """라벨 박스를 그린 이미지를 저장한다 (초록 = 라벨, 회색 = 기준 미달로 라벨 안 함). 마스크 라벨이 맞는지 눈으로 확인하는 용도."""
    root = Path(root)
    meta = {m["image"]: m for m in load_meta(root)}
    images = sorted((root / "images" / split).glob("*.jpg"))
    if not images:
        return []
    out_dir.mkdir(parents=True, exist_ok=True)
    for old in out_dir.glob("*.jpg"):
        old.unlink()

    # 사람이 있는 장면 위주로, 빈 장면도 조금
    rng = random.Random(seed)
    rng.shuffle(images)
    def has_person(p: Path) -> bool:
        return any(x["labeled"] for x in meta.get(f"{split}/{p.name}", {}).get("persons", []))

    with_p = [p for p in images if has_person(p)]
    without = [p for p in images if not has_person(p)]
    n_empty = min(len(without), n // 6)
    picked = with_p[: n - n_empty] + without[:n_empty]
    picked += [p for p in images if p not in picked][: n - len(picked)]

    saved = []
    for img_path in picked[:n]:
        img = cv2.imread(str(img_path))
        m = meta.get(f"{split}/{img_path.name}")
        persons = m["persons"] if m else []
        for p in persons:
            x1, y1, x2, y2 = p["box"]
            color = (60, 220, 60) if p["labeled"] else (150, 150, 150)
            cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
            tag = f"{p['pose']}{' buried' if p['buried'] else ''}{' in' if p['indoor'] else ''} {p['vis']:.0%} {p['dist']:.0f}m"
            cv2.putText(img, tag, (x1, max(14, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, tag, (x1, max(14, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)
        if m:
            info = f"{m['mode']}  fov {m['fov']:.0f}  cam {m['cam_h']:.1f}m{'  dusk' if m['dusk'] else ''}{'  spot' if m['spot'] else ''}"
            cv2.putText(img, info, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, info, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
        out = out_dir / img_path.name
        cv2.imwrite(str(out), img)
        saved.append(out)
    log.info("미리보기 %d장: %s", len(saved), out_dir)
    return saved


# ───────────────────────── 실사 사람 데이터 (COCO val2017) ─────────────────────────
COCO_IMAGES_URL = "http://images.cocodataset.org/zips/val2017.zip"
COCO_LABELS_URL = "https://github.com/ultralytics/assets/releases/download/v0.0.0/coco2017labels.zip"
COCO_DL_DIR = DATA_DIR / "coco_dl"


def prepare_coco(dst: Path = COCO_PERSON_DIR, val_persons: int = 300, negatives: int = 600, seed: int = 0) -> Path:
    """COCO val2017 → 사람(클래스 0) 라벨만 남긴 YOLO 데이터. 이미 있으면 그대로 쓴다.

    사람 있는 사진 약 2,700장 중 val_persons장은 검증용으로 떼어 두고, 사람 없는 사진 negatives장을
    섞는다 (배경 오탐 억제). 반환: dst
    """
    dst = Path(dst)
    if (dst / "images" / "train").is_dir() and any((dst / "images" / "train").iterdir()):
        log.info("COCO 사람 데이터 있음: %s", dst)
        return dst

    COCO_DL_DIR.mkdir(parents=True, exist_ok=True)
    img_zip, lbl_zip = COCO_DL_DIR / "val2017.zip", COCO_DL_DIR / "labels.zip"
    from ultralytics.utils.downloads import safe_download

    for url, path in ((COCO_IMAGES_URL, img_zip), (COCO_LABELS_URL, lbl_zip)):
        if not path.exists() or path.stat().st_size == 0:
            log.info("다운로드: %s", url)
            safe_download(url, file=path, unzip=False)

    # 라벨: coco/labels/val2017/<id>.txt (80클래스) → 사람만
    persons: dict[str, list[str]] = {}
    with zipfile.ZipFile(lbl_zip) as z:
        for name in z.namelist():
            if "/labels/val2017/" in name and name.endswith(".txt"):
                lines = [ln for ln in z.read(name).decode().splitlines() if ln.split()[:1] == ["0"]]
                persons[Path(name).stem] = lines
    with zipfile.ZipFile(img_zip) as z:
        names = {Path(n).stem: n for n in z.namelist() if n.endswith(".jpg")}
        with_p = sorted(k for k in names if persons.get(k))
        without = sorted(k for k in names if not persons.get(k))
        rng = random.Random(seed)
        rng.shuffle(with_p)
        rng.shuffle(without)
        n_neg_val = negatives // 12
        split_of = {k: "val" for k in with_p[:val_persons] + without[:n_neg_val]}
        split_of.update({k: "train" for k in with_p[val_persons:] + without[n_neg_val:negatives]})

        if dst.exists():
            shutil.rmtree(dst)
        for kind in ("images", "labels"):
            for sp in SPLITS:
                (dst / kind / sp).mkdir(parents=True)
        for k, sp in split_of.items():
            (dst / "images" / sp / f"coco_{k}.jpg").write_bytes(z.read(names[k]))
            lines = persons.get(k, [])
            (dst / "labels" / sp / f"coco_{k}.txt").write_text("\n".join(lines) + ("\n" if lines else ""))

    counts = Counter(split_of.values())
    log.info("COCO 사람 데이터: train %d장, val %d장 (사람 있는 사진 %d, 없는 사진 %d) → %s",
             counts["train"], counts["val"], len(with_p), min(negatives, len(without)), dst)
    return dst


COCO_TRAIN_IMAGE_URL = "http://images.cocodataset.org/train2017/{}.jpg"
COCO_EXTRA_DIR = DATA_DIR / "coco_person_extra"


def prepare_coco_extra(n_persons: int, dst: Path = COCO_EXTRA_DIR, negatives: int | None = None,
                       seed: int = 0, workers: int = 16) -> Path:
    """COCO train2017에서 사람 있는 사진 n_persons장 + 없는 사진(기본 n_persons/8)을 받아 학습용으로 둔다.

    전체 zip(18 GB) 대신 필요한 사진만 한 장씩 받는다. 평가용 COCO 128장(data/coco128)은 제외.
    이미 받은 사진은 건너뛰므로 중간에 끊겨도 다시 실행하면 이어서 받는다. 반환: dst
    """
    dst = Path(dst)
    negatives = n_persons // 8 if negatives is None else negatives
    lbl_zip = COCO_DL_DIR / "labels.zip"
    if not lbl_zip.exists():
        prepare_coco()      # labels.zip 다운로드 포함
    held_out = {p.stem for p in REAL_DIR.rglob("*.jpg")}

    persons: dict[str, list[str]] = {}
    with zipfile.ZipFile(lbl_zip) as z:
        for name in z.namelist():
            if "/labels/train2017/" in name and name.endswith(".txt") and Path(name).stem not in held_out:
                persons[Path(name).stem] = [ln for ln in z.read(name).decode().splitlines() if ln.split()[:1] == ["0"]]
    with_p = sorted(k for k, v in persons.items() if v)
    without = sorted(k for k, v in persons.items() if not v)
    rng = random.Random(seed)
    rng.shuffle(with_p)
    rng.shuffle(without)
    chosen = with_p[:n_persons] + without[:negatives]

    img_dir, lbl_dir = dst / "images" / "train", dst / "labels" / "train"
    img_dir.mkdir(parents=True, exist_ok=True)
    lbl_dir.mkdir(parents=True, exist_ok=True)
    keep = {f"coco_{k}" for k in chosen}
    for old in list(img_dir.glob("*.jpg")) + list(lbl_dir.glob("*.txt")):
        if old.stem not in keep:    # 개수를 줄여 다시 만들 때 남은 사진 정리
            old.unlink()

    def fetch(k: str) -> bool:
        out = img_dir / f"coco_{k}.jpg"
        if not (out.exists() and out.stat().st_size > 0):
            tmp = out.with_suffix(".part")
            for attempt in range(3):
                try:
                    with urllib.request.urlopen(COCO_TRAIN_IMAGE_URL.format(k), timeout=30) as r:
                        tmp.write_bytes(r.read())
                    tmp.replace(out)
                    break
                except OSError as e:
                    if attempt == 2:
                        log.warning("다운로드 실패 %s: %s", k, e)
                        return False
        lines = persons[k]
        (lbl_dir / f"coco_{k}.txt").write_text("\n".join(lines) + ("\n" if lines else ""))
        return True

    log.info("COCO train2017 추가 사진 받는 중: 사람 있음 %d + 없음 %d → %s", n_persons, negatives, dst)
    ok = 0
    with ThreadPoolExecutor(workers) as ex:
        for i, done in enumerate(ex.map(fetch, chosen), 1):
            ok += done
            if i % 500 == 0:
                log.info("  %d / %d", i, len(chosen))
    if ok < len(chosen):
        raise SystemExit(f"{len(chosen) - ok}장을 받지 못했습니다. 다시 실행하면 이어서 받습니다.")
    log.info("COCO 추가 실사 데이터: %d장 (사람 있는 사진 %d, 없는 사진 %d)", ok, n_persons, negatives)
    return dst


def write_mix_yaml(sim: Path = SIM_DIR, real: Path = COCO_PERSON_DIR, extra: Path | None = None,
                   negatives: Path | None = None) -> Path:
    """합성 + 실사를 함께 쓰는 data/mix.yaml. 검증도 둘 다 (best 모델을 고를 때 실사 성능도 반영).

    extra: 학습에만 더할 실사 폴더 (prepare_coco_extra). 검증 세트는 바뀌지 않는다.
    negatives: 학습에만 더할 사람 없는 잔해 장면 (data/sim_neg). 검증 세트는 바뀌지 않는다 (이전 모델과 비교 가능하게).
    """
    sim, real = Path(sim).resolve(), Path(real).resolve()
    extra_line = f"  - {Path(extra).resolve()}/images/train\n" if extra else ""
    extra_line += f"  - {Path(negatives).resolve()}/images/train\n" if negatives else ""
    yaml_path = DATA_DIR / "mix.yaml"
    names = "\n".join(f"  {k}: {v}" for k, v in CLASS_NAMES.items())
    yaml_path.write_text(
        "# Unity 합성 + COCO 실사 사람 (src/dataset.py가 생성)\n"
        "train:\n"
        f"  - {sim}/images/train\n"
        f"  - {real}/images/train\n"
        f"{extra_line}"
        "val:\n"
        f"  - {sim}/images/val\n"
        f"  - {real}/images/val\n"
        f"names:\n{names}\n",
        encoding="utf-8",
    )
    log.info("데이터 설정 (합성 + 실사%s%s): %s", " + 추가 실사" if extra else "",
             " + 잔해 빈 장면" if negatives else "", yaml_path)
    return yaml_path


def _read_json(path: Path) -> dict | None:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (FileNotFoundError, json.JSONDecodeError):
        return None


if __name__ == "__main__":
    import argparse

    from src.config import setup_logging

    ap = argparse.ArgumentParser(description="Unity 합성 데이터 가져오기·검사")
    ap.add_argument("--src", type=Path, default=UNITY_BRIDGE_DIR / "dataset", help="Unity 출력 폴더")
    ap.add_argument("--check-only", action="store_true", help="가져오지 않고 data/sim 만 검사")
    ap.add_argument("--preview", type=int, default=12, help="미리보기 이미지 수 (0 = 안 만듦)")
    ap.add_argument("--coco", action="store_true", help="COCO 사람 데이터만 준비")
    ap.add_argument("--coco-extra", type=int, default=0, help="COCO train2017 사람 사진 N장 추가로 받기")
    args = ap.parse_args()

    setup_logging()
    if args.coco or args.coco_extra:
        prepare_coco()
        if args.coco_extra:
            prepare_coco_extra(args.coco_extra)
        raise SystemExit
    if args.check_only:
        check()
    else:
        import_unity(args.src)
    if args.preview:
        preview(n=args.preview)
