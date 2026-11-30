"""Poly Haven(CC0)에서 실사 PBR 텍스처·HDRI 하늘을 받아 Unity 프로젝트에 넣는다.

    python tools/fetch_unity_assets.py "/mnt/c/sar_vision unity/SARVisionSim"

저장 위치: <Unity 프로젝트>/Assets/SARAssets/
    Textures/<이름>/albedo.jpg, normal.jpg (OpenGL), ms.png (R=금속도 0, A=매끄러움 = 1 - 거칠기)
    Sky/sky.hdr
SarCityBuilder가 이 파일들이 있으면 실사 재질을, 없으면 단색 재질을 쓴다.
"""

from __future__ import annotations

import io
import sys
from pathlib import Path

import numpy as np
import requests
from PIL import Image

API = "https://api.polyhaven.com/files/"
RES = "1k"

# Unity에서 쓰는 이름 → Poly Haven 자산 id
TEXTURES = {
    "Concrete": "concrete_wall_008",       # 건물 벽 (갈라지고 얼룩진 콘크리트)
    "ConcreteDark": "concrete_wall_006",
    "ConcreteLight": "concrete_wall_005",
    "Brick": "red_brick_03",
    "Slab": "damaged_concrete_floor_02",   # 바닥 슬래브·잔해 판
    "Debris": "concrete_debris",           # 잔해 더미
    "Asphalt": "asphalt_02",
    "Ground": "dirty_concrete",            # 먼지 덮인 바닥
    "Rust": "rust_coarse_01",              # 불탄 차
    # 로봇 (2026-11-30: 단색 → 실사 재질)
    "RobotPaint": "metal_plate_02",        # 도장된 차체 패널 (긁힘·얼룩은 노멀·거칠기만 쓰고 색은 SarRobotBuilder가 정함)
    "RobotMetal": "metal_plate",           # 맨 금속 (바퀴·구동륜·마스트)
    "RobotRubber": "rubberized_track",     # 고무 궤도
}
# 색을 빼고 무늬(긁힘·얼룩·요철)만 남길 텍스처: 목표 평균 밝기, 무늬 대비. 색은 Unity 재질 tint가 정함 (원본은 albedo_src.jpg)
NEUTRAL = {"RobotPaint": (0.90, 1.6), "RobotMetal": (0.55, 1.0), "RobotRubber": (0.25, 1.2)}
HDRI = "kloppenheim_01_puresky"            # 흐린 해질녘 하늘

HEADERS = {"User-Agent": "sar-vision-asset-fetch"}


def get(url: str) -> bytes:
    r = requests.get(url, headers=HEADERS, timeout=60)
    r.raise_for_status()
    return r.content


def fetch_texture(asset_id: str, out: Path) -> None:
    files = requests.get(API + asset_id, headers=HEADERS, timeout=30).json()
    out.mkdir(parents=True, exist_ok=True)
    (out / "albedo.jpg").write_bytes(get(files["Diffuse"][RES]["jpg"]["url"]))
    (out / "normal.jpg").write_bytes(get(files["nor_gl"][RES]["jpg"]["url"]))

    rough = np.asarray(Image.open(io.BytesIO(get(files["Rough"][RES]["jpg"]["url"]))).convert("L"), dtype=np.uint8)
    ms = np.zeros((*rough.shape, 4), np.uint8)
    ms[..., 3] = 255 - rough                       # URP: 알파 = 매끄러움
    if "Metal" in files:                           # 금속 텍스처: R = 금속도
        ms[..., 0] = np.asarray(Image.open(io.BytesIO(get(files["Metal"][RES]["jpg"]["url"]))).convert("L"), dtype=np.uint8)
    Image.fromarray(ms, "RGBA").save(out / "ms.png")


def neutralize(out: Path, mean: float, contrast: float) -> None:
    src = out / "albedo_src.jpg"
    if not src.exists():
        (out / "albedo.jpg").rename(src)
    lum = np.asarray(Image.open(src).convert("L"), np.float32) / 255
    grey = np.clip(mean + (lum - lum.mean()) * contrast, 0, 1)
    Image.fromarray((grey * 255).astype(np.uint8), "L").convert("RGB").save(out / "albedo.jpg", quality=92)


def main() -> None:
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    root = Path(sys.argv[1]) / "Assets" / "SARAssets"
    for name, asset_id in TEXTURES.items():
        dst = root / "Textures" / name
        if (dst / "ms.png").exists():
            print(f"  있음  {name}")
            continue
        print(f"  받는 중 {name} ← {asset_id}")
        fetch_texture(asset_id, dst)
        if name in NEUTRAL:
            neutralize(dst, *NEUTRAL[name])

    sky = root / "Sky" / "sky.hdr"
    if not sky.exists():
        print(f"  받는 중 하늘 ← {HDRI}")
        sky.parent.mkdir(parents=True, exist_ok=True)
        files = requests.get(API + HDRI, headers=HEADERS, timeout=30).json()
        sky.write_bytes(get(files["hdri"]["2k"]["hdr"]["url"]))
    print(f"완료: {root}")


if __name__ == "__main__":
    main()
