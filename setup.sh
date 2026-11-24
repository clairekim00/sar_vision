#!/usr/bin/env bash
# SAR Vision 환경 설치 (WSL2 Ubuntu 24.04 / Ubuntu 22.04·24.04)
# 사용법: 프로젝트 폴더에서  bash setup.sh
set -euo pipefail

cd "$(dirname "$0")"

echo "== 1. Python 3.12 확인"
if ! command -v python3.12 >/dev/null; then
    echo "python3.12가 없습니다. 설치하세요:"
    echo "  sudo apt install python3.12 python3.12-venv"
    echo "  (22.04는 먼저: sudo add-apt-repository ppa:deadsnakes/ppa && sudo apt update)"
    exit 1
fi
if ! python3.12 -c "import venv, ensurepip" 2>/dev/null; then
    echo "venv 모듈이 없습니다: sudo apt install python3.12-venv"
    exit 1
fi

echo "== 2. NVIDIA 드라이버 확인"
if command -v nvidia-smi >/dev/null; then
    nvidia-smi --query-gpu=name,driver_version --format=csv,noheader
else
    echo "경고: nvidia-smi가 없습니다. GPU 없이 CPU로 동작합니다."
    echo "  GPU를 쓰려면: WSL은 Windows에 NVIDIA 드라이버 설치, 일반 Ubuntu는 sudo ubuntu-drivers install"
fi

echo "== 3. 가상환경 생성 (.venv)"
if [ ! -d .venv ]; then
    python3.12 -m venv .venv
fi
.venv/bin/pip install --upgrade pip
.venv/bin/pip install -r requirements.txt

echo "== 4. Qt(PySide6) 실행에 필요한 시스템 라이브러리 확인"
missing=()
for pkg in libxcb-cursor0 libgl1 libegl1; do
    dpkg -s "$pkg" >/dev/null 2>&1 || missing+=("$pkg")
done
if [ ${#missing[@]} -gt 0 ]; then
    echo "다음 패키지를 설치하세요: sudo apt install ${missing[*]}"
fi

echo "== 5. 동작 확인"
.venv/bin/python -m src.config
.venv/bin/python -m src.detector

echo
echo "완료. 가상환경 활성화: source .venv/bin/activate"
