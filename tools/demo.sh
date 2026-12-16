#!/usr/bin/env bash
# 데모(원테이크 영상)용 실행: EKF·출발점 복귀를 켜고 Unity와 주행. 탐색 → 인식 → 복귀 → 주차 후 자동 종료.
#   tools/demo.sh            실행 뒤 Unity에서 Play
# 기본값(EKF·복귀 꺼짐)은 sim2d·평가 도구와 맞추려고 그대로 둔다.
cd "$(dirname "$0")/.."
source .venv/bin/activate
SAR_EKF=1 SAR_RTH=1 SAR_MISSION_TIME=600 SAR_EXPECTED_SURVIVORS=8 exec python main.py run --drive "$@"
