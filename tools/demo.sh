#!/usr/bin/env bash
# 데모(원테이크 영상)용 실행: EKF·출발점 복귀를 켜고 Unity와 주행. 탐색 → 인식 → 복귀 → 주차 후 자동 종료.
#   tools/demo.sh            실행 뒤 Unity에서 Play
# 위치 추정 보정 3개(gyro_tail·dyn_cell·start_still)도 켠다 (12-28 Unity 9회로 확인). 끄려면 앞에 SAR_GYRO_TAIL=0 SAR_DYN_CELL=0 SAR_START_STILL=0
# 의심 위치는 다가가 바라보고 판정한다 (끄려면 SAR_SURVIVOR_CHECK=off). '모두 확정' 복귀는 판정을 통과한 자리만 센다.
# 코드 기본값(모두 꺼짐)은 sim2d·평가 도구와 맞추려고 그대로 둔다.
cd "$(dirname "$0")/.."
source .venv/bin/activate
export SAR_GYRO_TAIL=${SAR_GYRO_TAIL:-1} SAR_DYN_CELL=${SAR_DYN_CELL:-0.25} SAR_START_STILL=${SAR_START_STILL:-1}   # unity_batch.sh와 같은 값
export SAR_COLLISION_GUARD=${SAR_COLLISION_GUARD:-0}   # 충돌 예측 + 후방 카메라 점 (12-30, sim2d에서 발견이 줄어 기본 꺼짐). 켜려면 앞에 SAR_COLLISION_GUARD=1
SAR_SURVIVOR_CHECK=${SAR_SURVIVOR_CHECK:-verify} SAR_EKF=1 SAR_RTH=1 SAR_MISSION_TIME=600 SAR_EXPECTED_SURVIVORS=8 exec python main.py run --drive "$@"
