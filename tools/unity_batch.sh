#!/usr/bin/env bash
# Unity N회 자동 실주행: demo.sh 띄움 → SARBridge로 Play → 출발점 도착 자동 종료 기다림 → Play 끔 → 반복.
# 끝에 녹화 N개를 eval_mission으로 묶어 reports/<날짜>_unity_batch.json.
#   tools/unity_batch.sh [N=10] [한 회 제한 초=1200]
#   SAR_GYRO_TAIL=0 SAR_DYN_CELL=0 SAR_START_STILL=0 tools/unity_batch.sh 9    위치 추정 보정 3개를 끄고 주행 (기본은 demo.sh처럼 켬, 끝의 재생 평가도 같은 값으로)
#   SAR_FIELD_EVERY=1 tools/unity_batch.sh 9    정합 점수판을 매 스캔 다시 만들며 주행
#   SAR_LATE_CHECK=1 tools/unity_batch.sh 9    임무 시간 60% 뒤 약하게 본 자리도 확인하러 가며 주행
#   SAR_MOVE_WIN=1.5 SAR_DYN_CELL=0 tools/unity_batch.sh 9    dyn_cell 대신 움직이는 물체의 점만 빼며 주행
# 전제: Unity 에디터에 SARCity 씬이 열려 있고 Play가 꺼져 있음. 도는 동안 다른 창을 써도 됨.
set -u
cd "$(dirname "$0")/.."
export SAR_GYRO_TAIL=${SAR_GYRO_TAIL:-1} SAR_DYN_CELL=${SAR_DYN_CELL:-0.25} SAR_START_STILL=${SAR_START_STILL:-1}   # demo.sh와 같은 값: 주행과 재생 평가가 어긋나지 않게
n=${1:-10}; limit=${2:-1200}
bridge=${SAR_UNITY_DIR:-/mnt/c/sar_vision/sim}/SARBridge      # 에디터가 0.5초마다 cmd.txt를 읽음 (Editor/SarBridge.cs) → Unity 창이 맨 앞이 아니어도 됨
state() { cut -d' ' -f1 "$bridge/state.txt" 2>/dev/null; }
play() {   # play|stop 을 보내고 실제 상태가 바뀔 때까지 (30초) 기다림
    local want=playing; [ "$1" = stop ] && want=idle
    echo "$1" > "$bridge/cmd.txt"
    for _ in $(seq 60); do [ "$(state)" = "$want" ] && { echo "$want"; return 0; }; sleep 0.5; done
    rm -f "$bridge/cmd.txt"; echo "실패: 상태 $(state)"; return 1      # 안 읽힌 명령이 나중에 실행되지 않게 지움
}
[ -n "$(powershell.exe -NoProfile -Command "(Get-Process Unity -ErrorAction SilentlyContinue | Where-Object MainWindowTitle).Id" | tr -d '\r')" ] || { echo "Unity 에디터가 안 열려 있음"; exit 1; }
[ "$(state)" = idle ] || { echo "Unity가 대기 상태가 아님 ($(state)) → Play를 끄고 다시"; exit 1; }
if ss -ltn | grep -q ':5005 '; then echo "포트 5005를 이미 다른 프로세스가 씀 (다른 배치·demo.sh?) → 중단"; ss -ltnp | grep ':5005 '; exit 1; fi
dir=.bg/unity_batch_$(date +%Y%m%d_%H%M%S); mkdir -p "$dir"
recs=()
for i in $(seq 1 "$n"); do
    last=$(ls -t logs/autonomy/run_*.sarlog 2>/dev/null | head -1)
    tools/demo.sh > "$dir/run$i.log" 2>&1 &
    py=$!
    for _ in $(seq 90); do ss -ltnp | grep ':5005 ' | grep -q "pid=$py," && break; kill -0 "$py" 2>/dev/null || break; sleep 1; done
    ss -ltnp | grep ':5005 ' | grep -q "pid=$py," || { echo "[$i/$n] Python이 5005를 못 열음 → 중단 (로그 $dir/run$i.log)"; kill -INT "$py" 2>/dev/null; break; }
    if ! r=$(play play); then echo "[$i/$n] $(date +%T) Play $r → 중단"; kill -INT "$py"; wait "$py"; break; fi
    echo "[$i/$n] $(date +%T) Play: $r"
    t0=$(date +%s)
    while kill -0 "$py" 2>/dev/null && (( $(date +%s) - t0 < limit )); do sleep 5; done
    if kill -0 "$py" 2>/dev/null; then echo "[$i/$n] ${limit}초 넘음 → 중단"; kill -INT "$py"; fi
    wait "$py"; code=$?
    took=$(( $(date +%s) - t0 )); off=$(play stop); stopped=$?
    echo "[$i/$n] ${took}초 (exit $code), Play 끔: $off"
    rec=$(ls -t logs/autonomy/run_*.sarlog 2>/dev/null | head -1)
    if [ "$rec" != "$last" ]; then recs+=("$rec"); else echo "[$i/$n] 새 녹화 없음 (Play 안 됨?)"; fi
    [ "$stopped" = 0 ] || { echo "[$i/$n] Play가 안 꺼짐 → 중단"; break; }
    sleep 15    # Play 종료·도메인 정리 대기
done
echo "녹화 ${#recs[@]}개: ${recs[*]}"
[ ${#recs[@]} -gt 0 ] || exit 1
mj="reports/$(date +%F)_unity_batch.json"
[ -e "$mj" ] && mj="reports/$(date +%F_%H%M)_unity_batch.json"   # 같은 날 두 번째 묶음이 앞 결과를 덮지 않게
.venv/bin/python tools/eval_mission.py "${recs[@]}" --json "$mj" --dyn-cell "${SAR_DYN_CELL:-0}" --field-every "${SAR_FIELD_EVERY:-10}" --move-win "${SAR_MOVE_WIN:-0}" $([[ ${SAR_GYRO_TAIL:-0} =~ ^(1|true|yes|on)$ ]] && echo --gyro-tail) $([[ ${SAR_START_STILL:-0} =~ ^(1|true|yes|on)$ ]] && echo --start-still)
.venv/bin/python tools/unity_batch_table.py "$dir" "$mj" | tee "$dir/table.md"
