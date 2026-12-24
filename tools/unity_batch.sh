#!/usr/bin/env bash
# Unity N회 자동 실주행: demo.sh(+ SAR_SURVIVOR_CHECK=verify) 띄움 → Ctrl+P로 Play → 출발점 도착 자동 종료 기다림 → Play 끔 → 반복.
# 끝에 녹화 N개를 eval_mission으로 묶어 reports/<날짜>_unity_batch.json.
#   tools/unity_batch.sh [N=10] [한 회 제한 초=1200]
#   SAR_DYN_CELL=0.25 tools/unity_batch.sh 9     움직이는 점을 정합에서 빼고 주행 (끝의 재생 평가도 같은 값으로)
# 전제: Unity 에디터에 SARCity 씬이 열려 있음. 도는 동안 Unity 창이 맨 앞이 될 수 있어야 함 (다른 창이 잡고 있으면 키를 안 보내고 재시도).
set -u
cd "$(dirname "$0")/.."
n=${1:-10}; limit=${2:-1200}
ps1=$(wslpath -w "$PWD/tools/unity_keys.ps1")
upid=$(powershell.exe -NoProfile -Command "(Get-Process Unity -ErrorAction SilentlyContinue | Where-Object MainWindowTitle).Id" | tr -d '\r' | head -1)
[ -n "$upid" ] || { echo "Unity 에디터가 안 열려 있음"; exit 1; }
key() {   # Unity가 맨 앞일 때만 보냄, 3번까지 재시도
    for _ in 1 2 3; do
        r=$(powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$ps1" "$upid" "$1" | tr -d '\r')
        [[ $r == sent* ]] && { echo "$r"; return 0; }
        sleep 2
    done
    echo "실패: $r"; return 1
}
if ss -ltn | grep -q ':5005 '; then echo "포트 5005를 이미 다른 프로세스가 씀 (다른 배치·demo.sh?) → 중단"; ss -ltnp | grep ':5005 '; exit 1; fi
dir=.bg/unity_batch_$(date +%Y%m%d_%H%M%S); mkdir -p "$dir"
recs=()
for i in $(seq 1 "$n"); do
    last=$(ls -t logs/autonomy/run_*.sarlog 2>/dev/null | head -1)
    SAR_SURVIVOR_CHECK=verify tools/demo.sh > "$dir/run$i.log" 2>&1 &
    py=$!
    for _ in $(seq 90); do ss -ltnp | grep ':5005 ' | grep -q "pid=$py," && break; kill -0 "$py" 2>/dev/null || break; sleep 1; done
    ss -ltnp | grep ':5005 ' | grep -q "pid=$py," || { echo "[$i/$n] Python이 5005를 못 열음 → 중단 (로그 $dir/run$i.log)"; kill -INT "$py" 2>/dev/null; break; }
    if ! r=$(key '^p'); then   # Play가 안 켜졌는데 나중에 ^p를 보내면 오히려 Play를 켬 → 이 회차는 건너뜀
        echo "[$i/$n] $(date +%T) Play 키 $r → 건너뜀"; kill -INT "$py"; wait "$py"; sleep 5; continue
    fi
    echo "[$i/$n] $(date +%T) Play: $r"
    t0=$(date +%s)
    while kill -0 "$py" 2>/dev/null && (( $(date +%s) - t0 < limit )); do sleep 5; done
    if kill -0 "$py" 2>/dev/null; then echo "[$i/$n] ${limit}초 넘음 → 중단"; kill -INT "$py"; fi
    wait "$py"; code=$?
    echo "[$i/$n] $(( $(date +%s) - t0 ))초 (exit $code), Play 끔: $(key '^p')"
    rec=$(ls -t logs/autonomy/run_*.sarlog 2>/dev/null | head -1)
    if [ "$rec" != "$last" ]; then recs+=("$rec"); else echo "[$i/$n] 새 녹화 없음 (Play 안 됨?)"; fi
    sleep 15    # Play 종료·도메인 정리 대기
done
echo "녹화 ${#recs[@]}개: ${recs[*]}"
[ ${#recs[@]} -gt 0 ] || exit 1
mj="reports/$(date +%F)_unity_batch.json"
[ -e "$mj" ] && mj="reports/$(date +%F_%H%M)_unity_batch.json"   # 같은 날 두 번째 묶음이 앞 결과를 덮지 않게
.venv/bin/python tools/eval_mission.py "${recs[@]}" --json "$mj" --dyn-cell "${SAR_DYN_CELL:-0}"
.venv/bin/python tools/unity_batch_table.py "$dir" "$mj" | tee "$dir/table.md"
