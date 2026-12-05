#!/usr/bin/env bash
# 오래 걸리는 명령을 백그라운드로 돌리고, 끝나면 요약 파일만 남긴다 (Claude가 중간에 확인하며 토큰을 쓰지 않게).
#   tools/bg.sh NAME 명령...     시작. 로그: .bg/NAME.log
#   tools/bg.sh status           끝난 작업과 진행 중인 작업 한 줄씩
#   cat .bg/NAME.summary     끝난 뒤 종료 코드, 걸린 시간, 로그 마지막 30줄
set -u
cd "$(dirname "$0")/.."
dir=.bg
mkdir -p "$dir"
if [ "${1:-}" = "status" ]; then
    for l in "$dir"/*.log; do
        [ -e "$l" ] || { echo "작업 없음"; exit 0; }
        n=$(basename "$l" .log)
        if [ -f "$dir/$n.summary" ]; then head -n 1 "$dir/$n.summary"; else echo "name=$n 진행 중 (로그 $(wc -l < "$l")줄)"; fi
    done
    exit 0
fi
[ $# -ge 2 ] || { echo "사용법: tools/bg.sh NAME 명령..." >&2; exit 1; }
name=$1; shift
log="$dir/$name.log"; sum="$dir/$name.summary"
rm -f "$sum"
setsid nohup bash -c '
    start=$(date +%s); "${@:3}" > "$0" 2>&1; code=$?; end=$(date +%s)
    { echo "name=$1 exit=$code seconds=$((end - start))"; echo "--- 로그 마지막 30줄 ---"; tail -n 30 "$0"; } > "$2"
' "$log" "$name" "$sum" "$@" > /dev/null 2>&1 &
echo "시작: $name → 로그 $log, 끝나면 $sum"
