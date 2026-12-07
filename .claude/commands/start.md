---
description: 하루 작업 시작: 필요한 맥락만 짧게 읽고 이어갈 일 제안
---

작업을 시작하기 전에 아래만 읽고, 다른 파일은 읽지 마라.

1. `CLAUDE.md`와 `docs/FINDINGS.md` (이미 정리된 결론, 다시 조사하지 않는다)
2. `docs/worklog/autonomy.md`의 가장 최근 날짜 섹션 마지막 "다음:" 줄 (`grep -n "다음" docs/worklog/autonomy.md | tail -3`로 위치를 찾고 그 근처만 읽는다)
3. `git status --short`와 `git log --oneline -5`
4. `tools/bg.sh status` (끝난 백그라운드 작업이 있으면 요약만 `cat`)

그다음 5줄 이내로 답한다: 지금 상태, 이어서 할 일 후보 2~3개 (각각 조사/구현/평가 중 무엇인지). 사용자가 고르기 전에는 코드를 고치지 않는다.
