---
description: 하루 마무리: WORKLOG·FINDINGS 정리 확인, main에 커밋·푸시
---

1. `git status --short`로 오늘 변경을 본다. 평가를 돌렸다면 `tools/bg.sh status`로 끝났는지 확인한다.
2. `docs/worklog/autonomy.md`에 오늘 시도·결과(성공·실패 모두)가 짧게 있는지 확인하고, 없으면 추가한다. 숫자는 로그에서 확인한 것만 쓴다.
3. 새로 확정된 결론이 있으면 `docs/FINDINGS.md`에 한 줄 추가한다.
4. 지난 날짜 섹션이 길어졌으면 `docs/worklog/`로 옮기자고 제안한다 (옮기기 전에 사용자 확인).
5. 논리 단위로 main에 바로 커밋하고 (`Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`) 푸시한다. 브랜치·PR은 만들지 않는다 (2026-12-07부터).
