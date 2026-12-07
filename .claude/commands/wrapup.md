---
description: 하루 마무리: WORKLOG·FINDINGS 정리 확인, 커밋, PR 하나
---

1. `git status --short`로 오늘 변경을 본다. 평가를 돌렸다면 `tools/bg.sh status`로 끝났는지 확인한다.
2. `docs/worklog/autonomy.md`에 오늘 시도·결과(성공·실패 모두)가 짧게 있는지 확인하고, 없으면 추가한다. 숫자는 로그에서 확인한 것만 쓴다.
3. 새로 확정된 결론이 있으면 `docs/FINDINGS.md`에 한 줄 추가한다.
4. 지난 날짜 섹션이 길어졌으면 `docs/worklog/`로 옮기자고 제안한다 (옮기기 전에 사용자 확인).
5. 사용자가 확인하면: 브랜치를 만들고, 논리 단위로 커밋하고 (`Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>`), PR 하나를 연다 (본문 끝에 `🤖 Generated with [Claude Code](https://claude.com/claude-code)`). 병합은 사용자가 시킬 때만 한다.
