# SAR Vision

Unity 재난 현장 시뮬레이션 + Python으로 만든 수색·구조 로봇. 사람 탐지(YOLO)와 자율주행(SLAM, 탐색, 경로 계획). 둘은 TCP 5005로 통신한다 (Unity가 WSL의 Python에 접속). 구조는 `docs/ARCHITECTURE.md`.

## 환경

- Windows + WSL2. Python은 WSL의 `.venv`(Python 3.12)에서, Unity는 Windows에서 실행. 코드는 `~/sar_vision`과 `C:\sar_vision` 두 곳에 체크아웃 (`sim/`은 Windows 쪽만).
- Unity 스크립트는 WSL에서 컴파일·테스트할 수 없다. 고친 뒤 Windows 쪽에 동기화해서 사용자가 확인해야 한다.

## 자주 쓰는 명령

```bash
source .venv/bin/activate
python main.py run --drive                  # Unity와 실시간 주행 (센서를 logs/autonomy/*.sarlog로 녹화)
tools/demo.sh                               # 데모·영상용: EKF·복귀·위치 추정 보정 3개 켜고 주행 (코드 기본값은 모두 꺼짐)
python main.py map --replay <파일>           # 녹화 재생으로 지도·위치 추정 (Unity 없이)
python -m src.autonomy.sim2d [--low 40 --depth]   # Unity 없는 2D 닫힌 루프 시뮬레이터
python tools/eval_sim2d.py --configs low-lidar low-depth clean-depth dwa+loop   # 여러 시드 평가
python tools/eval_mission.py <녹화>                  # 임무 지표: 생존자별 발견 시각·600초 안 발견 수 (탐색률보다 우선)
```

테스트 폴더는 없다. 변경은 sim2d와 eval 도구의 숫자로 확인한다.

## 코드 위치

- `src/autonomy/`: 자율주행 (slam, loop, explore, planner, dwa, depth, sim2d …). 탐지는 `src/detector.py`, `src/pipeline.py`.
- `tools/`: 평가 스크립트 (`eval_sim2d.py`, `eval_slam.py`, `eval_locate.py`, `eval_mission.py`).
- `sim/Assets/Scripts/`: Unity 센서·로봇 (C#).
- 정답(gt) 격자·위치는 평가에만 쓴다. 자율주행 알고리즘의 입력으로 쓰지 않는다.

## 작업 규칙

- **기록**: 시도·결과(성공·실패 모두)는 짧게 `docs/worklog/autonomy.md`(자율주행)에 쓴다. 탐지·오탐 기록은 `docs/worklog/detection.md`. 지난 날짜는 같은 폴더의 날짜별 파일로 옮긴다. 큰 파일이니 통째로 읽지 말고 필요한 날짜 섹션만 읽는다.
- **수치 주장**: 숫자와 로그로 확인한 것만 적는다. "탐색 완료"는 탐색률과 같이 본다 (일찍 끝낸 실행이 있다).
- **푸시**: PR 없이 작업이 끝날 때마다 main에 바로 커밋·푸시한다 (2026-12-07부터).
- **커밋·PR 문구**: 커밋 끝에 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`, PR 본문 끝에 `🤖 Generated with [Claude Code](https://claude.com/claude-code)`.
- 긴 평가·시뮬레이션은 `tools/bg.sh NAME 명령...`으로 백그라운드에 돌리고, 끝난 뒤 `.bg/NAME.summary`만 읽는다. 중간에 반복해서 확인하지 않는다.
- 이미 정리된 결론은 `docs/FINDINGS.md`에 있다. 같은 것을 다시 조사하지 않고, 새로 확정된 결론은 거기에 한 줄 추가한다.
- 슬래시 명령: `/start` (하루 시작), `/investigate 문제` (조사만, 코드 수정 없음), `/wrapup` (작업 기록 확인·main에 커밋·푸시).
- 응답은 한국어.

## Notion 갱신 규칙
- 포트폴리오 페이지: https://app.notion.com/p/42f59e62d48c81c5a02bdaed68246283
- 작업이 끝나면 "12월 일정표"에서 해당 항목의 완료를 체크하고, "기술 체크리스트"의 상태와 증거를 갱신한다.
- 평가 결과(RMSE, 비교표 등)가 나오면 페이지 4번 "정량 검증"에 수치를 기입한다.
- 문제를 해결하면 "트러블슈팅"에 문제 / 원인 / 해결 / 결과 수치로 한 줄 추가한다.
- 항목 삭제는 내가 요청할 때만 한다.
