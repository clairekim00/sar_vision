# reports/

- 프로젝트 결과 요약은 저장소 [README.md](../README.md) 앞부분에 있다 (12-07에 PORTFOLIO_SUMMARY.md를 합침)
- `YYYY-MM-DD_주제.md`: 날짜별 실험·평가 보고서와 사례 정리
  - `2026-12-02_detection_model_eval.md`: 탐지 모델 평가
  - `2026-12-06_wedging_case_study.md`: 문 앞 끼임 원인 두 개와 "완료" 기준을 고친 과정
- `YYYY-MM-DD_주제.json`: 보고서에 쓴 원본 숫자 (예: `2026-12-06_eval_sim2d.json`, `tools/eval_sim2d.py --json`으로 만듦)
- `img/`: 보고서와 요약에 쓰는 그림 (`summary_results.png`는 `tools/make_summary_figure.py`로 다시 만듦)

날짜별 시도와 수치는 저장소 루트의 `WORKLOG.md`(자율주행, 지난 날짜는 `docs/worklog/`), `WORKLOG_DETECTION.md`(탐지)에 있습니다.
