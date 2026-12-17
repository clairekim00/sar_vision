# 작업 기록: 자율주행 (성공·실패)

날짜별로 무엇을 시도했고, 무엇이 됐고 안 됐는지 적는다. 계획·결정은 `docs/PLAN.md`.
탐지·오탐·재학습 모델·구급차·구조대 기록은 [`detection.md`](detection.md)로 옮겼다 (2026-12-02 자율주행 전환 이전).

표시: ✅ 성공 · ❌ 실패 · ❌→✅ 문제를 고쳐서 해결 · ⚠️ 남은 문제

## 2026-12-17: Unity 통합 실행 (탐색 → 인식 → 복귀), 구조대 "조난자 없음" 고침 (static Taken), 구급차가 로봇 비켜 가기, 데모 실행 한 줄, 원테이크 녹화 2회

- ❌ 1회차 (`run_20261217_061219`, 플래그 없이 `run --drive`): EKF·복귀 기본값이 꺼져 있어 332초 탐색 끝 뒤 제자리 정지, 위치 오차(slam) 평균 3.95 m. 600초 안 5/8명 (00·02·03 못 찾음).
- ✅ 2회차 (`SAR_EKF=1 SAR_RTH=1 SAR_MISSION_TIME=600 SAR_EXPECTED_SURVIVORS=8`, `run_20261217_062526`): 탐색률 100 % → 442초 탐색 끝으로 복귀 (예상 56초) → 468초 출발점 0.95 m 도착 → 주차 482초 → 자동 종료. 개입 0.
  - eval_mission: 7/8명 (00_Sitting 못 찾음), 마지막 발견 379.4초, 거짓 확정 1. 위치 오차 평균 0.17 m·최대 0.88 m, 부딪힘 1, 끼임 0. 루프 클로저 시도 56 / 성공 1 (FINDINGS 12-09와 같은 거부).
- 버그 목록:
  - ❌→✅ 구조대가 정탐 8건 중 6건에서 "현장에 조난자 없음": `RescueCrew.Taken`(static)이 Play 사이에 남아 이전 Play에서 이송한 사람을 건너뜀 (Editor.log Play별 좌표 대조, 6건 모두 이전 Play 출동과 같은 자리). Play 시작 때 `Taken`·`RescueVehicle.All`·`Rescuers` 비우게 고침 (Windows 동기화, Unity 컴파일 경고만).
  - 처음 적은 '알림 9건 > 실제 7명 = 중복'은 틀림: Unity 알림 9건 = 서로 다른 8명 + 오탐 1 (#8, 11 m). 7명은 Python 지도 기준 eval_mission이라 다른 지표. #6·#7은 4–5 m 떨어진 다른 사람.
  - ✅ 고친 뒤 Play 2번 연속 (`tools/demo.sh`와 같은 설정, `run_20261217_065557`·`run_20261217_070539`): 구조대 탑승 Play 1 정탐 8/8, Play 2 정탐 8/8 (Play 1에서 이송한 사람도 다시 탑승), 오탐 확정만 '없음' (1건, 3건).
    - Play 1: 시간 한도로 복귀 → 주차 0.95 m, 545초 끝. eval_mission 6/8, 거짓 확정 1.
    - ⚠️ Play 2: 거짓 확정 2개가 신고 8명을 채워 351초 복귀 → 복귀 226초 (예상 87초), 출발점 2.28 m 앞 막힘으로 도착 처리, 주차도 막힘 (14.64 m 남음). 로그는 '주차 위치에 정지'로 잘못 찍힘. eval_mission 7/8, 거짓 확정 2.
  - 🛠️ `tools/demo.sh`: 데모용 실행 한 줄 (EKF·복귀 켬, 한도 600초, 신고 8명). 기본값은 sim2d·평가와 맞추려고 그대로 꺼 둠.
  - ✅ 원테이크 녹화 1회 (`tools/demo.sh` + ffmpeg gdigrab, Unity Game 화면만 1362×636 30 fps, 9분 47초, `C:\Users\cwkim\Videos\sar_demo_20261217_071927.mp4`, 저장소에 안 넣음): 485초 시간 한도로 복귀 → 555초 출발점 0.95 m → 주차 0.96 m → 자동 종료. Unity 확정 7 (정탐 6, 모두 탑승, 오탐 1 '없음').
    - ⚠️ 같은 실행 Python 지도 기준 eval_mission 4/8명, 거짓 확정 4 (앞 실행 6–7/8보다 나쁨). RViz2 화면은 ROS 브리지와 main.py가 둘 다 5005를 기다려 같이 못 찍음.
  - 🔍 복귀 중 구급차와 막힘 원인 (`run_20261217_070539`, Editor.log 15060–22805줄): 구급차끼리 교착이 아니라 로봇↔구급차 정면 대치. Ambulance_10(복귀)이 로봇 앞 약 1 m에서 '로봇 때문' 정지를 반복, 로봇은 그 앞에서 부딪힘 3·진척 없음 2 (약 123초) → 출발점 교차로에서 Ambulance_11(출동)과 또 막힘 (약 32초). 복귀 226초 중 약 155초 손실.
  - 🛠️ `RescueVehicle.cs`: 로봇 때문에 3초 넘게 서면 반대 차선으로 비켜 감 (구조대원 비켜 가기와 같은 `TryShift` 검사). Windows 동기화, 컴파일 경고만.
  - ✅/⚠️ Unity 1회 (`run_20261217_091018`): 로봇 비켜 가기 3번 (Ambulance_4·8·10). 503초 시간 한도 복귀 → 복귀 107초 (예상 97초, 지난번 226/87초) → 출발점 0.99 m·주차 0.99 m. Unity 정탐 8 모두 탑승, eval_mission 6/8·거짓 확정 1.
    - ⚠️ 남은 것: 이미 반대 차선으로 옮긴 구급차는 다시 비켜 가지 못함 → Ambulance_10이 출발점 교차로에서 로봇 때문에 55초 정지 (로봇도 부딪힘 3번, 약 35초). 반대 차선에 다른 구급차가 있으면 못 비킴 (실패 11번).
  - ✅ 원테이크 녹화 2회차 (구급차 비켜 가기 고친 뒤, `C:\Users\cwkim\Videos\sar_demo_20261217_092409.mp4`, 7분 47초, `run_20261217_092419`): 345초 생존자 모두 확정으로 복귀 → 복귀 95초 (예상 157초), 출발점 0.92 m·주차 0.99 m → 자동 종료. Unity 정탐 8 모두 탑승, 로봇 비켜 가기 4번. eval_mission 6/8·거짓 확정 3 (거짓 확정이 신고 8명을 채워 일찍 복귀).
  - 🛠️ 이미 반대 차선으로 옮긴 구급차가 로봇에 3초 넘게 막히면 원래 차선으로 돌아가 비켜 감 (`RescueVehicle.cs`, 누운 조난자를 비켜 가는 중이면 안 함). Windows 동기화, 컴파일 오류 0.
  - ⚠️ Unity 1회 (`run_20261217_094623`): 이 상황이 안 생겨 효과 미확인 (로봇 비켜 가기 로그 0건). 로봇은 375초 시간 한도 복귀 → 132초 (예상 225초) → 출발점 0.94 m·주차 0.89 m. Unity 확정 11 (정탐 7, 탑승 6).
    - ⚠️ 새로 본 구급차끼리 교착: Ambulance_8이 서 있는 Ambulance_7을 반대 차선으로 추월 → 마주 오던 Ambulance_6과 정면 대치 → '갓길로 비켜 줌 → 25초 뒤 다시 시도'만 반복 (Play 끝까지), 뒤의 Ambulance_9도 230초+ 정지. 12-08의 '반대 차선 차가 비킴'이 이 경우를 못 풂.
  - 🔍 구급차끼리 정면 교착 원인 (Editor.log 31532줄~): 비키는 역할이 된 Ambulance_8 위치가 비켜 주기 7번+ 동안 (21.7, 28.4) 그대로 (0 m), Ambulance_6은 0.05 m 앞에서 50초+ 정지 — 규칙상 6은 비키지도(반대 차선 차가 비킴) 추월하지도(비키는 중인 차는 추월 안 함) 않음. 다른 구급차·로봇·사람은 거리상 해당 없음 (7 m+, 3.6 m+, 10 m+) → FreeAt 벽·잔해 검사로 추정 (미확인).
  - 🛠️ `RescueVehicle.cs`: 비켜 주기 25초 동안 0.5 m 못 물러나면 상대가 대신 비킴 + FreeAt 거부 이유(구급차·로봇·사람·벽·잔해 이름) 로그. Windows 동기화, 컴파일 오류 0. Unity 확인 전.
  - ⚠️ Play 3번 연속 시도 (`amb1217_1..3`): Play 끄기 키(Ctrl+P)가 안 먹혀 실제로는 Play 1개 세션(약 30분)에 Python만 3번 붙음 → 임무 지표는 1회차(`run_20261217_111351`)만 유효: 500초 시간 한도 복귀 → 64초 (예상 105초) → 출발점 1.00 m·주차 0.99 m, eval_mission 5/8·거짓 확정 0. 2·3회차는 이미 구조된 세상이라 확정 1·0명.
  - ✅ 구급차 (세션 전체): 가장 오래 선 시간 20초 (전: 230초+·55초), 겹침 0, 로봇 비켜 가기(반대 차선) 2번. Unity 정탐 8 모두 탑승.
  - ✅ 거부 이유 로그로 원인 1건 확인: Ambulance_9가 비켜 주기 1번째에 5.0 m 물러난 뒤 2번째는 0.0 m, '못 움직인 이유: 벽·잔해 Debris'. 이때 상대 Ambulance_8은 현장 정차(`Arrived`)라 역할 바꾸기 안 함 (의도대로) → 8이 기지로 출발하자 풀림.
  - ⚠️ 역할 바꾸기·원래 차선 복귀는 둘 다 0번 (상황이 안 생김) → 아직 미확인.
  - ✅ 원테이크 녹화 3회차 (`C:\Users\cwkim\Videos\sar_demo_20261217_114211.mp4`, 8분 48초, `run_20261217_114220`, 녹화 스크립트가 Editor.log로 Play 시작·종료 확인): 439초 탐색 끝으로 복귀 → 58초 (예상 102초) → 출발점 0.95 m·주차 0.95 m → 자동 종료. eval_mission 7/8·거짓 확정 0 (오늘 녹화 중 가장 좋음), Unity 정탐 8 모두 탑승. 로봇 비켜 가기 1번.
    - 구급차 최장 정지 75초: 빈 복귀 차(Ambulance_5)가 현장 정차 중인 Ambulance_6 옆 0.30 m에서 이동 직전 안전장치에 막혀 6이 떠날 때까지 대기 (교착 아님, 관찰만).
  - ✅ 시연 영상 편집 (3회차 원본, ffmpeg): `C:\Users\cwkim\Videos\sar_demo_edit_20261217.mp4` 100.6초 = 0–30초 2배속 + 30–440초 8배속 + 440–525초 3배속 + 결과 카드 6초, 아래 띠에 단계 자막 5개 (맑은 고딕). README용 GIF `reports/img/2026-12-17_demo.gif` (탐지·확정 장면 10초, 480 px 8 fps, 3.2 MB). 편집 설정은 `sar_edit/fg.txt`.
  - ✅ README 마무리: 맨 위 시연 GIF, 구조 임무 행을 3회차로 (7/8·거짓 확정 0, 복귀 58초·0.95 m), 구급차 교착 한계·RViz2 마커·센서 static TF를 현재 상태로. 파일 링크 20개 모두 있음.
  - ✅ 저장소 공개: 예전 커밋 18개 작성자가 개인 메일 → 기록 고쳐 noreply로 바꿨지만 예전 PR 기록(refs/pull, 지울 수 없음)에 17개가 남음 → 고친 기록으로 새 `sar_vision`을 만들어 공개 (메일 0개 확인), 예전 저장소는 `sar_vision-old`로 이름 바꾼 뒤 삭제 (PR 19개 설명·댓글도 사라짐). **이날 이전 커밋 해시는 모두 바뀜**. 백업 `~/sar_vision_backup_20261217.bundle`. 루트 `PLAN.md`(docs/PLAN.md 옛 복사본, 커밋된 적 없음) 삭제.
  - ✅ 포트폴리오 (Claude 공개 아티팩트 "김가영 로봇 포트폴리오"): SAR 섹션에 시연 영상 (편집본 960 px 11.6 MB)·시스템 구조도, 정량 검증 (YOLO 비교표, EKF 2D 5시드 3.07 → 0.27 m, DWA 비교표, 깊이 카메라 3/8 → 8/8)·트러블슈팅 3개, 어두운 관제실 디자인, 최종 점검 (외부 링크 8개 200, 오타 1개). 공개 링크 자동 캡처는 Cloudflare 봇 확인에 막혀 화면은 사용자가 확인. 12월 할 일 전부 완료.
  - 다음: 역할 바꾸기·원래 차선 복귀 확인 (둘 다 아직 0번).
  - ⚠️ 00_Sitting 못 찾음 (Python 지도 기준, 원인은 FINDINGS: 지면 투영에서 버려짐).
  - ✅ EKF·복귀 기본 꺼짐 → 데모 촬영 때 플래그를 빠뜨리기 쉬움 → `tools/demo.sh`로 해결.
  - ⚠️ 60–180초 발견 정체 (3명 그대로, 탐색률 35 → 60 %).

## 2026-12-11: 후진 막힘 감지 (실패, 되돌림), 기존 vs 궤도 특화 DWA 8시드 비교, ROS 2 토픽 이름 확정, 센서 static TF, RViz2 생존자 마커

- ❌ 후진 명령(lin < −0.05)인데 3초 동안 제자리면 끼임으로 보고 뒤 두 모서리를 DWA 장애물로 60초 표시 (`Explorer._on_wedge`, 회전 반대 강제는 안 함). 통로 seed 0, 600초, deep_retry 켬
  - 2.5 m: 여전히 도착 못 함. 막힌 이동 7009 → 3376, 끼임 35, 끼임 반복 포기 11, 탐색률 54.0%
  - 3.0 m: **도착 522.6초 → 도착 못 함** (탐색률 69.7%, 막힌 이동 0, 끼임 4)
  - 방 세계 4설정 × 8시드 (완료 / 탐색률 / 부딪힘, 12-09 HEAD → 이번): low-lidar 5/8 → 3/8, 89.0 → 94.9%, 6.6 → 7.6 · low-depth 8/8 → 8/8, 96.1 → 96.1%, 0.2 → 0.4 · clean-depth 8/8 → 8/8, 95.9 → 95.9%, 0.0 → 0.1 · dwa+loop 5/8 → 6/8, 96.1 → 96.1%, 0.0 → 0.0
  - → 3.0 m 도착을 망쳐 코드 되돌림. 2.5 m는 후진만이 아니라 통로 한쪽으로 붙는 것(12-09 '다음' 1)이 먼저일 수 있음 (미확인)
- ✅ 기존 DWA(base) vs 궤도 특화 DWA(idle+eta+rot: `no_idle`, `eta_spread` 0.15, `rot_pen` 0.3) 8시드 600초 (`tools/eval_dwa.py`, `reports/2026-12-11_eval_dwa.json`). 벽 막힘(막힌 이동) / 탐색률 / 갇힘(탐색률 < 80 %) / t90 (둘 다 90 % 간 시드끼리)

  | 바닥 | base | 궤도 특화 | t90 base → 궤도 (시드 수) |
  |---|---|---|---|
  | off (슬립 없음) | 0.0 / 96.1 % / 0 | 0.0 / 91.5 % / 1 (seed 5) | 209 → 239초 (7) |
  | floor-ekf (궤도 슬립) | 29.1 / 91.4 % / 1 (seed 2) | **0.0 / 96.0 % / 0** | 189 → 198초 (7) |
  | zones-ekf (미끄러운 구역) | 5.2 / 91.5 % / 1 (seed 2) | 1.0 / 93.4 % / 1 (seed 5) | 236 → 233초 (6) |

  - 슬립 있을 때 벽 막힘이 줄고 (29.1 → 0, 5.2 → 1.0) floor-ekf 갇힘 0. 슬립 없으면 seed 5 갇힘이 새로 생김. 주행 시간(t90)은 줄지 않음 (같거나 9–30초 느림)
  - → 12-07 (5시드 300초)과 같은 결론. 기본값은 그대로 끔 (Unity는 슬립 켬이라 켤지 Unity 확인 후 결정)
- ✅ ROS 2 토픽 이름 확정 (sim2d 소스, `ros2 launch rescue_bringup sim_bringup.launch.py rviz:=false`): `ros2 topic hz` /scan 9.8, /wheel/odom 9.8, /imu/data 20, /tf 20, /map 2, /odometry/filtered 9.9, /slam/pose 9.8, /cmd_vel 9.8, /global_path 10 Hz. /tf는 odom→base_link (ekf_node), map→odom (custom_slam_node). /scan frame_id는 base_link (센서 static TF 없음 = 다음 항목). /camera/image_raw는 sim2d라 안 나옴 (Unity 소스에서만)
  - 다이어그램과 다르던 것: DWA는 custom_planner_node 안 (custom_dwa_node는 자리만), /camera/depth·victim_detector·/victim_pose 발행자 없음, /slam/pose·/explore/status·/ground_truth/odom 빠져 있었음 → README·노션 다이어그램·노드 표를 실제 이름으로 고침
- ✅ 센서 static TF (launch, `static_transform_publisher`): base_link → laser_frame (0, 0, 0.8 m = Unity `LidarSensor.height`, 로봇 중심), imu_link (0, 0, 0), camera_link (0.03, 0, 1.48 m, Pan/Tilt 회전은 무시한 근사). 브리지 frame_id: /scan laser_frame, /imu/data imu_link, /camera/image_raw camera_link. `view_frames`: map → odom → base_link → laser_frame·imu_link·camera_link, `tf2_echo map laser_frame` z 0.80. RViz2 캡처 (sim2d 소스, WSLg): 빨간 라이다 점이 지도 벽과 겹침 확인 → `reports/img/2026-12-11_rviz_{1_start,2_scan_overlay,3_explore}.png`. 처음 캡처는 라이다 점이 흰색이라 지도 위에서 안 보였음 → 빨간색 0.12 m
- ✅ RViz2 생존자 마커 (ROS 2, sim2d 소스): 브리지가 sim2d 사람 8명 + 가짜 잔해 8개 탐지 모델을 `/victim_detections` (vision_msgs/Detection3DArray, base_link)로, 정답 위치를 `/ground_truth/victims` (평가 전용)로 냄. `victim_detector_node`: 최근 `/slam/pose`로 지도 좌표 → `SurvivorMap` 군집 → `/victims` (MarkerArray: 확정 초록·의심 노랑·관측 수) + 확정 때 `/victim_pose` 한 번 (mission_manager가 받음)
  - ❌→✅ 처음엔 한 사람이 군집 여러 개로 확정돼 보고 16건 (진짜 5명, 1.3–2 m 간격 중복). 4 m 안 확정 군집을 한 사람으로 묶음 (`Explorer._count_people`과 같은 규칙) → 3배속 215초: **보고 5건 = 서로 다른 진짜 5/8명, 거짓 0, 위치 오차 평균 0.51 m·최대 0.92 m**
  - 주의: ament_python 패키지는 `--symlink-install`이어도 노드 파일을 복사 → 노드 고치면 다시 빌드 (처음 재실행은 옛 코드로 돎)
  - Unity 소스는 아직 (YOLO 탐지는 기존 `python main.py` 파이프라인에서만, /camera/image_raw → /victim_detections 연결 안 함). RViz2 마커 캡처는 사용자 화면 필요
  - RViz2 캡처 (12-12, 2배속): `reports/img/2026-12-12_rviz_victims_{1_suspects,2_explore,3_confirmed}.png`. 3번에 확정 초록 구 1개 (관측 76)가 회색 정답 원기둥 위에 겹침, 노란 의심 후보는 잔해 미끼 포함 여럿

## 이전 기록

2026-12-06 – 12-09 (문 끼임·DWA 차체 여유, 로드맵·궤도 슬립·EKF, 구급차 교착·임무 자동 종료·주차, SIGINT·좁은 통로)는 [docs/worklog/2026-12-06_09.md](2026-12-06_09.md)로 옮겼다.

2026-12-02 ~ 12-03 (자율주행 시작, 경계 탐색·경로 계획, DWA 지역 회피)은 [docs/worklog/2026-12-02_03.md](2026-12-02_03.md)로 옮겼다.

2026-12-05 (위치 추정 평가 도구, 루프 클로저, 탐지 → 지도 좌표, 깊이 카메라 낮은 잔해)는 [docs/worklog/2026-12-05.md](2026-12-05.md)로 옮겼다.
