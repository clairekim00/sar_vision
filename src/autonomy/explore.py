"""경계 탐색 운전자: 스캔마다 (스캔 정합 위치, 스캔 정합 지도)로 목표를 정하고 속도 명령을 낸다.

상태:
    - 목표가 없거나 도착했거나 replan_every초가 지나면 다시 계획 (지도가 계속 바뀌므로)
    - 앞이 막혀 block_replan초 넘게 서 있으면 다시 계획. 단 움직이는 물체 때문에 막힌 것이면 다시 계획하지 않고
      dyn_wait초까지 기다림 (구조대원이 지나가면 길이 다시 열림)
    - 지역 회피: local="dwa"(기본)면 DWAFollower + ObstacleTracker(움직이는 물체 예측), "pp"면 pure pursuit + 정지(2단계 비교 기준)
    - 전진 명령 중인데 stuck_time초 동안 0.3 m도 못 가면: 라이다에 안 보이는 장애물(낮은 잔해 등)에
      부딪힌 것 → 앞 1 m를 '부딪힌 곳'으로 지도에 표시하고 그 목표는 블랙리스트
    - 목표에 goal_timeout초 안에 못 가면 블랙리스트
    - 진척 감시: 목표가 있는데 stall_time초 구간 동안 순이동이 stall_dist m 미만이면 (제자리 회전 반복·끼임 등, 목표가 계속 바뀌어
      goal_timeout이 안 걸리는 경우) 지금 목표를 블랙리스트하고 escape_time초 뒤로 빠짐
    - 끼임(회전 명령에도 방향이 안 바뀜): 뒤로 빠지고, 막힌 회전 쪽 차체 모서리를 잠시 DWA 장애물로 주고, DWA는 잠시 반대로만 돎.
      같은 자리에서 반복되면 목표 포기 (_on_wedge)
    - 생존자 확인: 의심 탐지(Locator.suspects: 관측은 있지만 확정 전인 군집)가 check_max_dist 안에 생기면 경계 탐색을 멈추고
      그 위치가 4~8 m 거리에서 장애물 없이 보이는 자리로 가서(plan_view) 돌아서 look_time초 바라봄. 확정되거나, 다 봤거나,
      check_timeout이 지나거나, 못 가면 끝내고 경계 탐색을 이어 감. 한 번 확인한 위치는 다시 안 감.
      (2026-12-06 Unity: 놓친 2명 중 1명이 지나가며 관측 28번만 쌓여 확정 40번에 못 미침)
    - 깊이 카메라(depth.py)가 있으면 낮은 장애물 칸(low_pts)을 부딪힌 곳(bumps)처럼 플래너·DWA에 장애물로 준다 (부딪히기 전에 피함)
    - 출발점 복귀 (rth=True): 아래 셋 중 하나가 되면 경계 탐색을 멈추고 출발점(첫 스캔 정합 위치)으로 돌아옴 → 도착하면 정지 (mode "home").
        all_found: 확정한 생존자 수 ≥ expected_survivors (임무 정보로 받은 신고 인원 — 정답 위치는 안 씀). verify면 판정을 통과한 자리만 셈
        time: 경과 시간 + 복귀 예상 시간(경로 길이 / rth_speed × rth_margin + rth_buffer) ≥ mission_time
        explored: 경계 탐색이 끝남 (done / blocked)
      복귀 중 막힘·끼임 처리는 탐색과 같고, 블랙리스트 대신 경로만 다시 계획 (부딪힌 곳은 장애물로 남음).
    - 갈 경계가 계속 없으면 정지 (end = "done": 남은 경계 없음 = 탐색 완료, "blocked": 남은 경계 중 실패로 포기한 것이 있음 = 막힘).
      끝나도 정지 명령만 보내고 제어는 반납하지 않음 — 반납하면 정답 지도(NavGrid)를 쓰는 Unity 자체 탐색이 이어서 움직여
      주행 결과가 섞임 (2026-12-06 결정). 반납(drive off)은 노드가 끝날 때(stop)만
정답 위치·지도는 쓰지 않는다.
"""

from __future__ import annotations

import logging
import math
from typing import Callable

import numpy as np

from .control import Command, PathFollower
from .dwa import DWAFollower
from .grid import OCC
from .planner import FrontierPlanner, Plan
from .tracker import ObstacleTracker

log = logging.getLogger("sar_vision.autonomy")


class Explorer:
    def __init__(self, send: Callable[[dict], bool], planner: FrontierPlanner | None = None,
                 follower: PathFollower | None = None, replan_every: float = 3.0, goal_timeout: float = 60.0,
                 stuck_time: float = 5.0, block_replan: float = 2.0, local: str = "dwa", dyn_wait: float = 8.0,
                 stall_time: float = 30.0, stall_dist: float = 1.0, escape_time: float = 1.5):
        self.send = send
        self.planner = planner or FrontierPlanner()
        self.local = local
        self.follower = follower or (DWAFollower() if local == "dwa" else PathFollower())
        self.tracker = ObstacleTracker() if local == "dwa" else None
        self.dyn_wait = dyn_wait
        # 충돌 예측: 나가는 모든 명령(후진·회전·정지 포함)을 움직이는 물체의 예측 위치와 비교해 위험하면 바꿈 (dwa.guard, 기본 꺼짐)
        self.guard_enabled = False
        self._guard_ctx = None                   # 이번 스텝의 (위치, 스캔, 장애물 점, 물체 트랙)
        self._t_guard_log = -1e9
        self.stall_time, self.stall_dist, self.escape_time = stall_time, stall_dist, escape_time
        self._stall = (None, 0.0)
        self._escape_until = -1.0
        self._t_clear = -1e9
        self._wedge = (None, 0.0)
        self.wedge_time = 3.0                    # 회전 명령에도 이만큼(초) 방향이 안 바뀌면 끼임
        self.wedge_mark_sec = 60.0               # 끼임으로 표시한 차체 모서리 점을 DWA에 주는 시간
        self.wedge_repeat, self.wedge_repeat_sec, self.wedge_repeat_r = 3, 60.0, 1.0   # 같은 자리(r m) 끼임 n번 / s초 → 목표 포기
        self._wedge_marks: list[tuple[np.ndarray, float]] = []      # (모서리 점, 시각) — DWA 전용, 플래너 지도에는 안 넣음
        self._wedge_spots: list[tuple[np.ndarray, float]] = []
        self._t_dyn = None
        # 탈출 동작: 같은 자리(spot_r m 안)에 spot_sec초 넘게 머물면 DWA.plan_escape로 경로 방향으로 돌아설 동작 조합을 찾아 실행
        self.escape_plan = True
        self.spot_r, self.spot_sec = 0.6, 20.0
        self._spot = (None, 0.0)
        self._maneuver: list[tuple[float, float, float]] = []      # (v, w, 끝 시각)
        self.maneuver_repeat, self.maneuver_repeat_sec, self.maneuver_repeat_r = 2, 120.0, 1.0   # 같은 자리 r m에서 s초 안에 n번 했으면 더 안 함
        self._maneuver_spots: list[tuple[np.ndarray, float]] = []
        self.replan_every, self.goal_timeout = replan_every, goal_timeout
        self.stuck_time, self.block_replan = stuck_time, block_replan
        self.plan: Plan | None = None
        self.finished = False
        self.end: str | None = None             # 끝난 이유: "done" (남은 경계 없음) / "blocked" (남은 경계에 실패로 포기한 것이 있음)
        self.last_cmd = Command(0.0, 0.0)
        self._t_plan = -1e9
        self._t_goal = 0.0
        self._t_block = None
        self._blocked_replans = 0
        self._no_goal = 0
        self._progress = (None, 0.0)            # (위치, 시각): 전진 명령 중 진척 확인
        self.stats = {"plans": 0, "goals": 0, "reached": 0, "blacklisted": 0, "bumps": 0, "blocked_replans": 0,
                      "dyn_waits": 0, "stalls": 0, "wedged": 0, "wedge_giveup": 0, "end_blocked": 0,
                      "checks": 0, "check_confirmed": 0, "check_failed": 0, "check_rejected": 0,
                      "guards": 0, "guards_rear": 0, "maneuvers": 0, "maneuver_none": 0, "maneuver_abort": 0}
        # 생존자 확인: 의심 탐지(확정 전 군집)가 생기면 경계 탐색을 잠시 멈추고 보이는 자리로 가서 바라봄 (check_*)
        self.check_enabled = False              # 기본 꺼짐: 2026-12-06 Unity 1회에서 임무 지표가 나빠짐 (sim2d 사람 모델로 켬·끔 비교 전까지)
        self.check_max_dist = 25.0               # 이보다 먼 의심 위치는 아직 안 감 (직선 거리 m)
        self.check_max_dist_tri = 12.0           # 방향 교차로 찾은 자리는 이 안에서만: 16~18 m에서 되돌아간 Unity 4회 모두 가던 쪽 사람을 놓침, 7~9 m 3회는 괜찮음 (12-30)
        self.check_timeout = 45.0                # 확인 하나에 쓰는 최대 시간 (초)
        # 나중에 들르기 (rth·mission_time일 때, 2027-01-01): 임무 시간의 late_frac이 지나거나 경계 탐색이 끝나면, 약하게 본 자리(late_kw)도 의심 위치로 받아
        # 멀어도 들름. Unity 90회에서 07을 놓친 24회 중 23회는 의심 위치로 한 번도 안 올라갔고, 탐색률 95% 뒤 복귀 전까지 시간이 남음
        self.late_check = False
        self.late_frac = 0.6
        self.late_kw = {"min_obs": 4, "min_conf": 0.5}     # Unity SurvivorTracker가 구조대에 알리는 기준과 같음
        self.late_max_dist, self.late_timeout = 60.0, 90.0
        self.look_time = 5.0                     # 보이는 자리에 도착해 바라보는 시간 (초): 18 fps면 관측 40번에 약 2~3초
        self.check_r = (4.0, 7.0)                # 볼 자리 거리 범위 (m): 가는 길에 이 범위에서 보이면 바로 바라봄, 아니면 볼 자리(경로 끝)에 도착해서
        self.verify = False                      # 바라보는 동안 잡힌 비율로 판정: 낮으면 그 자리 확정 기준을 두 배로 (survivors.reject)
        self.verify_rate = 3.0                   # 바라보는 동안 초당 이만큼 이상 잡혀야 사람으로 봄 (sim2d: 사람 4~11/초, 거짓 잔해 약 2/초). 3.5는 시드 10개에서 일찍 복귀 4→3/10뿐, 진짜 사람 2명 떨어짐 (12-21)
        self.survivors = None                    # SurvivorMap (verify에 필요, node·sim2d가 넣어 줌)
        self.check: dict | None = None           # 진행 중인 확인: xy, t0, phase("go"/"look"), t_look
        self._checked: list[np.ndarray] = []     # 확인을 끝낸 위치 (결과와 무관하게 다시 안 감)
        self._verified: list[np.ndarray] = []    # 판정을 통과한 위치 (verify일 때 '모두 확정' 인원은 여기만 셈)
        self._rejected: list[np.ndarray] = []    # 판정에 떨어진 위치 (같은 자리 재확인 횟수 세기)
        self.recheck_max = 1                     # 같은 자리(3 m) 판정 탈락 뒤 재확인 횟수 상한 (12-23 Unity 2회차: 같은 자리 3번, 200초 뒤 확인 187초)
        self._t_check_plan = -1e9
        # 출발점 복귀 (Return-to-Home)
        self.rth = False
        self.mission_time: float | None = None   # 임무 시간 한도 (초, 첫 스캔부터). None = 시간 조건 없음
        self.expected_survivors: int | None = None   # 신고된 요구조자 수 (임무 정보). None = 인원 조건 없음
        self.rth_speed = 0.4                     # 복귀 시간 추정용 평균 속도 (m/s) — 처음 30초만. 그 뒤로는 지금까지 실제 평균 속도 (회전·회피 포함)
        self.home_done_r = 2.5                   # 출발점 근처 경로 끝(plan_to가 고른 주행 가능 칸)에 도착했으면 이 거리 안이면 도착으로 봄
        self.rth_noplan_sec, self.rth_bump_clears = 10.0, 3   # 복귀 경로 없음이 이만큼 이어지면 부딪힘 점을 지움 (복귀 중 것 먼저, 외딴 칸 무시로도 안 되면 복귀 전 것까지), 최대 횟수
        self.rth_gap_jump = 8.0                  # 다시 계획한 복귀 경로가 남은 옛 경로보다 이만큼(m) 넘게 길면 옛 경로의 막힌 칸을 고정 (_close_gap)
        self.rth_speck_cells = 4                 # 그래도 경로 없음이면 이 칸 수 이하 외딴 장애물 덩어리를 무시 (planner.drop_specks). 사람 지름 0.7 m = 0.5 m 칸 최대 2×2 (12-21 s3: 340초 1칸 → 350초 2칸)
        self.rth_margin, self.rth_buffer = 1.3, 20.0
        self.rth_eta_every = 5.0                 # 복귀 예상 시간을 다시 재는 주기 (초, Dijkstra 한 번)
        self.rth_merge_r = 4.0                   # 생존자 수를 셀 때 이 거리(m) 안 확정 군집은 한 사람 (localize.suspects의 sep과 같음)
        self.home_r = 1.0                        # 출발점 이 거리(m) 안이면 도착
        self.home: np.ndarray | None = None
        self.home_how: str | None = None         # 도착 방식: "도착" / "출발점 근처 막힘 (...)"
        self.mode = "explore"                    # explore → return → (park) → home
        # 임무 끝 주차 (2026-12-08): 출발점에 도착한 뒤 park_xy(지도 좌표, 임무 정보 = 지휘소가 정한 대기 장소)로 옮겨 정지.
        # Unity 출발점이 구급차가 기지를 오가는 교차로라, 임무 끝나고 그 자리에 서 있으면 복귀 구급차가 1116초 막힘.
        # 라이다 지도로 '벽 옆'을 고르는 방식은 출발점 주변이 트인 곳이라 도로 한가운데를 골라 쓰지 않음.
        self.park_xy: np.ndarray | None = None   # None = 출발점에 그대로 정지 (예전 동작)
        self.park_timeout = 90.0                 # 주차 이동 최대 시간 (초). 넘으면 그 자리에 정지
        self.park_how: str | None = None
        self._t_park: float | None = None
        self.rth_reason: str | None = None       # all_found / time / explored
        self.home_eta: float | None = None       # 최근 복귀 예상 시간 (초)
        self._t_eta = -1e9
        self._t_start: float | None = None
        self._odo, self._last_xy = 0.0, None     # 스캔 정합 위치로 잰 주행 거리 (평균 속도 추정용)
        self._t_return: float | None = None
        self._t_noplan: float | None = None
        self._rth_bump0, self._bump_clears = 0, 0    # 복귀 시작 때 부딪힘 점 수, 복귀 중 부딪힘 점을 지운 횟수
        self.stats.update(rth_replans=0, rth_noplan=0, rth_bump_clears=0, rth_speck_drops=0, rth_gap_closes=0)

    def stop(self) -> None:
        self.send({"type": "cmd_vel", "lin": 0.0, "ang": 0.0})
        self.send({"type": "drive", "on": False})

    def _replan(self, grid, pose, now, why: str) -> None:
        plan = self.planner.plan(grid, pose, now)
        self.stats["plans"] += 1
        self._t_plan = now
        if plan.goal is None:
            self._no_goal += 1
            self.plan = plan
            self.follower.set_path([])
            if self._no_goal >= 3 and self.planner.blacklist and now - self._t_clear > 300.0:
                # 끝내기 전에 블랙리스트를 비우고 한 번 더 (지나가던 물체·일시적 막힘 때문에 포기한 목표가 있을 수 있음)
                log.info("갈 경계 없음 → 블랙리스트 %d개 비우고 다시 확인", len(self.planner.blacklist))
                self.planner.blacklist.clear()
                self._t_clear = now
                self._no_goal = 0
                return
            if self._no_goal >= 3 and self.rth and self.mode == "explore":
                self.end = "done" if plan.explored else "blocked"
                self.stats["end_blocked"] = int(self.end == "blocked")
                log.info("경계 탐색 %s: %s", "완료" if self.end == "done" else "중단 (막힘)", plan.reason)
                self._start_return(now, "explored")
                return
            if self._no_goal >= 3 and not self.finished:
                # 끝내는 동작은 같지만 이유를 구분: 남은 경계가 없음(done) vs 남은 경계 중 실패로 포기한 것이 있음(blocked).
                # 2026-12-06 sim2d: '완료' 중 탐색률 50%·85%가 실은 블랙리스트 때문에 끝난 막힘이었음
                self.finished = True
                self.end = "done" if plan.explored else "blocked"
                self.stats["end_blocked"] = int(self.end == "blocked")
                log.info("경계 탐색 %s: %s (계획 %d번, 목표 %d개 중 도착 %d, 블랙리스트 %d, 부딪힘 %d)",
                         "완료" if self.end == "done" else "중단 (막힘)", plan.reason,
                         self.stats["plans"], self.stats["goals"], self.stats["reached"],
                         self.stats["blacklisted"], self.stats["bumps"])
            return
        self._no_goal = 0
        new_goal = self.plan is None or self.plan.goal is None or np.hypot(*(plan.goal.xy - self.plan.goal.xy)) > 1.0
        if new_goal:
            self._t_goal = now
            self._blocked_replans = 0
            self.stats["goals"] += 1
            log.info("경계 목표 (%s): (%.1f, %.1f) 거리 %.1f m, 경계 %d칸, 후보 %d개", why, *plan.goal.xy,
                     plan.goal.dist, plan.goal.size, len(plan.frontiers))
        self.plan = plan
        self.follower.set_path(plan.path)

    # ── 생존자 확인 ──
    def is_late(self, now: float) -> bool:
        return (self.late_check and self.mission_time is not None and self._t_start is not None
                and (self.rth_reason == "explored" or now - self._t_start >= self.late_frac * self.mission_time))

    def suspect_kw(self, now: float) -> dict:
        """SurvivorMap.suspects에 줄 기준: 나중에 들르기 때만 약한 자리까지."""
        return self.late_kw if self.is_late(now) else {}

    def _time_for_check(self, grid, pose, now: float) -> bool:
        """탐색이 끝나 복귀하는 중의 나중에 들르기: 확인 하나를 다 쓰고도 시간 한도 안에 돌아올 수 있을 때만 (탐색 중엔 _rth_trigger가 끊음)."""
        if self.mode != "return" or not self.is_late(now):
            return True
        self._update_eta(grid, pose, now)
        return now - self._t_start + self.home_eta + self.late_timeout < self.mission_time

    def _start_check(self, pose: np.ndarray, now: float, suspects: np.ndarray | None) -> None:
        if not self.check_enabled or suspects is None or not len(suspects):
            return
        best, bd = None, self.late_max_dist if self.is_late(now) else self.check_max_dist
        for s in suspects:
            if any(np.hypot(*(s - c)) < 3.0 for c in self._checked):
                continue
            d = float(np.hypot(*(s - pose[:2])))
            if d > self.check_max_dist_tri and self.survivors is not None and any(np.array_equal(s, p) for p in self.survivors.crossings):
                continue                         # _checked에 안 넣음: 나중에 가까이 지나가면 확인
            if d < bd:
                best, bd = s, d
        if best is None:
            return
        self.check = {"xy": np.asarray(best, float).copy(), "t0": now, "phase": "go", "t_look": None}
        self._t_check_plan = -1e9
        self.stats["checks"] += 1
        log.info("생존자 확인 시작: 의심 위치 (%.1f, %.1f), 거리 %.1f m", *best, bd)

    def _end_check(self, now: float, ok: bool, why: str, remember: bool = True) -> None:
        c = self.check
        self.check = None
        if remember:                             # 판정에 떨어진 자리는 빼둠: 관측이 더 쌓이면 다시 의심으로 올라와 재확인 (SurvivorMap.recheck_n)
            self._checked.append(c["xy"])
        self.stats["check_confirmed" if ok else "check_failed"] += 1
        log.info("생존자 확인 %s: (%.1f, %.1f) %s, %.0f초", "확정" if ok else "끝 (확정 못 함)", *c["xy"], why, now - c["t0"])
        self.plan = None                         # 경계 탐색 이어서 (바로 다시 계획)
        self.follower.set_path([])
        self._stall = (None, now)

    def _check_step(self, grid, pose, scan, now, tracks, bumps, suspects, confirmed) -> Command:
        c = self.check
        xy = c["xy"]
        if now - c.get("t_sent", -1e9) >= 1.0:
            # Unity 센서 헤드는 몸체와 따로 돌기 때문에(360° 회전·훑기) 몸체를 돌리는 것만으로는 카메라가 안 봄 → 헤드를 그 위치로 (2026-12-06)
            c["t_sent"] = now
            self.send({"type": "look", "x": round(float(xy[0]), 2), "y": round(float(xy[1]), 2), "sec": 1.5})
        verify = self.verify and self.survivors is not None
        if not verify and confirmed is not None and len(confirmed) and np.hypot(*(confirmed - xy).T).min() < 4.0:
            self._end_check(now, True, "군집 확정")
            return self._send(Command(0.0, 0.0))
        gone = suspects is None or not len(suspects) or np.hypot(*(suspects - xy).T).min() > 4.0
        if verify:                               # 판정 모드: 가는 동안 확정돼도(거짓일 수 있음) 바라보고 판정할 때까지 계속
            gone = gone and (confirmed is None or not len(confirmed) or np.hypot(*(confirmed - xy).T).min() > 4.0)
        if gone:
            self._end_check(now, False, "의심 군집이 사라짐 (다른 군집에 합쳐짐)")
            return self._send(Command(0.0, 0.0))
        timeout = self.late_timeout if self.is_late(c["t0"]) else self.check_timeout
        if now - c["t0"] > timeout:
            self._end_check(now, False, f"{timeout:.0f}초 넘음")
            return self._send(Command(0.0, 0.0))
        d = float(np.hypot(*(xy - pose[:2])))
        if c["phase"] == "go":
            if self.check_r[0] <= d <= self.check_r[1] and self.planner._line_free(pose[:2], xy, grid.classify() != OCC, grid):
                c["phase"], c["t_look"] = "look", now
            else:
                if now - self._t_check_plan > self.replan_every:
                    self._t_check_plan = now
                    p = self.planner.plan_view(grid, pose, xy, *self.check_r)
                    if p.goal is None:
                        self._end_check(now, False, p.reason)
                        return self._send(Command(0.0, 0.0))
                    self.plan = p
                    self.follower.set_path(p.path)
                cmd = self.follower.step(pose, scan, tracks, bumps)
                if cmd.done:
                    c["phase"], c["t_look"] = "look", now
                else:
                    return self._send(cmd)
        # 바라보기: 의심 위치 쪽으로 돌고 멈춰서 카메라로 봄
        err = math.remainder(math.atan2(xy[1] - pose[1], xy[0] - pose[0]) - pose[2], 2 * math.pi)
        if now - c["t_look"] > self.look_time and abs(err) < math.radians(15):
            if verify:
                rate = self.survivors.hits_since(xy, c["t_look"]) / max(now - c["t_look"], 1e-6)
                if rate >= self.verify_rate:
                    n = self.survivors.clear(xy, now)
                    self._verified.append(xy.copy())
                    self._end_check(now, True, f"바라보는 동안 초당 {rate:.1f}번 잡힘" + (f" (재확인 통과, 군집 {n}개)" if n else ""))
                else:
                    n = self.survivors.reject(xy)
                    self.stats["check_rejected"] += 1
                    seen = sum(np.hypot(*(xy - r)) < 3.0 for r in self._rejected)
                    self._rejected.append(xy.copy())
                    last = seen >= self.recheck_max      # 재확인도 떨어지면 다시 안 감
                    self._end_check(now, False, f"바라보는 동안 초당 {rate:.1f}번 → " + ("재확인도 탈락, 다시 안 감" if last else "재확인 통과 전까지 확정 안 함") + f" (군집 {n}개)", remember=last)
            else:
                self._end_check(now, False, "바라봤지만 확정 안 됨")
            return self._send(Command(0.0, 0.0))
        ang = float(np.clip(1.5 * err, -0.8, 0.8)) if abs(err) > math.radians(8) else 0.0
        if abs(err) > math.radians(15):
            c["t_look"] = now                    # 다 돌고 나서부터 시간을 잼
        return self._send(Command(0.0, ang))

    # ── 출발점 복귀 ──
    def _update_eta(self, grid, pose, now) -> None:
        if now - self._t_eta < self.rth_eta_every:
            return
        self._t_eta = now
        p = self.planner.plan_to(grid, pose, self.home)
        length = p.goal.dist if p.goal is not None else float(np.hypot(*(pose[:2] - self.home))) * 1.5   # 경로 없으면 직선의 1.5배로 어림
        el = now - self._t_start
        v = max(self._odo / el, 0.2) if el > 30.0 else self.rth_speed
        self.home_eta = length / v * self.rth_margin + self.rth_buffer

    def _count_people(self, confirmed: np.ndarray) -> int:
        """확정 군집을 rth_merge_r m 안끼리 한 사람으로 묶어 센 수. 한 사람의 관측이 군집 여러 개로 나뉘어 각각 확정되는 일이 있음
        (2026-12-07 sim2d: 거짓 확정 0인데 확정 군집 8개 = 실제 4~6명 → 일찍 복귀)."""
        reps: list[np.ndarray] = []
        for c in np.asarray(confirmed, float).reshape(-1, 2):
            if not any(np.hypot(*(c - r)) <= self.rth_merge_r for r in reps):
                reps.append(c)
        return len(reps)

    def _rth_trigger(self, grid, pose, now, confirmed) -> str | None:
        if self.verify and confirmed is not None:
            # 바라보고 판정을 통과한 자리만 셈: 관측 40번은 구조대가 사람을 옮기는 장면에서도 2~3초면 참 (2026-12-28 Unity: 거짓 확정 11개 중 8개가 확인 없이 확정)
            conf = np.asarray(confirmed, float).reshape(-1, 2)
            confirmed = np.array([v for v in self._verified if len(conf) and np.hypot(*(conf - v).T).min() <= self.rth_merge_r]).reshape(-1, 2)
        if self.expected_survivors is not None and confirmed is not None and self._count_people(confirmed) >= self.expected_survivors:
            return "all_found"
        if self.mission_time is not None:
            self._update_eta(grid, pose, now)
            if now - self._t_start + self.home_eta >= self.mission_time:
                return "time"
        return None

    def _start_return(self, now: float, reason: str) -> None:
        if self.check is not None and reason != "explored":
            self._end_check(now, False, "복귀 시작")
        self.mode, self.rth_reason, self._t_return = "return", reason, now
        self._rth_bump0 = len(self.planner.bumps)
        self.plan = None
        self.follower.set_path([])
        self._t_plan = -1e9
        self._stall = (None, now)
        log.info("출발점 복귀 시작 (%s): 경과 %.0f초, 예상 복귀 %s초", {"all_found": "생존자 모두 확정", "time": "시간 한도",
                 "explored": "탐색 끝"}[reason], now - self._t_start, f"{self.home_eta:.0f}" if self.home_eta is not None else "-")

    def _arrive(self, now: float, d: float, why: str) -> Command:
        self.home_how = why
        log.info("출발점 %s: 복귀 %.0f초 (전체 %.0f초), 남은 거리 %.2f m", why, now - self._t_return, now - self._t_start, d)
        self.plan = None
        self.follower.set_path([])
        self._escape_until = -1.0
        if self.park_xy is not None and self.mode == "return":
            self.mode, self._t_park, self._t_plan = "park", now, -1e9
            log.info("주차 위치 (%.1f, %.1f)로 이동 (출발점 자리를 비움)", *self.park_xy)
            return self._send(Command(0.0, 0.0))
        return self._halt()

    def _halt(self) -> Command:
        self.mode, self.finished = "home", True
        self.plan = None
        self.follower.set_path([])
        self.last_cmd = Command(0.0, 0.0, done=True)
        self.send({"type": "cmd_vel", "lin": 0.0, "ang": 0.0})
        return self.last_cmd

    def _parked(self, now: float, why: str) -> Command:
        d = float(np.hypot(*(self._last_xy - self.park_xy))) if self._last_xy is not None else float("nan")
        self.park_how = f"{why}, 주차 위치까지 {d:.2f} m"
        log.info("주차 끝: %s (%.0f초)", self.park_how, now - self._t_park)
        return self._halt()

    def _park_step(self, grid, pose, scan, now, tracks, bumps) -> Command:
        d = float(np.hypot(*(pose[:2] - self.park_xy)))
        if d < self.home_r:
            return self._parked(now, "도착")
        if now - self._t_park > self.park_timeout:
            return self._parked(now, f"{self.park_timeout:.0f}초 안에 못 감")
        if self.plan is None or self.plan.goal is None or now - self._t_plan > self.replan_every:
            self._t_plan = now
            p = self.planner.plan_to(grid, pose, self.park_xy)
            if p.goal is None:
                return self._parked(now, f"경로 없음 ({p.reason})")
            self.plan = p
            self.follower.set_path(p.path)
        cmd = self.follower.step(pose, scan, tracks, bumps)
        if cmd.done:                             # 경로 끝 = 주차 위치에서 가장 가까운 주행 가능 칸
            return self._parked(now, "도착 (가장 가까운 주행 가능 칸)")
        if cmd.blocked and not cmd.dynamic:
            if self._t_block is None:
                self._t_block = now
            elif now - self._t_block > self.block_replan:
                self._t_block = None
                self.plan = None
        else:
            self._t_block = None
        return self._send(cmd)

    def _return_step(self, grid, pose, scan, now, tracks, bumps) -> Command:
        d = float(np.hypot(*(pose[:2] - self.home)))
        if d < self.home_r or (getattr(self, "_home_end", False) and d < self.home_done_r):
            return self._arrive(now, d, "도착")
        if self.plan is None or self.plan.goal is None or now - self._t_plan > self.replan_every:
            self._t_plan = now
            p = self.planner.plan_to(grid, pose, self.home)
            self.stats["rth_replans"] += 1
            if p.goal is None:
                self.stats["rth_noplan"] += 1
                if self._t_noplan is None:
                    self._t_noplan = now
                    log.info("복귀 경로 없음: %s", p.reason)
                elif (now - self._t_noplan > self.rth_noplan_sec and self._bump_clears < self.rth_bump_clears
                      and len(self.planner.bumps) > self._rth_bump0):
                    # 복귀 중 부딪힘 점이 길을 끊음 (라이다에 안 보이는 구급차 등, 움직였을 수 있음) → 복귀 중 것만 지우고 다시 계획
                    # (2026-12-18 Unity: 영구 부딪힘 점 7개로 경로 없음, 23분 정지. 재생: 복귀 중 점을 빼면 79.2 m 경로)
                    n = len(self.planner.bumps) - self._rth_bump0
                    del self.planner.bumps[self._rth_bump0:]
                    self._bump_clears += 1
                    self.stats["rth_bump_clears"] += 1
                    self._t_noplan = None
                    log.info("복귀 경로 없음 %.0f초 → 복귀 중 부딪힘 점 %d개 지우고 다시 계획 (%d/%d번)", self.rth_noplan_sec, n,
                             self._bump_clears, self.rth_bump_clears)
                elif now - self._t_noplan > self.rth_noplan_sec and not self.planner.drop_specks:
                    # 지울 부딪힘 점이 없으면 지도의 외딴 장애물 칸(지나간 사람 자국 등)을 무시하고 다시 계획, 복귀 끝까지 유지
                    self.planner.drop_specks = self.rth_speck_cells
                    self.planner.closed.clear()           # 고정한 막힌 점이 진짜 문을 막았을 수도 있음 (지나가던 사람)
                    self.stats["rth_speck_drops"] += 1
                    self._t_noplan = None
                    log.info("복귀 경로 없음 %.0f초 → %d칸 이하 외딴 장애물 칸 무시하고 다시 계획", self.rth_noplan_sec, self.rth_speck_cells)
                elif (now - self._t_noplan > self.rth_noplan_sec and self._bump_clears < self.rth_bump_clears
                      and self.planner.bumps):
                    # 그래도 없으면 복귀 전 부딪힘 점도 지움 (2026-12-24 Unity: 복귀 1·11초 전 점 2개가 로봇을 2칸에 가둬 1200초 제한까지 정지)
                    n = len(self.planner.bumps)
                    self.planner.bumps.clear()
                    self._rth_bump0 = 0
                    self._bump_clears += 1
                    self.stats["rth_bump_clears"] += 1
                    self._t_noplan = None
                    log.info("복귀 경로 없음 %.0f초 → 복귀 전 부딪힘 점까지 %d개 지우고 다시 계획 (%d/%d번)", self.rth_noplan_sec, n,
                             self._bump_clears, self.rth_bump_clears)
                self.plan = None
                self.follower.set_path([])
                return self._send(Command(0.0, 0.0))
            self._t_noplan = None
            self._close_gap(grid, pose, p)
            self.plan = p
            self.follower.set_path(p.path)
        cmd = self.follower.step(pose, scan, tracks, bumps)
        if cmd.done:                             # 경로 끝 = 출발점에서 가장 가까운 주행 가능 칸 (출발점 칸이 벽 부풀림 안일 수 있음)
            self._home_end = True
            return self._return_step(grid, pose, scan, now, tracks, bumps) if d < self.home_done_r else self._send(Command(0.0, 0.0))
        if cmd.blocked and not cmd.dynamic:
            if self._t_block is None:
                self._t_block = now
            elif now - self._t_block > self.block_replan:
                self._t_block = None
                self.stats["blocked_replans"] += 1
                if d < self.home_done_r:
                    return self._arrive(now, d, "출발점 근처 막힘 (앞이 막힘)")
                self.plan = None
        else:
            self._t_block = None
        return self._send(cmd)

    def _close_gap(self, grid, pose, p: Plan) -> None:
        """새 경로가 rth_gap_jump m 넘게 길어졌고 옛 경로 위 칸이 이제 막혔으면 그 칸을 복귀 끝까지 장애물로 고정 (planner.closed).
        2026-12-21 sim2d found-verify s4: 비스듬한 빔이 지운 가짜 벽 틈이 가까이 가면 닫히고 멀어지면 다시 열려 165초 왕복."""
        old = self.plan.path if self.plan is not None and self.plan.goal is not None else None
        if not old or len(old) < 2:
            return
        pts = np.asarray(old, float)
        i = int(np.argmin(np.hypot(*(pts - pose[:2]).T)))
        rest = pts[i:]
        old_len = float(np.hypot(*np.diff(rest, axis=0).T).sum()) if len(rest) > 1 else 0.0
        if p.goal.dist <= old_len + self.rth_gap_jump:
            return
        dense = np.concatenate([a + (b - a) * np.linspace(0, 1, max(2, int(np.hypot(*(b - a)) / (grid.cell * 0.5))))[:, None]
                                for a, b in zip(rest[:-1], rest[1:])])
        trav = self.planner.traversable(grid)
        c = grid.to_cell(dense)
        ok = grid.in_bounds(c)
        blocked = dense[ok][~trav[c[ok, 1], c[ok, 0]]]
        blocked = blocked[np.hypot(*(blocked - pose[:2]).T) > self.planner.robot_radius]   # 로봇 자리는 막지 않음 (출발 칸이 사라짐)
        if len(blocked):
            self.planner.closed.extend(blocked)
            self.stats["rth_gap_closes"] += 1
            log.info("복귀 경로가 %.0f → %.0f m로 길어짐: 옛 경로의 막힌 점 %d개를 복귀 끝까지 장애물로 고정", old_len, p.goal.dist, len(blocked))

    def _send(self, cmd: Command) -> Command:
        if self.guard_enabled and self._guard_ctx is not None and hasattr(self.follower, "guard"):
            pose, scan, extra, tracks, now = self._guard_ctx
            self._guard_ctx = None               # 한 스텝에 한 번
            g = self.follower.guard(pose, scan, extra, tracks, cmd)
            if g is not None:
                cmd = self._on_threat(pose, now, cmd, *g)
        self.last_cmd = cmd
        self.send({"type": "cmd_vel", "lin": round(cmd.lin, 3), "ang": round(cmd.ang, 3)})
        return cmd

    def _on_threat(self, pose: np.ndarray, now: float, old: Command, new: Command, ttc: float, tr) -> Command:
        d = tr.pos - pose[:2]
        bearing = math.degrees(math.remainder(math.atan2(d[1], d[0]) - pose[2], 2 * math.pi))      # 왼쪽 +
        rear = abs(bearing) > 90.0
        self.stats["guards"] += 1
        self.stats["guards_rear"] += rear
        self.send({"type": "collision", "sec": round(ttc, 2), "x": round(bearing, 1), "y": round(float(np.hypot(*d)), 2)})   # Unity 화면 경고
        if now - self._t_guard_log >= 2.0:
            self._t_guard_log = now
            log.info("충돌 예측: %s %.0f° %.1f m, 속도 %.1f m/s, %.1f초 뒤 → 명령 (%.1f, %.1f) → (%.1f, %.1f)", "뒤" if rear else "앞", bearing,
                     np.hypot(*d), tr.speed, ttc, old.lin, old.ang, new.lin, new.ang)
        return new

    def _fail_goal(self, now: float, why: str) -> None:
        if self.check is not None:               # 확인하러 가다가 막힘·진척 없음 → 확인만 끝내고 경계는 블랙리스트하지 않음
            self._end_check(now, False, why)
            return
        if self.mode == "park":                  # 주차 중 막힘·진척 없음: 그 자리에 정지 (출발점은 이미 비켰거나 비키는 중)
            self._parked(now, f"막힘 ({why})")
            return
        if self.mode == "return":                # 출발점은 블랙리스트하지 않음: 경로만 다시 (부딪힌 곳은 이미 장애물로 표시됨)
            if self._last_xy is not None and np.hypot(*(self._last_xy - self.home)) < self.home_done_r:
                # 출발점 바로 앞에서 막힘 = 출발점 자리가 차 있음 → 그 자리에서 도착 처리 (더 파고들면 부딪힘 표시가 쌓여 오히려 멀어짐:
                # 2026-12-07 Unity 출발점이 구급차 진입로라 구급차가 막아 1.6 m 앞에서 부딪힘 22번, 11 m 밀려남)
                self._arrive(now, float(np.hypot(*(self._last_xy - self.home))), f"출발점 근처 막힘 ({why})")
                return
            log.info("복귀 경로 다시 계획 (%s)", why)
            self.plan = None
            self.follower.set_path([])
            return
        if self.plan is not None and self.plan.goal is not None:
            self.planner.add_blacklist(self.plan.goal.xy, now)
            self.stats["blacklisted"] += 1
            log.info("경계 목표 포기 (%s): (%.1f, %.1f)", why, *self.plan.goal.xy)
        self.plan = None
        self.follower.set_path([])

    def _on_wedge(self, pose: np.ndarray, now: float) -> None:
        """끼임 = 라이다로는 돌 수 있는데 못 돎 (차체 옆 센서 사각의 낮은 잔해 등, 2026-12-06 sim2d).
        1) 그 회전에서 앞장서는 차체 모서리 두 곳 바로 바깥을 wedge_mark_sec초 동안 DWA 장애물로 줌 (위치가 추정이라 플래너 지도에는 안 넣음:
           틀린 자리에 영구 표시하면 문을 막을 수 있음)
        2) DWA는 잠시 반대 방향으로만 돎 (on_wedge)
        3) 같은 자리에서 wedge_repeat번 넘게 끼이면 목표 포기"""
        s = math.copysign(1.0, self.last_cmd.ang)
        hl = getattr(self.follower, "half_len", 0.72) + 0.1
        hw = getattr(self.follower, "half_wid", 0.5) + 0.1
        c, si = math.cos(pose[2]), math.sin(pose[2])
        # 반시계(+) 회전이면 앞-왼쪽·뒤-오른쪽 모서리가, 시계(-)면 앞-오른쪽·뒤-왼쪽 모서리가 앞장섬
        for lx, ly in ((hl, s * hw), (-hl, -s * hw)):
            self._wedge_marks.append((pose[:2] + np.array([c * lx - si * ly, si * lx + c * ly]), now))
        flip = getattr(self.follower, "on_wedge", None)
        if flip:
            flip()
        self._wedge_spots = [(p, t) for p, t in self._wedge_spots if now - t < self.wedge_repeat_sec]
        self._wedge_spots.append((pose[:2].copy(), now))
        if sum(np.hypot(*(p - pose[:2])) < self.wedge_repeat_r for p, _ in self._wedge_spots) >= self.wedge_repeat:
            self.stats["wedge_giveup"] += 1
            self._fail_goal(now, "같은 자리 끼임 반복")
            self._wedge_spots.clear()

    def step(self, grid, pose: np.ndarray, scan, now: float, low_pts: np.ndarray | None = None,
             suspects: np.ndarray | None = None, confirmed: np.ndarray | None = None, rear: np.ndarray | None = None) -> Command:
        """rear: 후방 깊이 카메라 점 (MappingSession.take_rear). suspects/confirmed: 생존자 의심·확정 위치 (Locator.suspects, 정답 아님). 없으면 경계 탐색만."""
        if self.home is None:
            self.home, self._t_start = pose[:2].copy(), now
        if self._last_xy is not None:
            self._odo += float(np.hypot(*(pose[:2] - self._last_xy)))
        self._last_xy = pose[:2].copy()
        if self.rth and self.mode == "explore":
            why = self._rth_trigger(grid, pose, now, confirmed)
            if why:
                self._start_return(now, why)
        if self.finished and self.check is None and self.mode != "home":
            self._start_check(pose, now, suspects)     # 탐색이 끝나도 확인할 의심 위치가 남았으면 확인
        if self.finished and self.check is None:
            self.last_cmd = Command(0.0, 0.0, done=True)
            self.send({"type": "cmd_vel", "lin": 0.0, "ang": 0.0})
            return self.last_cmd

        tracks = []
        if self.tracker is not None:
            self.tracker.update(scan, pose, grid, now, rear)
            tracks = self.tracker.moving()
        bumps = np.array(self.planner.bumps) if self.planner.bumps else None
        # 깊이 카메라로 본 낮은 장애물: 전역 계획(비용 지도)과 DWA(차체 충돌 검사) 둘 다에 장애물로 준다
        self.planner.low = low_pts
        if low_pts is not None and len(low_pts):
            bumps = low_pts if bumps is None else np.concatenate([bumps, low_pts])
        self._wedge_marks = [(p, t) for p, t in self._wedge_marks if now - t < self.wedge_mark_sec]
        if self._wedge_marks:
            marks = np.array([p for p, _ in self._wedge_marks])
            bumps = marks if bumps is None else np.concatenate([bumps, marks])
        self._guard_ctx = (pose, scan, bumps, tracks, now)

        # 탈출 동작 실행 중: 매 스텝 차체가 더 파고들지 않는지 확인하며 계획한 명령을 그대로
        if self._maneuver:
            while self._maneuver and now >= self._maneuver[0][2]:
                self._maneuver.pop(0)
            if self._maneuver:
                v, w, _ = self._maneuver[0]
                safe = getattr(self.follower, "safe", None)
                if safe is None or safe(pose, scan, bumps, v, w):
                    self._wedge, self._progress = (None, now), (None, now)
                    self._stall = (pose[:2].copy(), now)
                    return self._send(Command(v, w))
                self.stats["maneuver_abort"] += 1
                log.info("탈출 동작 중단: 앞으로 차체가 더 파고듦")
                self._maneuver = []
        # 같은 자리에 오래 머묾 → 탈출 동작 탐색 (바라보기·움직이는 물체 기다림·탈출 후진 중은 제외)
        sp_, st_ = self._spot
        if sp_ is None or np.hypot(*(pose[:2] - sp_)) > self.spot_r:
            self._spot = (pose[:2].copy(), now)
        elif (self.escape_plan and now - st_ > self.spot_sec and self._t_dyn is None and now >= self._escape_until
              and not (self.check is not None and self.check["phase"] == "look") and hasattr(self.follower, "plan_escape")):
            self._spot = (pose[:2].copy(), now)
            self._maneuver_spots = [(q, t) for q, t in self._maneuver_spots if now - t < self.maneuver_repeat_sec]
            if sum(np.hypot(*(q - pose[:2])) < self.maneuver_repeat_r for q, _ in self._maneuver_spots) >= self.maneuver_repeat:
                # 같은 자리에서 이미 했는데 못 빠져나옴: 계획에 안 보이는 장애물(라이다 높이 아래 잔해 등)일 수 있어 반복하지 않음
                # (2026-12-06 sim2d low-lidar seed 4: 제한 없이 25번 반복, 끼임 11 → 103, 탐색률 96 → 76%)
                self.stats["maneuver_none"] += 1
                hd = None
            else:
                hd = self.follower.target_heading(pose)
            seq = self.follower.plan_escape(pose, scan, bumps, hd) if hd is not None else None
            if seq:
                self.stats["maneuvers"] += 1
                self._maneuver_spots.append((pose[:2].copy(), now))
                t = now
                self._maneuver = []
                for v, w, T in seq:
                    t += T
                    self._maneuver.append((v, w, t))
                log.info("탈출 동작: %.0f초 넘게 같은 자리 → %s", self.spot_sec,
                         " → ".join(f"({v:+.1f} m/s, {w:+.1f} rad/s, {T:.1f}초)" for v, w, T in seq))
                v, w, _ = self._maneuver[0]
                return self._send(Command(v, w))
            self.stats["maneuver_none"] += 1
            log.info("탈출 동작 없음: 경로 방향으로 돌아설 동작을 못 찾음")

        # 막힘(라이다에 안 보이는 장애물) 감지
        p0, t0 = self._progress
        if self.last_cmd.lin > 0.2:
            if p0 is None:
                self._progress = (pose[:2].copy(), now)
            elif np.hypot(*(pose[:2] - p0)) > 0.3:
                self._progress = (pose[:2].copy(), now)
            elif now - t0 > self.stuck_time:
                ahead = pose[:2] + 1.0 * np.array([math.cos(pose[2]), math.sin(pose[2])])
                self.planner.add_bump(ahead)
                self.stats["bumps"] += 1
                log.info("부딪힘: 전진 명령 %.0f초 동안 제자리 → (%.1f, %.1f)를 장애물로 표시", now - t0, *ahead)
                self._fail_goal(now, "부딪힘")
                self._progress = (None, now)
        else:
            self._progress = (None, now)

        # 진척 감시 (움직이는 물체 기다리는 중은 제외)
        # 고정 구간: stall_time초마다 구간 시작 위치에서 순이동이 stall_dist 미만이면 진척 없음
        # (앞뒤로 왔다 갔다 하면 순이동이 작음 — 기준점을 움직일 때마다 새로 잡으면 못 잡음: 2026-12-03 Unity 82초 맴돎)
        # (움직이는 물체를 기다리는 중이어도 셈: 멈춘 물체가 깜빡여 '움직임'으로 잡히면 끝없이 기다릴 수 있음)
        sp, st = self._stall
        if sp is None or self.plan is None:
            self._stall = (pose[:2].copy(), now)
        elif now - st > self.stall_time:
            if np.hypot(*(pose[:2] - sp)) < self.stall_dist:
                self.stats["stalls"] += 1
                log.info("진척 없음: %.0f초 동안 순이동 %.1f m 미만 → 목표 포기, 빠져나옴", now - st, self.stall_dist)
                self._fail_goal(now, "진척 없음")
                self._escape_until = now + self.escape_time
            self._stall = (pose[:2].copy(), now)
        # 끼임: 회전 명령을 내리는데 wedge_time초 동안 방향이 5°도 안 바뀌고 제자리 → 바로 뒤로 빠짐
        wp, wt = self._wedge
        if abs(self.last_cmd.ang) > 0.15 and abs(self.last_cmd.lin) < 0.05 and now >= self._escape_until:
            if wp is None:
                self._wedge = (pose.copy(), now)
            elif now - wt > self.wedge_time:
                # wedge_time초 동안 순 회전량·이동량으로 판단 (좌우로 떨기만 하면 순 회전이 작음)
                if abs(math.remainder(pose[2] - wp[2], 2 * math.pi)) < math.radians(10) and np.hypot(*(pose[:2] - wp[:2])) < 0.2:
                    self.stats["wedged"] += 1
                    log.info("끼임: %.0f초 동안 회전 명령에도 방향이 거의 안 바뀜 → 뒤로 빠짐", now - wt)
                    self._escape_until = now + self.escape_time
                    self._on_wedge(pose, now)
                self._wedge = (None, now)
        else:
            self._wedge = (None, now)
        if self.mode == "home":                  # 이 스텝 감시 중(_fail_goal)에 출발점 근처 막힘으로 도착 처리됨
            return self._send(Command(0.0, 0.0, done=True))
        if now < self._escape_until:
            esc = getattr(self.follower, "escape_cmd", None)       # DWA: 뒤·앞 여유를 라이다로 확인
            return self._send(esc(pose, scan, bumps) if esc else Command(-0.3, 0.0))

        if self.check is None and (self.mode == "explore" or (self.mode == "return" and self.rth_reason == "explored")) and self._time_for_check(grid, pose, now):
            self._start_check(pose, now, suspects)     # 복귀 중엔 탐색이 끝나서 돌아오는 경우만 남은 의심 위치 확인
        if self.check is not None:
            return self._check_step(grid, pose, scan, now, tracks, bumps, suspects, confirmed)
        if self.mode == "return":
            return self._return_step(grid, pose, scan, now, tracks, bumps)
        if self.mode == "park":
            return self._park_step(grid, pose, scan, now, tracks, bumps)

        need = (self.plan is None or self.plan.goal is None or now - self._t_plan > self.replan_every)
        if self.plan is not None and self.plan.goal is not None and now - self._t_goal > self.goal_timeout:
            self._fail_goal(now, f"{self.goal_timeout:.0f}초 안에 도착 못 함")
            need = True
        if need:
            self._replan(grid, pose, now, "주기" if self.plan is not None else "처음")

        cmd = self.follower.step(pose, scan, tracks, bumps)
        if cmd.done and self.plan is not None and self.plan.goal is not None:
            self.stats["reached"] += 1
            # 도착한 목표는 한동안 다시 고르지 않음: 와서도 경계가 남아 있으면 볼 수 없는 곳 (같은 목표 무한 반복 방지)
            self.planner.add_blacklist(self.plan.goal.xy, now, failed=False)
            self.plan = None
            self._replan(grid, pose, now, "도착")
            cmd = self.follower.step(pose, scan, tracks, bumps)
        if cmd.blocked and cmd.dynamic:
            # 움직이는 물체 때문: 기다림 (다시 계획하면 지나가는 사람 자국 때문에 엉뚱한 목표로 갈 수 있음)
            if self._t_dyn is None:
                self._t_dyn = now
                self.stats["dyn_waits"] += 1
            self._t_block = None
            if now - self._t_dyn > self.dyn_wait:
                self._t_dyn = None
                self._replan(grid, pose, now, "움직이는 물체로 오래 막힘")
        elif cmd.blocked:
            self._t_dyn = None
            if self._t_block is None:
                self._t_block = now
            elif now - self._t_block > self.block_replan:
                self._t_block = None
                self._blocked_replans += 1
                self.stats["blocked_replans"] += 1
                if self._blocked_replans >= 3:          # 다시 계획해도 같은 곳에서 막힘 → 이 목표 포기
                    self._blocked_replans = 0
                    self._fail_goal(now, "앞이 계속 막힘")
                self._replan(grid, pose, now, "앞이 막힘")
        else:
            self._t_block = None
            self._t_dyn = None

        return self._send(cmd)
