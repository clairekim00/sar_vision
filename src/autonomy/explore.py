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
    - 깊이 카메라(depth.py)가 있으면 낮은 장애물 칸(low_pts)을 부딪힌 곳(bumps)처럼 플래너·DWA에 장애물로 준다 (부딪히기 전에 피함)
    - 갈 경계가 계속 없으면 탐색 완료 → 정지하고 제어 반납
정답 위치·지도는 쓰지 않는다.
"""

from __future__ import annotations

import logging
import math
from typing import Callable

import numpy as np

from .control import Command, PathFollower
from .dwa import DWAFollower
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
        self.stall_time, self.stall_dist, self.escape_time = stall_time, stall_dist, escape_time
        self._stall = (None, 0.0)
        self._escape_until = -1.0
        self._t_clear = -1e9
        self._wedge = (None, 0.0)
        self.wedge_time = 3.0                    # 블랙리스트를 마지막으로 비운 시각 (300초에 한 번만)
        self._t_dyn = None
        self.replan_every, self.goal_timeout = replan_every, goal_timeout
        self.stuck_time, self.block_replan = stuck_time, block_replan
        self.plan: Plan | None = None
        self.finished = False
        self.last_cmd = Command(0.0, 0.0)
        self._t_plan = -1e9
        self._t_goal = 0.0
        self._t_block = None
        self._blocked_replans = 0
        self._no_goal = 0
        self._progress = (None, 0.0)            # (위치, 시각): 전진 명령 중 진척 확인
        self.stats = {"plans": 0, "goals": 0, "reached": 0, "blacklisted": 0, "bumps": 0, "blocked_replans": 0,
                      "dyn_waits": 0, "stalls": 0, "wedged": 0}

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
            if self._no_goal >= 3 and not self.finished:
                self.finished = True
                log.info("경계 탐색 완료: %s (계획 %d번, 목표 %d개 중 도착 %d, 블랙리스트 %d, 부딪힘 %d)", plan.reason,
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

    def _fail_goal(self, now: float, why: str) -> None:
        if self.plan is not None and self.plan.goal is not None:
            self.planner.add_blacklist(self.plan.goal.xy, now)
            self.stats["blacklisted"] += 1
            log.info("경계 목표 포기 (%s): (%.1f, %.1f)", why, *self.plan.goal.xy)
        self.plan = None
        self.follower.set_path([])

    def step(self, grid, pose: np.ndarray, scan, now: float, low_pts: np.ndarray | None = None) -> Command:
        if self.finished:
            self.last_cmd = Command(0.0, 0.0, done=True)
            self.send({"type": "cmd_vel", "lin": 0.0, "ang": 0.0})
            return self.last_cmd

        tracks = []
        if self.tracker is not None:
            self.tracker.update(scan, pose, grid, now)
            tracks = self.tracker.moving()
        bumps = np.array(self.planner.bumps) if self.planner.bumps else None
        # 깊이 카메라로 본 낮은 장애물: 전역 계획(비용 지도)과 DWA(차체 충돌 검사) 둘 다에 장애물로 준다
        self.planner.low = low_pts
        if low_pts is not None and len(low_pts):
            bumps = low_pts if bumps is None else np.concatenate([bumps, low_pts])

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
                self._wedge = (None, now)
        else:
            self._wedge = (None, now)
        if now < self._escape_until:
            esc = getattr(self.follower, "escape_cmd", None)       # DWA: 뒤·앞 여유를 라이다로 확인
            self.last_cmd = esc(pose, scan, bumps) if esc else Command(-0.3, 0.0)
            self.send({"type": "cmd_vel", "lin": round(self.last_cmd.lin, 3), "ang": round(self.last_cmd.ang, 3)})
            return self.last_cmd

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
            self.planner.add_blacklist(self.plan.goal.xy, now)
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

        self.last_cmd = cmd
        self.send({"type": "cmd_vel", "lin": round(cmd.lin, 3), "ang": round(cmd.ang, 3)})
        return cmd
