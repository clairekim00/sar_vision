"""경계 탐색 운전자: 스캔마다 (스캔 정합 위치, 스캔 정합 지도)로 목표를 정하고 속도 명령을 낸다.

상태:
    - 목표가 없거나 도착했거나 replan_every초가 지나면 다시 계획 (지도가 계속 바뀌므로)
    - 앞이 막혀 block_replan초 넘게 서 있으면 다시 계획
    - 전진 명령 중인데 stuck_time초 동안 0.3 m도 못 가면: 라이다에 안 보이는 장애물(낮은 잔해 등)에
      부딪힌 것 → 앞 1 m를 '부딪힌 곳'으로 지도에 표시하고 그 목표는 블랙리스트
    - 목표에 goal_timeout초 안에 못 가면 블랙리스트
    - 갈 경계가 계속 없으면 탐색 완료 → 정지하고 제어 반납
정답 위치·지도는 쓰지 않는다.
"""

from __future__ import annotations

import logging
import math
from typing import Callable

import numpy as np

from .control import Command, PathFollower
from .planner import FrontierPlanner, Plan

log = logging.getLogger("sar_vision.autonomy")


class Explorer:
    def __init__(self, send: Callable[[dict], bool], planner: FrontierPlanner | None = None,
                 follower: PathFollower | None = None, replan_every: float = 3.0, goal_timeout: float = 60.0,
                 stuck_time: float = 5.0, block_replan: float = 2.0):
        self.send = send
        self.planner = planner or FrontierPlanner()
        self.follower = follower or PathFollower()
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
        self.stats = {"plans": 0, "goals": 0, "reached": 0, "blacklisted": 0, "bumps": 0}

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

    def step(self, grid, pose: np.ndarray, scan, now: float) -> Command:
        if self.finished:
            self.last_cmd = Command(0.0, 0.0, done=True)
            self.send({"type": "cmd_vel", "lin": 0.0, "ang": 0.0})
            return self.last_cmd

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

        need = (self.plan is None or self.plan.goal is None or now - self._t_plan > self.replan_every)
        if self.plan is not None and self.plan.goal is not None and now - self._t_goal > self.goal_timeout:
            self._fail_goal(now, f"{self.goal_timeout:.0f}초 안에 도착 못 함")
            need = True
        if need:
            self._replan(grid, pose, now, "주기" if self.plan is not None else "처음")

        cmd = self.follower.step(pose, scan)
        if cmd.done and self.plan is not None and self.plan.goal is not None:
            self.stats["reached"] += 1
            # 도착한 목표는 한동안 다시 고르지 않음: 와서도 경계가 남아 있으면 볼 수 없는 곳 (같은 목표 무한 반복 방지)
            self.planner.add_blacklist(self.plan.goal.xy, now)
            self.plan = None
            self._replan(grid, pose, now, "도착")
            cmd = self.follower.step(pose, scan)
        if cmd.blocked:
            if self._t_block is None:
                self._t_block = now
            elif now - self._t_block > self.block_replan:
                self._t_block = None
                self._blocked_replans += 1
                if self._blocked_replans >= 3:          # 다시 계획해도 같은 곳에서 막힘 → 이 목표 포기
                    self._blocked_replans = 0
                    self._fail_goal(now, "앞이 계속 막힘")
                self._replan(grid, pose, now, "앞이 막힘")
        else:
            self._t_block = None

        self.last_cmd = cmd
        self.send({"type": "cmd_vel", "lin": round(cmd.lin, 3), "ang": round(cmd.ang, 3)})
        return cmd
