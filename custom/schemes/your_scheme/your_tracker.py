# custom/schemes/your_scheme/your_tracker.py
"""我的跟踪器：选板 + EKF 前推 + 弹道 + 火控（M2：匀速目标）。

数据流：
    obs.rel_pos（G 系当前观测）
        → EKF 预测/更新，得到 [位置, 速度]
        → 按 total_delay 前推，得到"子弹到达时目标在哪"
        → 弹道解算（重力+阻力）→ yaw / pitch
        → ShotSolution（驱动云台）+ Prediction（喂渲染）
"""
from __future__ import annotations

import math
from typing import List

import numpy as np

from config import cfg
from core.algorithms.filters.extended_kalman import ExtendedKalmanFilter
from core.algorithms.math.transform import rpy_to_R
from core.bus import public_bus
from core.bus.dataflow import Prediction, ShotSolution
from core.bus.messages import PublicMessages
from core.bus.public_bus import debug_plot, debug_text
from core.entities.property.entity_types import EntityType, TargetType
from core.interfaces.tracker import Tracker, register_tracker
from custom.components.traj_solvers.tjurm_traj_solver import TjurmTrajSolver

# ---- EKF 参数（L5 要讲为什么是这几个数）----
ACCEL_NOISE = 25.0      # 目标加速度噪声方差 (m/s²)²：越大越信测量
R_POS = 4e-4            # 观测噪声方差 (m)²：PnP 很准，2 cm
GATE = 1.5              # 观测跳变超过这个距离，认为换目标/异常，重初始化
FIRE_DELAY = float(cfg.sim.bullet.fire_delay)   # 扣扳机到出膛的系统延迟


@register_tracker("yours")
class YourTracker(Tracker):
    description = "我的方案：选板 + EKF 前推 + 弹道（M2）"

    def __init__(self):
        self.frame = str(cfg.sim.frame).upper()
        self.traj = TjurmTrajSolver(frame=self.frame)
        self.ekf = None
        self.last_t = None
        self.last_armor = None
        self._was_tracking = False
        self._last_type = TargetType.ROBOT
        self._track_start_t = None
        self._dbg_t = -1.0
        # 前馈：瞄点角速度（rad/s），给云台 PID 提前量
        self._last_cmd_t = None
        self._last_cmd_yaw = None
        self._last_cmd_pitch = None
        self._yaw_rate = 0.0
        self._pitch_rate = 0.0
#复位
    def reset(self):
        self.traj.reset()
        self.ekf = None
        self.last_t = None
        self.last_armor = None
        self._was_tracking = False
        self._last_type = TargetType.ROBOT
        self._track_start_t = None
        self._dbg_t = -1.0
        self._last_cmd_t = None
        self._last_cmd_yaw = None
        self._last_cmd_pitch = None
        self._yaw_rate = 0.0
        self._pitch_rate = 0.0

    # ---------------------------------------------------------- EKF
    def _new_filter(self, pos):
        """第一次看到目标（或跳变过大）时初始化：位置已知，速度未知。"""
        self.ekf = ExtendedKalmanFilter(
            x0=np.concatenate([np.asarray(pos, float), np.zeros(3)]),
            P0=np.diag([0.2 ** 2] * 3 + [3.0 ** 2] * 3),
        )
        self._yaw_rate = 0.0
        self._pitch_rate = 0.0

    @staticmethod
    def _transition(dt):
        """匀速模型的状态转移矩阵 F(dt)：p' = p + v·dt，v' = v。

        EKF 的 predict 和瞄点前推共用这一个 F，避免两处模型各写一份、日后漂开。
        """
        F = np.eye(6)
        F[:3, 3:] = np.eye(3) * dt
        return F

    def _predict(self, dt):
        """用 F(dt) 把状态推进一步，并传播协方差 P。"""
        F = self._transition(dt)
        q = ACCEL_NOISE
        Q = np.zeros((6, 6))
        Q[:3, :3] = np.eye(3) * (q * dt ** 4 / 4.0)
        Q[:3, 3:] = np.eye(3) * (q * dt ** 3 / 2.0)
        Q[3:, :3] = np.eye(3) * (q * dt ** 3 / 2.0)
        Q[3:, 3:] = np.eye(3) * (q * dt ** 2)
        self.ekf.predict(F=F, Q=Q)

    def _extrapolate(self, dt):
        """把当前后验 x 外推到 t+dt（不修改滤波器）：aim = F(dt)·x。"""
        return self._transition(dt) @ self.ekf.x

    def _update(self, z):
        """测量只有位置：H 把速度那三维遮掉。"""
        H = np.zeros((3, 6))
        H[:, :3] = np.eye(3)
        R = np.eye(3) * R_POS
        self.ekf.update(np.asarray(z, float), H=H, R=R)

    # ---------------------------------------------------------- 选板
    def _plate_score(self, armor, gimbal_pos, muzzle_pos):
        """朝向分 = 板外法线 · (板 → 枪口) 的余弦。>0 表示板正面朝向自车。"""
        if self.frame == "W":
            plate_w = np.asarray(armor.rel_pos, float)
        else:
            plate_w = np.asarray(armor.rel_pos, float) + gimbal_pos
        normal = rpy_to_R(np.asarray(armor.rel_rpy, float))[:, 0]
        to_muzzle = muzzle_pos - plate_w
        dist = float(np.linalg.norm(to_muzzle))
        facing = float(normal @ to_muzzle) / max(dist, 1e-9)
        return facing, dist

    def _select(self, obs, self_state):
        """优先打正对枪口的板；同朝向再比距离、画面中心。"""
        gimbal_pos = np.asarray(self_state.gimbal.pos, float)
        muzzle_pos = np.asarray(self_state.muzzle.pos, float)
        best, best_score, best_facing = None, -1e9, -1.0
        for a in obs.obs_armors:
            facing, dist = self._plate_score(a, gimbal_pos, muzzle_pos)
            score = facing - 0.02 * dist
            if a.image_points_2d is not None:
                u, v = np.asarray(a.image_points_2d, float).mean(axis=0)
                score -= 0.2 * min(math.hypot(u, v) / 640.0, 1.0)
            if score > best_score:
                best, best_score, best_facing = a, score, facing
        if best is None:
            return obs.obs_armors[0], -1.0
        return best, best_facing

    @staticmethod
    def _target_type(entity_type):
        if entity_type == EntityType.Outpost:
            return TargetType.OUTPOST
        if entity_type == EntityType.Rune:
            return TargetType.RUNE
        return TargetType.ROBOT

    # ---------------------------------------------------------- 主入口step
    def step(self, obs, self_state) -> List[Prediction]:
        if obs is None or not obs.obs_armors:
            if self._was_tracking:
                self._was_tracking = False
                self.ekf = None
                self._track_start_t = None
                self._yaw_rate = 0.0
                self._pitch_rate = 0.0
                return [Prediction(
                    target_type=self._last_type,
                    center=np.zeros(3), armors=[],
                    timestamp=float(obs.timestamp) if obs is not None else 0.0,
                    is_tracking=False,#无目标则停止渲染
                )]
            return []

        armor, facing = self._select(obs, self_state)
        self.last_armor = armor
        self._last_type = self._target_type(armor.entity_type)
        self._was_tracking = True

        z = np.asarray(armor.rel_pos, float)
        t = float(obs.timestamp)
        if self._track_start_t is None:
            self._track_start_t = t

        # 1) EKF：只有"新的一帧观测"才预测+更新（同一帧重复 tick 不能重复积分）
        if self.ekf is None:
            self._new_filter(z)
            self.last_t = t
        elif t > self.last_t + 1e-9:
            dt = t - self.last_t
            self.last_t = t
            if dt > 0.2:                 # 长时间断帧：重新初始化，别信旧速度
                self._new_filter(z)
            else:
                self._predict(dt)
                if float(np.linalg.norm(z - self.ekf.x[:3])) > GATE:
                    self._new_filter(z)  # 换目标/跳变
                else:
                    self._update(z)
#取状态
        pos = self.ekf.x[:3].copy()
        vel = self.ekf.x[3:].copy()

        # 2) 前推 + 弹道解算：aim 用 EKF 的状态转移 F(Δ)·x 算，和滤波器同源
        fly = 0.10
        aim = None
        yaw = pitch_up = None
        for _ in range(4):
            aim = self._extrapolate(fly + FIRE_DELAY)[:3]
            sol = self.traj.solve_aim(aim, self_state)
            if sol is None:
                return []
            yaw, pitch_up, fly_new = sol
            if abs(float(fly_new) - fly) < 1e-4:
                fly = float(fly_new)
                break
            fly = float(fly_new)
        # 循环结束时 aim 与 yaw/pitch 是同一轮 solve 的；不再改 aim，避免瞄点和角度对不上

        # 前馈：瞄点角速度。没有它，外环 ki=0 的云台追匀速瞄点会有 ω/kp 的稳态滞后
        if self._last_cmd_t is not None and t > self._last_cmd_t + 1e-6:
            dt_cmd = t - self._last_cmd_t
            dyaw = math.atan2(math.sin(float(yaw) - self._last_cmd_yaw),
                              math.cos(float(yaw) - self._last_cmd_yaw))
            dpitch = float(pitch_up) - self._last_cmd_pitch
            yr = max(-8.0, min(8.0, dyaw / dt_cmd))
            pr = max(-8.0, min(8.0, dpitch / dt_cmd))
            self._yaw_rate = 0.5 * self._yaw_rate + 0.5 * yr
            self._pitch_rate = 0.5 * self._pitch_rate + 0.5 * pr
        self._last_cmd_t = t
        self._last_cmd_yaw = float(yaw)
        self._last_cmd_pitch = float(pitch_up)

        # 曲线面板：obs = 当前观测角，pred = 预测瞄点角（单位 rad，面板自己转度）
        if self.frame == "W":
            d_obs = z - np.asarray(self_state.muzzle.pos, float)
        else:
            muzzle_g = (np.asarray(self_state.muzzle.pos, float)
                        - np.asarray(self_state.gimbal.pos, float))
            d_obs = z - muzzle_g
        obs_yaw = math.atan2(float(d_obs[1]), float(d_obs[0]))
        obs_pitch = math.atan2(float(d_obs[2]),
                               math.hypot(float(d_obs[0]), float(d_obs[1])))
        debug_plot(obs_yaw=obs_yaw, obs_pitch=obs_pitch,
                   pred_yaw=float(yaw), pred_pitch=float(pitch_up))

        # 信息面板 DEBUG 区（1 Hz 限流：deque 只留最近 10 条，别刷屏）
        if float(t) - self._dbg_t > 1.0:
            self._dbg_t = float(t)
            lead_cm = float(np.linalg.norm(aim - pos)) * 100.0
            debug_text(
                f"v={float(np.linalg.norm(vel)):.2f}m/s "
                f"w={self._yaw_rate:+.2f}rad/s "
                f"lead={lead_cm:.1f}cm fly={float(fly) * 1000:.0f}ms",
                color=(255, 255, 0))

        # 3) Prediction：armors[0] 必须是"未来时刻"的位置
        pred = Prediction(
            target_type=self._last_type,
            center=aim.copy(),
            armors=[aim.copy()],
            timestamp=obs.timestamp,
            is_tracking=True,
        )

        # 4) ShotSolution：唯一能驱动云台的东西
        fire = bool(facing > 0.5 and (t - self._track_start_t) > 0.2)
        public_bus().publish(PublicMessages.CONTROL, ShotSolution(
            yaw=float(yaw),
            pitch=float(pitch_up),
            yaw_rate=self._yaw_rate,
            pitch_rate=self._pitch_rate,
            fire=fire,
            fire_mode="auto",
            timestamp=obs.timestamp,
        ))
        return [pred]
