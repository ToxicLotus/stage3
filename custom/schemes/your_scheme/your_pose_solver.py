# custom/schemes/your_scheme/your_pose_solver.py
"""你的位姿解算：一帧检测进，一帧观测出。

契约（core/interfaces/pose_solver.py）：
    输入     DetectionFrame + SelfState
    输出     Observation，每块看到的板一条 ArmorObservation

坐标系链（docs/coordinate_systems.md）：
    pixel --(ippe)--> C'（绝对相机系，原点在相机光心，方向与 world 一致）
    C'    --(平移)--> G（云台系，原点在云台中心，方向与 world 一致）
    G     --(平移)--> W（世界系）
"""
from __future__ import annotations

import math

import numpy as np

from config import cfg
from core.algorithms.math.transform import abs_camera_to_gimbal, rpy_to_R
from core.bus.dataflow import ArmorObservation, Observation
from core.entities.property.entity_types import EntityType
from core.interfaces.pose_solver import PoseSolver, register_pose_solver
from custom.components.armor_solvers import get_solver

#注册
@register_pose_solver("yours")
class YourPoseSolver(PoseSolver):
    description = "我的方案：单板 PnP + C'→G 换系"
#初始化
    def __init__(self):
        self.solver = get_solver(cfg.sim.pnp_method)
        self.frame = str(cfg.sim.frame).upper()
        self._robot_tilt = math.radians(float(cfg.robot.armor_tilt))
        self._outpost_tilt = math.radians(float(cfg.outpost.armor_tilt))

    def _mount_pitch(self, entity_type) -> float:
        """板的安装俯仰（rad）：车 -15°，前哨 +15°。"""
        if entity_type == EntityType.Outpost:
            return self._outpost_tilt
        return self._robot_tilt
#每帧准备
    def solve(self, frame, self_state) -> Observation:
        t = float(frame.timestamp)
        obs = []

        K = np.asarray(self_state.camera.K, float)
        M = rpy_to_R(self_state.camera.rpy)          # 相机系 C1 -> 绝对相机系 C'
        cam_in_gimbal = (np.asarray(self_state.camera.pos, float)
                         - np.asarray(self_state.gimbal.pos, float))
#遍历+过滤
        for det in frame.detections:
            if det.entity_type == EntityType.Rune:
                continue                              # 能量机关是圆靶，不走单板 PnP
            if det.image_points_2d is None:
                continue                              # 没有四角点，跳过
#PnP
            pos_c, rpy_c = self.solver.estimate(
                camera_k=K,
                armor_size=det.armor_size,
                image_points_2d=det.image_points_2d,
                rot_camera_to_abs_camera=M,
                mount_pitch=self._mount_pitch(det.entity_type),
            )
            if pos_c is None:
                continue                              # 这块板解不出来，跳过

            # C' -> G：两系方向一致，只差平移
            pos_g, _ = abs_camera_to_gimbal(pos_c, M, camera_pos_gimbal=cam_in_gimbal)

            # 默认 frame="G"；只有显式配成 W 才再加云台世界坐标
            if self.frame == "W":
                pos_g = pos_g + np.asarray(self_state.gimbal.pos, float)
#打包
            obs.append(ArmorObservation(
                entity_type=det.entity_type,
                rel_pos=pos_g,
                rel_rpy=np.asarray(rpy_c, float),  # 绝对系下的板朝向，G/W 通用
                armor_size=det.armor_size,
                image_points_2d=det.image_points_2d,
                lit=bool(det.lit),
            ))

        return Observation(obs, t)
