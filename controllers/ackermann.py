# -*- coding: utf-8 -*-
"""底层运动指令转换：阿克曼前轮转向角 + 六轮目标转速。

输入为高层控制器给出的 (v, omega)，输出为
    steering_angles = [delta_FL, delta_FR]   (rad)
    wheel_speeds    = [FL, FR, ML, MR, RL, RR]  (rad/s)
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

if __package__:
    from .kinematics import VehicleParams, wrap_to_pi
else:
    from kinematics import VehicleParams, wrap_to_pi

EPS_V = 1e-6


@dataclass
class Command:
    """一条完整的底层执行指令。"""
    wheel_speeds: np.ndarray          # rad/s, 顺序 FL FR ML MR RL RR
    steering_angles: np.ndarray       # rad, 顺序 FL FR
    v: float = 0.0                    # 实际下发的等效前进速度 m/s
    omega: float = 0.0                # 实际下发的等效偏航角速度 rad/s
    limited: bool = False             # 是否发生过限幅
    reason: str = ""                  # 限幅原因


class AckermannConverter:
    """阿克曼转向几何 + 六轮速度分配。"""

    def __init__(self, params: VehicleParams | None = None):
        self.p = params or VehicleParams()
        self._delta_prev = np.zeros(2)
        self._v_prev = 0.0

    # ------------------------------------------------------------------
    # 1. 前轮转向角
    # ------------------------------------------------------------------
    def steering_angles(self, v: float, omega: float) -> np.ndarray:
        """由 (v, omega) 计算左右前轮目标转向角。

        采用任务书公式：
            delta_FL = atan2(L*omega, v - B/2*omega)
            delta_FR = atan2(L*omega, v + B/2*omega)
        低速/零速时用曲率 kappa = omega / v 的退化形式，避免除零。
        """
        L, b = self.p.wheelbase, self.p.half_track
        if abs(v) < EPS_V:
            # 停车：无法由速度定义曲率，保持上一周期转角
            if abs(omega) < EPS_V:
                return self._delta_prev.copy()
            # 极端工况：用符号给出最小可行速度对应的转角，仅作为安全占位
            v_eff = math.copysign(1e-3, omega * L)
            return self.steering_angles(v_eff, omega)
        d_fl = math.atan2(L * omega, v - b * omega)
        d_fr = math.atan2(L * omega, v + b * omega)
        return np.array([d_fl, d_fr])

    def steering_from_curvature(self, curvature: float) -> np.ndarray:
        """由纯几何曲率直接给出两前轮转角（等价于 v=1, omega=kappa）。"""
        return self.steering_angles(1.0, curvature)

    # ------------------------------------------------------------------
    # 2. 六轮目标转速
    # ------------------------------------------------------------------
    def wheel_speeds(self, v: float, omega: float,
                     steering: np.ndarray | None = None) -> np.ndarray:
        """由 (v, omega) 与两前轮转角计算六轮目标转速。

            Omega_i = ((v - omega*y_i)*cos(d_i) + omega*x_i*sin(d_i)) / r
        中间与后部四个车轮 d_i = 0。
        """
        if steering is None:
            steering = self.steering_angles(v, omega)
        pos = self.p.wheel_positions
        delta = {"front_left": steering[0], "front_right": steering[1]}
        out = np.zeros(6)
        for k, name in enumerate(self.p.wheel_order):
            x_i, y_i = pos[name]
            d_i = delta.get(name, 0.0)
            vx = v - omega * y_i
            vy = omega * x_i
            out[k] = (vx * math.cos(d_i) + vy * math.sin(d_i)) / self.p.wheel_radius
        return out

    # ------------------------------------------------------------------
    # 3. 限幅与安全检查
    # ------------------------------------------------------------------
    def max_speed_for_curvature(self, curvature: float) -> float:
        """在给定曲率下，受最大轮速与最大偏航角速度约束的可用速度。"""
        k = abs(curvature)
        lim = self.p.max_speed
        if k > 1e-9:
            lim = min(lim, self.p.max_yaw_rate / k)
        # 轮速约束：外前轮线速度最大 (v + |omega|*B/2)/cos(delta)
        delta = self.steering_from_curvature(curvature)
        cos_d = max(math.cos(float(np.max(np.abs(delta)))), 0.2)
        lim = min(lim, self.p.max_wheel_speed * self.p.wheel_radius * cos_d
                       / (1.0 + k * self.p.half_track))
        return max(lim, 0.0)

    def limit_curvature(self, curvature: float) -> float:
        kmax = self.p.max_curvature
        return float(np.clip(curvature, -kmax, kmax))

    def convert(self, v: float, omega: float, *,
                rate_limit: bool = True, dt: float = 0.1) -> Command:
        """完整转换流程：曲率约束 -> 速度缩放 -> 轮速/转角限幅 -> 转角速率限幅。"""
        reasons = []
        v = float(v)
        omega = float(omega)

        # (a) 输入合法性：非有限值直接停车
        if not np.isfinite(v) or not np.isfinite(omega):
            return Command(np.zeros(6), self._delta_prev.copy(),
                           0.0, 0.0, True, "非有限控制输入，按停车处理")

        # (b) 运动方向与比例关系
        if abs(v) < EPS_V:
            # 速度为零：禁止原地转向，直接停车并保持转角
            cmd = Command(np.zeros(6), self._delta_prev.copy(),
                          0.0, 0.0, abs(omega) > EPS_V, "零速，禁止原地转向")
            self._v_prev = 0.0
            return cmd

        # (c) 曲率约束：|omega| <= v * kappa_max
        kappa = omega / v
        kappa_lim = self.limit_curvature(kappa)
        if abs(kappa_lim - kappa) > 1e-9:
            omega = kappa_lim * v
            reasons.append("曲率超限，已限制到 kappa_max")

        # (d) 速度约束
        v_lim = self.max_speed_for_curvature(omega / v if abs(v) > EPS_V else 0.0)
        if abs(v) > v_lim:
            v = math.copysign(v_lim, v)
            reasons.append("超出速度/轮速上限，整体降速")

        # (e) 前轮转角计算与限幅
        delta = self.steering_angles(v, omega)
        delta_clip = np.clip(delta, -self.p.max_steer, self.p.max_steer)
        if not np.allclose(delta_clip, delta):
            reasons.append("前轮转角超限")
            delta = delta_clip

        # (f) 转角变化率限制
        if rate_limit:
            d_max = self.p.max_steer_rate * dt
            delta_step = delta - self._delta_prev
            if np.max(np.abs(delta_step)) > d_max:
                delta = self._delta_prev + np.clip(delta_step, -d_max, d_max)
                reasons.append("转角速率限制")

        # (g) 轮速计算与限幅
        speeds = self.wheel_speeds(v, omega, delta)
        s_max = self.p.max_wheel_speed
        if np.max(np.abs(speeds)) > s_max:
            scale = s_max / np.max(np.abs(speeds))
            speeds *= scale
            v *= scale
            omega *= scale
            delta = self.steering_angles(v, omega)
            speeds = self.wheel_speeds(v, omega, delta)
            reasons.append("轮速超限，保持曲率等比缩放")

        self._delta_prev = delta.copy()
        self._v_prev = v
        return Command(speeds, delta, v, omega, bool(reasons), "；".join(reasons))

    # ------------------------------------------------------------------
    # 4. 逆解：由轮速与转角反算 (v, omega)，用于仿真器自检
    # ------------------------------------------------------------------
    def inverse(self, speeds: np.ndarray, steering: np.ndarray) -> tuple:
        """最小二乘反解 (v, omega)。"""
        pos = self.p.wheel_positions
        delta = {"front_left": steering[0], "front_right": steering[1]}
        A, bvec = [], []
        for k, name in enumerate(self.p.wheel_order):
            x_i, y_i = pos[name]
            d_i = delta.get(name, 0.0)
            # Omega*r = (v - omega*y)*cos(d) + omega*x*sin(d)
            A.append([math.cos(d_i), -y_i * math.cos(d_i) + x_i * math.sin(d_i)])
            bvec.append(speeds[k] * self.p.wheel_radius)
        sol, *_ = np.linalg.lstsq(np.array(A), np.array(bvec), rcond=None)
        return float(sol[0]), float(sol[1])
