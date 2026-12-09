# -*- coding: utf-8 -*-
"""独立二维车辆运动学仿真程序。

用途：在正式机械模型与定位模块完成之前，用纯运动学方式推进车辆位姿，
用于整条指令链（v, omega -> 阿克曼转角/六轮转速 -> 车辆位姿）的验证。

仿真采用 1 ms 积分步长、四阶龙格-库塔积分；控制指令按控制周期
（默认 0.1 s）零阶保持。执行器侧施加转角速率限制，模拟真实转向舵机。
"""
from __future__ import annotations

import math

import numpy as np

from ackermann import AckermannConverter, Command
from kinematics import UnicycleKinematics, VehicleParams, wrap_to_pi


class KinematicSimulator:
    def __init__(self, params: VehicleParams | None = None,
                 dt: float = 1e-3, state=(0.0, 0.0, 0.0)):
        self.p = params or VehicleParams()
        self.model = UnicycleKinematics(self.p)
        self.conv = AckermannConverter(self.p)
        self.dt = dt
        self.state = np.array(state, dtype=float)
        self.t = 0.0
        self.log = {k: [] for k in ("t", "x", "y", "yaw", "v", "omega",
                                    "d_fl", "d_fr", "s_fl", "s_rl")}

    # ------------------------------------------------------------------
    def reset(self, state=(0.0, 0.0, 0.0)):
        self.state = np.array(state, dtype=float)
        self.t = 0.0
        for k in self.log:
            self.log[k].clear()
        self.conv._delta_prev = self.conv.steering_angles(0.5, 0.0)

    def _record(self, v, omega, speeds, delta):
        self.log["t"].append(self.t)
        self.log["x"].append(self.state[0])
        self.log["y"].append(self.state[1])
        self.log["yaw"].append(self.state[2])
        self.log["v"].append(v)
        self.log["omega"].append(omega)
        self.log["d_fl"].append(delta[0])
        self.log["d_fr"].append(delta[1])
        self.log["s_fl"].append(speeds[0])
        self.log["s_rl"].append(speeds[4])

    # ------------------------------------------------------------------
    def step_velocity(self, v: float, omega: float, duration: float,
                      log: bool = True) -> None:
        """直接以 (v, omega) 作为输入推进（模型验证基准通道）。"""
        n = max(int(round(duration / self.dt)), 1)
        delta = self.conv.steering_angles(v, omega)
        speeds = self.conv.wheel_speeds(v, omega, delta)
        for _ in range(n):
            self.state = self.model.step_rk4(self.state, (v, omega), self.dt)
            self.state[2] = wrap_to_pi(self.state[2])
            self.t += self.dt
            if log:
                self._record(v, omega, speeds, delta)

    def step_wheel_command(self, cmd: Command, duration: float,
                           log: bool = True) -> None:
        """以六个车轮转速 + 两个前轮转角推进。

        先用最小二乘从轮速反解 (v, omega)，再按转角速率限制与轮速限幅
        后的实际指令积分，模拟执行器实际响应。
        """
        n = max(int(round(duration / self.dt)), 1)
        v_cmd, w_cmd = self.conv.inverse(cmd.wheel_speeds, cmd.steering_angles)
        d0 = self.conv._delta_prev.copy()
        target = cmd.steering_angles.copy()
        max_step = self.p.max_steer_rate * self.dt
        delta = d0.copy()
        for _ in range(n):
            delta = delta + np.clip(target - delta, -max_step, max_step)
            # 实际转角与轮速对应的等效速度：保持纵向轮速，修正航向
            v = v_cmd
            if abs(v) > 1e-9:
                omega = v * math.tan(float(np.mean(delta))) / self.p.wheelbase
            else:
                omega = 0.0
            self.state = self.model.step_rk4(self.state, (v, omega), self.dt)
            self.state[2] = wrap_to_pi(self.state[2])
            self.t += self.dt
            if log:
                self._record(v, omega, cmd.wheel_speeds, delta)
        self.conv._delta_prev = delta

    # ------------------------------------------------------------------
    def as_arrays(self) -> dict:
        return {k: np.array(v) for k, v in self.log.items()}


class ReferenceDriver:
    """测试用速度/角速度发生器（线性反馈，非 MPC）。

        由参考轨迹曲率给出前馈角速度，叠加横向/航向误差的比例反馈，
        用于在独立仿真中产生平滑的跟踪指令，检验底层指令转换链路。
    """

    def __init__(self, params: VehicleParams, v_ref: float = 0.5,
                 k_y: float = 1.2, k_psi: float = 2.5):
        self.p = params
        self.v_ref = v_ref
        self.k_y, self.k_psi = k_y, k_psi

    def compute(self, info: dict, curvature: float) -> tuple:
        v = self.v_ref
        omega_ff = v * curvature
        omega_fb = -self.k_y * v * info["e_y"] - self.k_psi * v * math.sin(info["e_psi"])
        omega = omega_ff + omega_fb
        # 曲率约束：|omega| <= v * kappa_max
        lim = v * self.p.max_curvature
        omega = float(np.clip(omega, -lim, lim))
        return v, omega
