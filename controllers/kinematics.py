# -*- coding: utf-8 -*-
"""六轮月面货运机器人二维运动学模型。

坐标约定（与 docs/integration.md 一致）：
    +X 车辆前进方向，+Y 车辆左侧方向，+Z 竖直向上，
    逆时针（左转）为航向角正方向。

运动学参考点 P 取 rover 根节点在底盘平面的投影（x=y=0），三轴位置为
x_front=+0.650、x_middle=-0.100、x_rear=-0.650 m；等效后轴中心 X_rc=-0.375 m，
等效轴距 L_eff=1.025 m。转向仅作用在前轴两轮。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Tuple

import numpy as np


@dataclass
class VehicleParams:
    """车辆机械参数（取自《结构与 MuJoCo 建模设计报告》表 2-1/2-2）。

    车体坐标系原点位于 rover 根节点在底盘的投影，+X 前、+Y 左；三根车轴
    的纵向位置为 x_front=+0.650、x_middle=-0.100、x_rear=-0.650。
    等效（虚拟）后轴中心取中轴与后轴的几何中点 X_rc=-0.375，
    等效轴距 L_eff = x_front - X_rc = 1.025 m。
    """

    wheel_radius: float = 0.220           # r   车轮半径 m（Ø0.440 轮胎）
    track_width: float = 0.960            # B   左右轮中心距 m（半轮距 0.480）
    x_front: float = 0.650                # 前轴纵向位置 m
    x_middle: float = -0.100              # 中轴纵向位置 m
    x_rear: float = -0.650                # 后轴纵向位置 m
    max_steer: float = math.radians(35.0)    # 前轮最大转向角 rad（内侧轮）
    max_steer_rate: float = math.radians(60.0)  # 前轮最大转向速度 rad/s（假设值）
    max_wheel_speed: float = 8.0          # 车轮最大转速 rad/s（≈1.76 m/s）
    max_speed: float = 1.0                # 最大行驶速度 m/s
    max_yaw_rate: float = 1.0             # 最大偏航角速度 rad/s

    # ---------- 几何派生量 ----------
    @property
    def L1(self) -> float:
        """前轴至中轴距离 m。"""
        return self.x_front - self.x_middle

    @property
    def L2(self) -> float:
        """中轴至后轴距离 m。"""
        return self.x_middle - self.x_rear

    @property
    def axle_base(self) -> float:
        """总轴距（前轴至后轴）m。"""
        return self.x_front - self.x_rear

    @property
    def rear_center_x(self) -> float:
        """等效后轴中心 X_rc（中轴与后轴几何中点）m。"""
        return 0.5 * (self.x_middle + self.x_rear)

    @property
    def wheelbase(self) -> float:
        """等效轴距 L_eff（前轴至等效后轴中心）m。"""
        return self.x_front - self.rear_center_x

    @property
    def half_track(self) -> float:
        return self.track_width / 2.0

    @property
    def max_curvature(self) -> float:
        """内侧前轮转到 δ_max 时车体中心可达的最大路径曲率 1/m。"""
        t = math.tan(self.max_steer)
        return t / (self.wheelbase + self.half_track * t)

    @property
    def wheel_positions(self) -> dict:
        """六个车轮中心在车体参考系下的坐标 (x, y)，单位 m。"""
        b = self.half_track
        return {
            "front_left":   (self.x_front, +b),
            "front_right":  (self.x_front, -b),
            "middle_left":  (self.x_middle, +b),
            "middle_right": (self.x_middle, -b),
            "rear_left":    (self.x_rear, +b),
            "rear_right":   (self.x_rear, -b),
        }

    @property
    def wheel_order(self) -> Tuple[str, ...]:
        return ("front_left", "front_right",
                "middle_left", "middle_right",
                "rear_left", "rear_right")


def wrap_to_pi(angle):
    """把角度归一化到 (-pi, pi]，用于航向角与航向误差处理。"""
    return (np.asarray(angle) + np.pi) % (2.0 * np.pi) - np.pi


class UnicycleKinematics:
    """以 (x, y, psi) 为状态、(v, omega) 为输入的独轮车运动学模型。"""

    def __init__(self, params: VehicleParams | None = None):
        self.p = params or VehicleParams()

    # ---------- 连续模型 ----------
    @staticmethod
    def f(state: np.ndarray, control: np.ndarray) -> np.ndarray:
        """xdot = f(x, u)，x=[x,y,psi]，u=[v,omega]。"""
        _, _, psi = state
        v, omega = control
        return np.array([v * math.cos(psi), v * math.sin(psi), omega])

    # ---------- 离散模型 ----------
    def step_euler(self, state: np.ndarray, control: np.ndarray,
                   dt: float) -> np.ndarray:
        """独轮车的基础一阶欧拉离散，使用给定的前进和偏航速度。"""
        x, y, psi = state
        v, omega = control
        return np.array([x + v * math.cos(psi) * dt,
                         y + v * math.sin(psi) * dt,
                         psi + omega * dt])

    def step_rk4(self, state: np.ndarray, control: np.ndarray,
                 dt: float) -> np.ndarray:
        """四阶龙格-库塔积分，用于仿真器的“真值”传播。"""
        k1 = self.f(state, control)
        k2 = self.f(state + 0.5 * dt * k1, control)
        k3 = self.f(state + 0.5 * dt * k2, control)
        k4 = self.f(state + dt * k3, control)
        return state + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)

    def step_arc(self, state: np.ndarray, control: np.ndarray,
                 dt: float) -> np.ndarray:
        """匀速圆弧精确解（omega≠0 时无离散化误差），用于校核。"""
        x, y, psi = state
        v, omega = control
        if abs(omega) < 1e-9:
            return np.array([x + v * math.cos(psi) * dt,
                             y + v * math.sin(psi) * dt,
                             psi])
        psi_new = psi + omega * dt
        return np.array([x + v / omega * (math.sin(psi_new) - math.sin(psi)),
                         y - v / omega * (math.cos(psi_new) - math.cos(psi)),
                         psi_new])

    # ---------- 坐标变换 ----------
    @staticmethod
    def body_to_world(state: np.ndarray, point_body) -> np.ndarray:
        """车辆参考系坐标 -> 世界坐标。"""
        x, y, psi = state
        px, py = point_body
        c, s = math.cos(psi), math.sin(psi)
        return np.array([x + c * px - s * py, y + s * px + c * py])

    @staticmethod
    def world_to_body(state: np.ndarray, point_world) -> np.ndarray:
        """世界坐标 -> 车辆参考系坐标。"""
        x, y, psi = state
        dx, dy = point_world[0] - x, point_world[1] - y
        c, s = math.cos(psi), math.sin(psi)
        return np.array([c * dx + s * dy, -s * dx + c * dy])

    def wheel_world_positions(self, state: np.ndarray) -> dict:
        return {k: self.body_to_world(state, v)
                for k, v in self.p.wheel_positions.items()}

    # ---------- 由曲率反解输入 ----------
    def control_from_curvature(self, v: float, curvature: float):
        """给定速度与路径曲率，返回 (v, omega) 与前后轮转向角。"""
        omega = v * curvature
        return v, omega

    def curvature_of_arc(self, radius: float) -> float:
        return 1.0 / radius
