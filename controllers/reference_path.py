# -*- coding: utf-8 -*-
"""参考轨迹读取、生成与匹配。

CSV 格式（无表头或首行表头均可）：
    x,y,yaw
    0.0,0.0,0.0
    ...
单位：m, rad。
"""
from __future__ import annotations

import csv
import math

import numpy as np

if __package__:
    from .kinematics import wrap_to_pi
else:
    from kinematics import wrap_to_pi


class ReferencePath:
    """离散参考轨迹 P = {(x_i, y_i, psi_i)}_{i=1..N}。"""

    def __init__(self, points: np.ndarray, closed: bool = False):
        pts = np.asarray(points, dtype=float)
        if pts.ndim != 2 or pts.shape[1] != 3:
            raise ValueError("参考轨迹必须是 (N, 3) 的 x,y,yaw 数组")
        if len(pts) < 2:
            raise ValueError("参考轨迹至少需要 2 个点")
        self.points = pts
        self.closed = closed
        d = np.linalg.norm(np.diff(pts[:, :2], axis=0), axis=1)
        self.seg_len = d
        self.s = np.concatenate([[0.0], np.cumsum(d)])
        self.length = float(self.s[-1])
        self.yaw = self._unwrap_yaw(pts[:, 2])

    # ---------------- 读取 / 保存 ----------------
    @classmethod
    def load_csv(cls, path: str, closed: bool = False) -> "ReferencePath":
        rows = []
        with open(path, newline="", encoding="utf-8-sig") as f:
            reader = csv.reader(f)
            for row in reader:
                if not row:
                    continue
                try:
                    vals = [float(v) for v in row[:3]]
                except ValueError:
                    continue        # 跳过表头
                rows.append(vals)
        return cls(np.array(rows), closed=closed)

    def save_csv(self, path: str, header: bool = True) -> None:
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if header:
                w.writerow(["x", "y", "yaw"])
            for x, y, psi in self.points:
                w.writerow([f"{x:.6f}", f"{y:.6f}", f"{psi:.6f}"])

    # ---------------- 生成 ----------------
    @staticmethod
    def _unwrap_yaw(yaw: np.ndarray) -> np.ndarray:
        y = np.unwrap(np.asarray(yaw, dtype=float))
        return y

    @classmethod
    def straight(cls, length: float = 20.0, ds: float = 0.05,
                 start=(0.0, 0.0, 0.0)) -> "ReferencePath":
        n = int(round(length / ds)) + 1
        s = np.linspace(0.0, length, n)
        x0, y0, psi0 = start
        x = x0 + s * math.cos(psi0)
        y = y0 + s * math.sin(psi0)
        return cls(np.column_stack([x, y, np.full(n, psi0)]))

    @classmethod
    def circular_arc(cls, radius: float = 4.0, sweep_deg: float = 180.0,
                     ds: float = 0.05, start=(0.0, 0.0, 0.0),
                     turn: int = 1) -> "ReferencePath":
        """以 start 处为起点的圆弧，曲率为 turn/radius（turn=+1 左转）。"""
        x0, y0, psi0 = start
        kappa = turn / radius
        Ls = abs(math.radians(sweep_deg)) * radius
        n = int(round(Ls / ds)) + 1
        s = np.linspace(0.0, Ls, n)
        psi = psi0 + kappa * s
        x = x0 + (np.sin(psi) - math.sin(psi0)) / kappa
        y = y0 - (np.cos(psi) - math.cos(psi0)) / kappa
        return cls(np.column_stack([x, y, psi]))

    @classmethod
    def s_curve(cls, radius: float = 4.0, straight_len: float = 2.0,
                blend_len: float = 2.5, hold_len: float = 3.0,
                ds: float = 0.05, start=(0.0, 0.0, 0.0)) -> "ReferencePath":
        """曲率连续的 S 形轨迹。

        曲率按弧长分段规划，过渡段采用余弦插值，保证曲率连续（C1），
        对应“连续曲率变化”的跟踪测试工况：

            直线 -> 0→+k 过渡 -> +k 保持 -> +k→-k 过渡 -> -k 保持 -> -k→0 过渡 -> 直线
        """
        k = 1.0 / radius
        segs = [(straight_len, 0.0, 0.0), (blend_len, 0.0, k),
                (hold_len, k, k), (blend_len, k, -k),
                (hold_len, -k, -k), (blend_len, -k, 0.0),
                (straight_len, 0.0, 0.0)]
        kap, s_arr = [], []
        s_acc = 0.0
        for (L, k0, k1) in segs:
            n = max(int(round(L / ds)), 1)
            for si in np.linspace(0.0, L, n, endpoint=False):
                t = si / L if L > 0 else 0.0
                kap.append(k0 + (k1 - k0) * 0.5 * (1.0 - math.cos(math.pi * t)))
                s_arr.append(s_acc + si)
            s_acc += L
        kap.append(segs[-1][2])
        s_arr.append(s_acc)
        kap, s_arr = np.array(kap), np.array(s_arr)
        psi = start[2] + np.concatenate([[0.0], np.cumsum(kap[:-1] * np.diff(s_arr))])
        # 用中点曲率做梯形积分，位置精度更高
        x = [start[0]]; y = [start[1]]
        for i in range(1, len(s_arr)):
            ds_i = s_arr[i] - s_arr[i - 1]
            psi_mid = 0.5 * (psi[i] + psi[i - 1])
            x.append(x[-1] + ds_i * math.cos(psi_mid))
            y.append(y[-1] + ds_i * math.sin(psi_mid))
        return cls(np.column_stack([x, y, psi]))

    # ---------------- 匹配 ----------------
    def nearest_index(self, xy, hint: int | None = None,
                      window: int = 120) -> int:
        """最近点搜索。给定 hint 时只在 [hint, hint+window] 内搜索，
        保证索引单调递增，避免回轨时参考点向后跳变或沿轨迹倒行。"""
        xy = np.asarray(xy, dtype=float)[:2]
        d = np.linalg.norm(self.points[:, :2] - xy, axis=1)
        if hint is None:
            return int(np.argmin(d))
        lo = max(int(hint), 0)
        hi = min(int(hint) + window, len(d) - 1)
        return lo + int(np.argmin(d[lo:hi + 1]))

    def project(self, xy, idx: int, psi: float | None = None) -> dict:
        """把车辆位置投影到第 idx 个点附近的两段折线上，
        返回投影点、切线方向、有符号横向误差（左正右负）与弧长。"""
        xy = np.asarray(xy, dtype=float)[:2]
        best = None
        for j in (idx - 1, idx):
            if j < 0 or j >= len(self.points) - 1:
                continue
            p0, p1 = self.points[j, :2], self.points[j + 1, :2]
            seg = p1 - p0
            L2 = float(seg @ seg)
            if L2 < 1e-12:
                continue
            t = float(np.clip((xy - p0) @ seg / L2, 0.0, 1.0))
            proj = p0 + t * seg
            dist = float(np.linalg.norm(xy - proj))
            if best is None or dist < best[0]:
                tangent = seg / math.sqrt(L2)
                # 左法向 n = (-ty, tx)
                e_y = float((-tangent[1]) * (xy[0] - proj[0])
                            + tangent[0] * (xy[1] - proj[1]))
                s = float(self.s[j] + t * math.sqrt(L2))
                best = (dist, proj, tangent, e_y, s, j)
        if best is None:
            j = int(np.clip(idx, 0, len(self.points) - 1))
            tangent = np.array([math.cos(self.yaw[j]), math.sin(self.yaw[j])])
            d = xy - self.points[j, :2]
            e_y = float(-tangent[1] * d[0] + tangent[0] * d[1])
            psi_ref = math.atan2(tangent[1], tangent[0])
            e_psi = 0.0 if psi is None else float(wrap_to_pi(psi - psi_ref))
            return dict(index=j, proj=self.points[j, :2].copy(), tangent=tangent,
                        e_y=e_y, s=float(self.s[j]), e_psi=e_psi,
                        psi_ref=psi_ref)
        _, proj, tangent, e_y, s, j = best
        psi_ref = math.atan2(tangent[1], tangent[0])
        e_psi = 0.0 if psi is None else float(wrap_to_pi(psi - psi_ref))
        return dict(index=j, proj=proj, tangent=tangent, e_y=e_y, s=s,
                    e_psi=e_psi, psi_ref=psi_ref)

    def lookahead_point(self, s0: float, distance: float) -> np.ndarray:
        """按弧长 s0 + distance 提取前方参考点（线性插值）。"""
        s_query = min(s0 + distance, self.length)
        idx = int(np.searchsorted(self.s, s_query, side="right") - 1)
        idx = int(np.clip(idx, 0, len(self.s) - 2))
        seg = self.s[idx + 1] - self.s[idx]
        t = 0.0 if seg < 1e-12 else (s_query - self.s[idx]) / seg
        p = (1 - t) * self.points[idx] + t * self.points[idx + 1]
        psi = (1 - t) * self.yaw[idx] + t * self.yaw[idx + 1]
        return np.array([p[0], p[1], psi])

    def horizon(self, s0: float, n: int, ds: float) -> np.ndarray:
        """前视 n 个点、间距 ds 的参考子轨迹 (n, 3)。"""
        return np.array([self.lookahead_point(s0, k * ds) for k in range(n)])

    def curvature_at(self, idx: int) -> float:
        """由相邻三点估计曲率（用于前馈与可行性判断）。"""
        i0 = max(idx - 1, 0)
        i1 = min(idx + 1, len(self.points) - 1)
        p0, p1, p2 = self.points[i0, :2], self.points[idx, :2], self.points[i1, :2]
        a = np.linalg.norm(p1 - p0)
        b = np.linalg.norm(p2 - p1)
        c = np.linalg.norm(p2 - p0)
        if a * b * c < 1e-12:
            return 0.0
        edge = p1 - p0
        diagonal = p2 - p0
        cross = edge[0] * diagonal[1] - edge[1] * diagonal[0]
        return float(2.0 * cross / (a * b * c))

    def progress(self, s: float) -> float:
        return float(np.clip(s / max(self.length, 1e-9), 0.0, 1.0))

    def finished(self, s: float, tol: float = 0.05) -> bool:
        return s >= self.length - tol


class PathTracker:
    """轨迹进度管理：维护单调索引、进度比例与终点判定。"""

    def __init__(self, path: ReferencePath, window: int = 120):
        self.path = path
        self.window = window
        self.index = 0
        self.s = 0.0
        self.done = False

    def update(self, xy, psi: float | None = None) -> dict:
        idx = self.path.nearest_index(xy, self.index, self.window)
        self.index = idx
        info = self.path.project(xy, idx, psi)
        self.s = max(self.s, info["s"])   # 进度只增不减
        info["progress"] = self.path.progress(self.s)
        self.done = self.path.finished(self.s)
        info["done"] = self.done
        return info
