# 第 13 周控制模块 · 算法控制代码

对应《第 13 周控制模块技术报告——车辆运动学建模、参考轨迹处理与阿克曼底层指令转换》。
代码与报告中的每一个数值、每一张曲线图一一对应，可直接复现。

## 1. 环境

- Python 3.10+（开发环境 3.12）
- numpy 1.26 / scipy 1.17 / matplotlib 3.11
- 不需要 MuJoCo，二维仿真完全独立于物理引擎

## 2. 目录

```
controllers/
├── config.yaml           整车与仿真参数（数值与结构设计报告一致）
├── kinematics.py         运动学模型：Euler / RK4 / 解析解，位姿传播与坐标变换
├── reference_path.py     参考轨迹：解析生成、CSV 读写、最近点搜索、投影与误差
├── ackermann.py          阿克曼转角、六轮轮速分配、四级限幅与逆解
├── mpc.py                线性时变 MPC 与带约束的求解器
├── sim_2d.py             二维运动学仿真器 + 测试用线性反馈引导器
├── figures/              报告插图（脚本输出，300 dpi）
└── tests/
    ├── validation.py     生成轨迹、跑十组验证、写 results.json 与 data/*.npz
    ├── validate_mpc.py   独立二维 MPC 跟踪、回轨和求解效率验收
    ├── plot_figures.py   生成图 1—图 8
    └── data/             三条参考轨迹 CSV 与六组工况时序 npz
```

## 3. 运行

在 `controllers/` 的上一级目录执行：

```bash
python controllers/tests/validation.py     # 参数自检 + 十组验证 + 五项闭环实验
python controllers/tests/plot_figures.py   # 依据 results.json 出全部插图
```

`validation.py` 打印参数推导结果（L_eff、κ_max、R_min）与各工况数值，
并写出 `tests/results.json`、`tests/data/*.csv`、`tests/data/exp_*.npz`。

## 4. 在控制链路中调用

```python
from reference_path import ReferencePath, PathTracker
from ackermann import AckermannConverter

path = ReferencePath.load_csv("tests/data/s_curve_path.csv")
tracker, conv = PathTracker(path), AckermannConverter()

info = tracker.update((x, y, yaw), yaw)   # e_y、e_psi、弧长 s、进度
cmd = conv.convert(v, omega)              # 曲率/速度/转角四级限幅
speeds, angles = cmd.wheel_speeds, cmd.steering_angles
# speeds: [FL, FR, ML, MR, RL, RR] rad/s；angles: [FL, FR] rad
```

写入 MuJoCo 执行器时按名称匹配（不依赖固定编号）：

```python
data.ctrl[model.actuator("drive_left_front").id] = speeds[0]
data.ctrl[model.actuator("steer_act_left_front").id] = angles[0]
```

## 5. 参数来源

全部几何与运动学参数取自《月面货运机器人结构与 MuJoCo 建模设计报告》
表 2-1 与 `models/rover.xml`：

| 参数 | 取值 | 说明 |
| --- | --- | --- |
| 轮半径 r | 0.220 m | 轮胎外径 Ø0.440 |
| 轮距 B | 0.960 m | 半轮距 0.480 |
| 前 / 中 / 后轴 | +0.650 / −0.100 / −0.650 m | 前轴两轮独立转向 |
| 等效后轴中心 X_rc | −0.375 m | 中后轴几何中点 |
| 等效轴距 L_eff | 1.025 m | 前轴至 X_rc |
| 最大转向角 δ_max | ±35° | 内轮限幅 |
| 最大曲率 κ_max | 0.5144 m⁻¹ | 由 δ_max、L_eff、B 导出 |
| 最小转弯半径 R_min | 1.9439 m | 1/κ_max |

转向角速度 60°/s 为伺服能力假设值（结构报告未给出），已列入报告遗留问题；
`config.yaml` 与 `VehicleParams.max_steer_rate` 两处均可改。

## 6. 已验证内容

- 一条链路的几何自洽：给定 (v, ω) → 转角 → 六轮转速 → 逆解回 (v, ω)，误差 ~1e-16；
- 阿克曼条件 cot δ_FR − cot δ_FL = B/L_eff 在所有工况恒成立，且与 MuJoCo 实测转角偏差 < 0.15°；
- 直行六轮同速、转弯左右差 ωB/r、同侧中后轮完全相同三条基本规律成立；
- 五组闭环实验（横向偏差、航向偏差、圆弧、S 形、行驶中扰动）均满足回轨判据
  （|e_y| < 0.1 m、|e_ψ| < 5°、保持 1 s）。

注：`sim_2d.py` 中的引导器是曲率前馈 + 误差比例反馈的线性引导器，用于验证
"轨迹处理 → 指令转换 → 轮速分配"这条链路，不是 MPC，也不代表 MPC 的跟踪性能。

## 7. MPC 轨迹跟踪

实现参考 Krawciw 等的 *Lunar Rover Cargo Transport: Mission Concept and Field Test* 第 V 节。MPC 在等效后轴中心使用独轮车模型，按示教轨迹弧长构造参考位姿，根据曲率调度参考速度，并用一阶偏航响应描述转向滞后。本项目每 0.1 s 求解一次，预测 30 步，每次只下发第一组 `(v, omega)`。

求解器将沿参考轨迹逐步线性化的运动学模型写成二次规划，并用 NumPy 执行加速投影梯度迭代。代价包括纵向、横向和航向偏差，速度偏差，角速度及相邻指令变化。优化对前进速度、偏航角速度和曲率施加约束。阿克曼转换继续按实际执行周期限制车轮转速、转角及转角变化率。权重、预测时域和偏航时间常数都在 `config.yaml` 的 `mpc` 节中。

`MPCController.compute(pose, path, progress, cruise_speed, previous_control, yaw_rate=...)` 接收地图系估计位姿、`ReferencePath`、匹配弧长、巡航速度上限、上一组指令和实测偏航角速度。结果包含 `v`、`omega`、状态、求解耗时和迭代次数。复驶在求解失败当周期发出停车指令，连续三次失败后结束本次复驶。已有的终点、碰撞和定位失效停车判据在控制循环中优先执行。

在仓库根目录运行独立二维实验，`--plot` 需要项目依赖中的 Matplotlib。

```bash
python -m controllers.tests.validate_mpc --out outputs/mpc-validation --plot
```

输出包含直线、圆弧、S 形、左右各 0.5 m 横移、15° 航向偏差、联合偏差和行驶中扰动八个工况。每个工况保存轨迹、误差、控制指令、前轮转角、六轮转速及求解耗时，汇总写入 `summary.json`。每次运行使用新的输出目录。
