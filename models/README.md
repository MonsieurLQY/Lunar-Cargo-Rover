# Lunar Cargo Rover — `models/` 机械与动力学模型说明

本目录包含由 SolidWorks 分体机械设计转换生成的完整可运行 MuJoCo（MJCF）模型、独立网格资源与机械参数清单，其他组员无须安装 SolidWorks 即可直接加载运行。

## 1. 目录结构

```text
models/
├── rover.xml          # 完整可运行的 MJCF 机器人与货舱模型
├── parameters.yaml    # 几何、动力学、货舱及传感器量化参数文件
├── README.md          # 模型结构、接口约定与使用说明（本文件）
└── assets/            # SolidWorks 分体导出的三维外观 STL 网格（米制、右手系）
    ├── chassis.stl    # 六轮底盘 + 斜倾前驾驶舱 + 后部 45° 凹槽货舱固定托架
    ├── steering.stl   # 前轮独立转向节与立式转向伺服壳体
    ├── wheel.stl      # 月面橡胶轮胎与轮毂端盖
    ├── cargo.stl      # 独立纯圆筒货舱 + 横向外伸支臂与四个竖直导向套筒
    └── leg.stl        # 可伸缩内支腿杆 + 月面圆形支撑足垫
```

## 2. 坐标系与控制参考点变换
- **坐标系约定**：`+X` 车体前进方向，`+Y` 车体左侧，`+Z` 竖直向上，水平地面 `Z = 0.0 m`。
- **车身原点 (`rover`)**：初始世界坐标 `(0.000, 0.000, 0.320) m`。
- **运动学控制参考点 (`control_origin` site)**：定义为后四个固定方向车轮中心在地面（`Z = 0`）上的投影，在 `rover` 局部坐标系下存在固定刚体平移：
  $${}^{\text{rover}}\mathbf{p}_{\text{control\_origin}} = [-0.375,\; 0.000,\; -0.320]^\top \text{ m}, \quad {}^{\text{rover}}\mathbf{R}_{\text{control\_origin}} = \mathbf{I}_3$$
  控制模块可直接读取 `data.site("control_origin").xpos` 获取参考点世界坐标。

## 3. 关节、执行器与约束接口汇总

| 对象类型 | MJCF 名称 | 数量 | 类型 / 单位 | 说明 |
| :--- | :--- | :---: | :--- | :--- |
| 车体 / 货舱刚体 | `rover`、`cargo` | 2 | `body` (`freejoint`) | 自由关节名：`rover_pose`、`cargo_pose` |
| 车轮旋转关节 | `wheel_{left,right}_{front,middle,rear}` | 6 | `hinge` (`axis="0 1 0"`) | 六轮独立驱动旋转自由度 |
| 车轮速度执行器 | `drive_{left,right}_{front,middle,rear}` | 6 | `velocity` (`rad/s`) | 扭矩限幅 `±35 N·m` |
| 前轮转向关节 | `steer_left_front`、`steer_right_front` | 2 | `hinge` (`axis="0 0 1"`) | 转向范围 `±35°`（XML 内 degree） |
| 前轮转向执行器 | `steer_act_left_front`、`steer_act_right_front` | 2 | `position` (`rad`) | Python `data.ctrl` 输入弧度 `[-0.6109, +0.6109]` |
| 支腿滑动关节 | `leg_{front,rear}_{left,right}` | 4 | `slide` (`axis="0 0 -1"`) | 向下伸展范围 `0.00 ~ 0.65 m` |
| 支腿位置执行器 | `extend_{front,rear}_{left,right}` | 4 | `position` (`m`) | `0.30 m` 触地；`0.58 m` 顶升货舱 `+220 mm` |
| 货舱锁定约束 | `cargo_lock` | 1 | `weld` (`equality`) | 初始锁定 `eq_active=1`，卸货置 `0` 释放 |
| 关键参考点 Site | `control_origin`、`imu_site`、`lidar_front_top` | 3 | `site` | 兼容 `../sensors/mounts.xml` |

## 4. 模型加载与测试方法

```powershell
# 在仓库根目录下运行自动化结构、阿克曼转向及支腿卸货验收：
python scripts/verify_all.py

# 运行原项目兼容平地检查（加 --viewer 打开交互窗口）：
python scripts/run_demo.py

# 打开键盘交互式驾驶与卸货演示窗口（W/S/A/D/X 驾驶，E/C 伸缩支腿，U/L 解锁/锁紧）：
python scripts/play.py
```
