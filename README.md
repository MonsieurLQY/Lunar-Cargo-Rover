# Lunar Cargo Rover

基于 MuJoCo 和 Python 的月面自主货运机器人课程项目。任务从货舱已固定在车体上开始。六轮车自主避障并通过起伏地形，到达基地停车后，货舱伸出四条支腿，确认独立支撑后释放固定约束，最后车辆驶离。

当前初始提交提供六轮差速底盘、预装货舱、支腿和传感器安装点，以及可运行的平地模型检查。自主避障、起伏地形和卸货状态机由各模块负责人接入。

## 快速开始

需要 Python 3.10 或更新版本。

```sh
python -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m scripts.run_demo
```

Windows PowerShell 使用 `.venv\Scripts\Activate.ps1` 激活环境。`python -m scripts.run_demo --viewer` 可打开 MuJoCo 窗口；macOS 下使用 `mjpython -m scripts.run_demo --viewer`。默认以无界面模式检查车体运动、货舱固定和模型命名。

## 架构

```mermaid
flowchart LR
    Demo["scripts/run_demo.py"] --> Sim["simulation/ 仿真集成"]
    Model["models/ 车体与货舱"] --> Sim
    Map["environments/ 月面场景"] --> Sim
    Sim --> Sense["sensors/ 感知"]
    Sense --> Control["controllers/ 导航与卸货"]
    Control --> Sim
```

| 成员 | 负责目录 | 首次交付 |
| --- | --- | --- |
| A · 集成 | `simulation/`、`scripts/`、`docs/` | 启动入口、任务流程和端到端验收 |
| B · 机械 | `models/` | 六轮驱动、悬架验证、货舱支腿与锁定约束 |
| C · 传感器 | `sensors/` | 对照论文 Fig. 3 校准安装点，交付 LiDAR 射线和相机画面 |
| D · 控制 | `controllers/` | 目标导航、局部避障、终点停车和卸货状态机，与 B 联调支腿 |
| E · 环境 | `environments/` | 起伏碰撞地形、岩石障碍、月面材质和演示录制 |

从 `develop` 创建功能分支，向 `develop` 提交 Pull Request。集成验证通过后，由 A 合并到 `main`。每个 PR 附上本模块的最小复现命令或验收记录。

接口与验收见 [集成约定](docs/integration.md)。
