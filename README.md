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
python -m scripts.run_demo --scene lunar
```

Windows PowerShell 使用 `.venv\Scripts\Activate.ps1` 激活环境。默认在平地无界面检查车体直行、货舱固定和传感器接口。`--scene lunar` 从岩石布局的设计起点运行同一检查。加 `--viewer` 可打开 MuJoCo 窗口，macOS 下用 `mjpython` 替代 `python`。

观看车辆从大岩石右侧绕过的演示：

```sh
python -m scripts.run_bypass --viewer
```

车辆先沿 +X 直行，再向右平移约 2.8 m，恢复 +X 航向后在 X 约 24 m 停车。去掉 `--viewer` 可无界面验证。该演示使用仿真位姿跟踪预设路线。

窗口中的青色线是已保存的实跑基准，绿色圆点是起点，橙色圆点是停车点。轨迹记录的是地图坐标系中的 `control_origin`，CSV 包含仿真时间、平面位置和航向。今后的运行可用 `--record outputs/next_run.csv` 单独记录，基准文件位于 `simulation/data/lunar_bypass_baseline.csv`。

## 示教与受扰复驶

```sh
python -m scripts.run_bypass --teach-dir outputs/lunar_teach
python -m scripts.run_replay --teach-dir outputs/lunar_teach --shift-y 0.30 --out outputs/replay_plus_030 --viewer
```

示教目录保存实跑轨迹、雷达点云地图与名义起点。复驶使用实时 LiDAR、IMU、轮速与转向编码器定位。正 `--shift-y` 表示车辆朝世界 +Y 平移，初始车头沿 +X 时是向左偏移。查看器中青色是示教线，橙色是本次复驶实线。

去掉 `--viewer` 可无界面验收。每次运行用新目录保存 `replay.csv` 和 `summary.json`，可比较真实与估计位姿、回轨时间、停车误差及雷达接受状态。仿真真值用于示教和复驶验收，复驶指令由估计位姿生成。

修改机械模型、传感器安装位或岩石布局后，在仓库根目录重新生成月面场景：

```sh
python lunar_environment/tools/build_scene_xml.py --rover models/rover.xml --mounts sensors/mounts.xml
```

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
