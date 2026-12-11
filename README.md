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
python -m scripts.run_bypass --teach-dir outputs/lunar_teach_all_rocks_upright
python -m scripts.run_replay --teach-dir outputs/lunar_teach_all_rocks_upright --shift-y 0.30 --out outputs/replay_plus_030 --viewer
```

示教以首帧车体控制点为局部原点，用轮速、前轮转角和陀螺仪预测，用 LiDAR 匹配近期关键帧子图来校正。实跑轨迹、参考地图和名义起点均来自这次传感器示教。旧版真值示教目录需要重新采集。复驶使用实时 LiDAR、IMU、轮速与转向编码器定位。正 `--shift-y` 表示车辆朝世界 +Y 平移，初始车头沿 +X 时是向左偏移。查看器中青色是示教线，橙色是本次复驶实线。

示教目录中的 `sensor_log.npz` 保存原始观测。每行 `readings` 依次是时间、六轮轮速、两个前轮转角、三轴加速度和三轴角速度。`lidar_reading_indices` 将扫描帧关联到读数行，`lidar_offsets` 给出各帧在 `lidar_xy` 中的区间边界。

联合扰动可用 `--shift-y 0.50 --shift-yaw-deg 15`，让车横移 0.50 m，车头从 +X 朝 +Y 转 15°。首帧常规配准失配时，定位器从名义航向两侧尝试初值。

复驶默认使用 MPC，每 0.1 s 根据传感器位姿和偏航角速度重新求解。需要对照原控制器时加 `--controller feedback`。MPC 输出目录还包含 `mpc.csv`，记录求解状态、耗时和指令。模型、约束和二维实验命令见 [控制模块说明](controllers/README.md#7-mpc-轨迹跟踪)。

查看器在起步前停留 4 秒。左下角显示 LiDAR 校正量、车头航向、路线切线方向和指令偏航角速度。起步阶段采用近景，随后拉远到绕行全景。

去掉 `--viewer` 可无界面验收。每次运行用新目录保存 `replay.csv` 和 `summary.json`，可比较真实与估计位姿、回轨时间、停车误差及雷达接受状态。示教与复驶的导航指令都由估计位姿生成。仿真真值用于注入扰动、验收误差和绘制实跑轨迹。

加 `--unload` 可以在复驶停车后演示卸货。四脚稳定承重后释放货舱锁，顶升并确认净空，再让车向前驶离约 2 m 并停稳。完整演示的起步停留为 2 秒，行驶与卸货均按 1.15 倍速播放。卸货近景显示四脚载荷和锁定状态。`summary.json` 的 `unload` 字段记录最终支撑、货舱漂移、驶离距离和净空。

月面地表由月尘底色、去饱和的碎石颗粒与不规则深浅斑合成。在仓库根目录执行 `python lunar_environment/tools/prepare_mujoco_textures.py --ground-only` 可重新生成贴图。贴图更新不改变地面碰撞或摩擦。

月面场景使用约 13° 的太阳侧光。场景生成器同时生成远景地表网格，低丘和浅坑位于试验区外。远景仅用于显示，碰撞和顶部 LiDAR 不使用该网格。场景 XML 更新后，用新的输出目录重新示教以匹配场景校验。

修改机械模型、传感器安装位或岩石布局后，在仓库根目录重新生成月面场景：

```sh
python lunar_environment/tools/build_scene_xml.py --rover models/rover.xml --mounts sensors/mounts.xml
```

## 架构

```mermaid
flowchart LR
    Demo["scripts/run_demo.py"] --> Sim["simulation/ 仿真集成"]
    Model["models/ 车体与货舱"] --> Sim
    Map["lunar_environment/environments/ 月面场景"] --> Sim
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
| E · 环境 | `lunar_environment/environments/` | 起伏碰撞地形、岩石障碍、月面材质和演示录制 |

从 `develop` 创建功能分支，向 `develop` 提交 Pull Request。集成验证通过后，由 A 合并到 `main`。每个 PR 附上本模块的最小复现命令或验收记录。

接口与验收见 [集成约定](docs/integration.md)。
