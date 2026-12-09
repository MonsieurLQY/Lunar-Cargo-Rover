# 第13周传感器与定位交付

任务书第六章逐项状态与对应文件见 [验收表](第六章验收对照表.html)。随包结果在 `results/`，源代码在本目录，测试及正式六轮车的测试副本在 `tests/`。

## 独立运行

从包含本文件夹的上一级目录打开 PowerShell，使用已安装 Python 3.12 的环境运行。示例使用的解释器命令为 `python`，也可替换为本机解释器路径。本包复验使用 MuJoCo 3.17.0。

```powershell
python -m pip install -r sensors/requirements.txt
python -m sensors.tests.test_icp
python -m sensors.tests.run_acceptance --out sensors/my_check --scene-image
python -m sensors.tests.plot_results --out sensors/my_check
```

看到 `Passed all formal-rover sensor integration checks.` 后运行绘图命令。无可用 OpenGL 时省略 `--scene-image`，选用新的输出目录即可用场景几何俯视图复验。

## 文件和集成

- `mounts.xml` 定义安装位，`imu.xml` 定义原生加速度计和陀螺仪。`readings.py` 同时读取 IMU 与关节编码器。编码器直接读取六轮关节和两前轮转向关节状态。
- `config.yaml` 随机械基线 8c57c82 的 parameters.yaml 打包。机械参数更新时可把新文件路径传给 `RoverSensors(model, parameters_path=...)`。用于示教的顶部雷达名义离地 1.125 m。
- `tests/model/` 提供复验所用正式车模型、网格与平地。场景岩石在 `tests/formal_route.py` 添加。组内集成时请机械和集成负责人确认模型中安装位及 IMU 两处 XML 引用，测试副本展示了两处引用的层级。
- `requirements.txt` 列明依赖，PyYAML 用于读取参数，Matplotlib 用于绘图。请集成负责人将相关依赖同步至主项目。

## 读取与定位


1. 加载 MJCF 后使用 `RoverSensors(model)` 绑定接口。用 `read_imu(data)` 得到三轴比力与角速度，用 `read_encoders(data)` 获取六轮实测转角、六轮实测转速、两个前轮实测转向角。车轮顺序为左前、右前、左中、右中、左后、右后，前轮转向角从左到右。
2. 用 `PlanarLidar(model).scan(data)` 获得 `(N, 2)` 的雷达局部点云。360° 每隔 1° 查询一次，量程 10 m。几何分组 5 用于显示元素。扫描时保留车身和货舱的遮挡，并从环境点云中去掉车辆自身回波。
3. 在示教阶段使用 `PointCloudMapper(suite.lidar_in_base, 0.05)`，调用 `add_scan(scan, pose)` 并用 `save(path)` 保存地图。地图与位姿都以 `control_origin` 为参考。当前雷达平面外参为 `(1.055, 0, 0)`。建立地图时允许使用独立试验中的仿真真值。
4. 初始化 `Localization(suite, reference_map, initial_pose)`。每 0.01 s 调用 `predict(t, wheel_speeds, steering_angles, gyro)`。里程计把各轮的滚动速度投影到车体方向，并结合陀螺仪和正式车辆的轮位、轮径推算控制参考点位姿。
5. 当同一时刻有雷达帧时，在预测后调用 `update_lidar(t, scan)`。用 `get_estimate()` 读取最新的 `(x, y, yaw)`、前进速度及偏航角速度。配准失配或雷达缺帧时，模块继续用轮速和陀螺仪输出。ICP 诊断包含接受状态、收敛状态、有效匹配比例和残差。

单位为 m、s、rad、rad/s。+X 朝车头，+Y 朝车左，正航向为逆时针转动。正式运行应在同一仿真时刻同步轮速、转向、陀螺仪和点云。真值仅用于示教和对照记录。


## 从测量到控制接口


| 调用或数据 | 输入 | 输出及使用方式 |
| --- | --- | --- |
| `RoverSensors.read_imu / read_encoders` | 当前 MuJoCo 传感器通道、关节位置及速度 | 三轴比力（m/s²）、角速度（rad/s）、六轮转角（rad）与转速（rad/s）、两个前轮转角（rad） |
| `PlanarLidar.scan` | 车顶雷达安装位、局部水平射线、场景几何 | 雷达局部坐标下 N×2 有效回波（m） |
| `PointCloudMapper.add_scan / save / load` | 示教点云、同一时刻的车体控制参考点位姿及雷达外参 | 先从雷达系变到车体系，再变到地图系，累积后取每个 5 cm 网格的质心，保存并读回地图 |
| `Localization.predict` | 时间、六轮转速、两前轮转角、三轴陀螺仪 | 由轮速估计前进速度，由角速度积分航向，在两次扫描之间更新控制点位姿 |
| `Localization.update_lidar` | 同时刻的预测位姿（模块内部）、实时点云、已载入的示教地图 | 最近邻配对，反复求二维刚体变换。收敛、残差、匹配比例和修正量满足条件才更新位姿 |
| `Localization.get_estimate` | 最近一次预测及可用的雷达修正 | MPC 可读取时间戳、地图系控制点 (x, y, yaw)、前进速度、偏航角速度 |

### 如何读验收证据

- `scene_and_scan.png` 展示雷达原点、部分发射方向和有效回波。每条射线取最近交点距离 r，换算为 (r cos θ, r sin θ)。超过量程、无回波及被车体挡住的方向不输出环境点。
- `mounts.png` 标出前后相机、三个雷达安装位和车体 IMU。编码器读取对应轮轴与转向轴的关节状态。平放时顶部雷达扫描高度 1.125 m，高出满载货舱顶约 5 mm，低矮岩石可能完全落在截面以下。
- `raw_sensors_100hz.csv` 给出逐样本 IMU、六轮转角与转速、前轮转向角。stage 可筛选静止、直行、各次转向和停车。lf/rf/lm/rm/lr/rr 分别表示左前、右前、左中、右中、左后、右后。
- `odometry_comparison.png` 同图比较真值、轮速加陀螺仪推算和 ICP 修正后的轨迹，并给出航向误差。基准实验给预测初值加入位置和航向偏差，全程里程计误差包含这一初始误差。
- `formal_sensor_validation.png` 展示地图、复驶首帧配准前后、位置误差、失配与缺帧恢复。`lidar_10hz.csv` 中 rmse_m 是点云残差，position_error_m 是控制参考点与真值的平面距离。
- `robustness.json` 中的噪声工况使用固定种子 13，对实际复驶测量加入陀螺仪白噪声和 Z 轴常值零偏、六轮转速白噪声与雷达径向白噪声。标准差和单位记录在文件中。这一独立工况保持雷达连续可用，使用名义起始位姿，不能把它和故障基准的 RMSE 差异归因于噪声。
- `perturbations.csv` 用实际扫描在 10 个路线位置分别测试三种初值偏差。评估时以真值构造指定偏差，传给 ICP 的只有受扰初值、实时扫描和参考图。效率实验在相同的 5 帧上对比原始图与 5 cm 图的 ICP 耗时中位数和最大定位误差。耗时依电脑而变。
