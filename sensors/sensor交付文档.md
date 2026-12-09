# 第13周 · 月面货运机器人传感器与定位交付说明

## 1. 实际文件架构

下图列出交付文件夹内的全部 42 个文件。文中的链接可直接打开对应文件。

```text
sensors/
├── __init__.py
├── config.yaml                            # 机械参数、外参和关节名称
├── icp.py                                 # 二维点云配准
├── imu.xml                                # 六轴 IMU 的 MJCF 定义
├── lidar.py                               # 二维雷达射线扫描
├── localization.py                        # 联合定位输出接口
├── mapping.py                             # 参考点云建图
├── mounts.xml                             # 虚拟安装点与相机朝向
├── odometry.py                            # 轮速与陀螺仪里程计
├── readings.py                            # 读取 IMU、六轮编码器及前轮转角
├── README.md                              # 运行步骤与模块接口
├── requirements.txt
├── 第六章验收对照表.html
├── results/                               # 随包实测记录和图件
│   ├── formal_sensor_validation.png
│   ├── lidar_10hz.csv                     # 逐帧配准与故障记录
│   ├── mounts.png
│   ├── obstacle_checks.csv
│   ├── odometry_comparison.png
│   ├── perturbations.csv
│   ├── poses_100hz.csv                    # 估计位姿与仿真真值
│   ├── raw_sensors_100hz.csv              # 逐时刻 IMU 和编码器读数
│   ├── reference_map.npy                  # 多帧累积后的地图坐标
│   ├── robustness.json
│   ├── scene_and_scan.png
│   ├── scene_geometry.npz
│   ├── scene_rgb.npy
│   ├── static_lidar_points.csv            # 单帧雷达局部坐标
│   ├── summary.json
│   └── validation.npz
└── tests/                                 # 测试程序及正式车模型副本
    ├── __init__.py
    ├── evidence.py                        # 原始读数、噪声与扰动试验
    ├── formal_route.py                    # 场景障碍物、路线与采样
    ├── plot_results.py
    ├── run_acceptance.py                  # 正式车验收入口
    ├── test_icp.py
    └── model/
        ├── flat.xml
        ├── rover.xml
        └── assets/
            ├── cargo.stl
            ├── chassis.stl
            ├── leg.stl
            ├── steering.stl
            └── wheel.stl
```

### 与任务书第五章建议结构的对应关系

| 第五章建议文件                                | 实际实现                                                                                                                                                                                |
| --------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `sensors.xml`、`imu.py`、`encoder.py`         | [imu.xml](sensors/imu.xml) 定义加速度计与陀螺仪。[readings.py](sensors/readings.py) 读取 IMU，并从关节位置、速度读取六轮编码器和两个前轮转向角。                                        |
| `tests/sensor_test_scene.xml`                 | [rover.xml](sensors/tests/model/rover.xml) 和 [flat.xml](sensors/tests/model/flat.xml) 提供车辆及地面。[formal_route.py](sensors/tests/formal_route.py) 添加路线上的岩障。              |
| 分立的雷达、IMU、编码器、里程计和建图测试脚本 | [run_acceptance.py](sensors/tests/run_acceptance.py) 统一运行，[evidence.py](sensors/tests/evidence.py) 检查读数及扰动工况。[test_icp.py](sensors/tests/test_icp.py) 保留独立测试入口。 |

## 2. 已实现的定位流程与实测结果

车顶雷达在离地 1.125 m 的水平截面上每隔 1° 发出一条射线。示教时，把 274 帧扫描转换到地图坐标系，将 36,949 个有效回波按 5 cm 网格下采样，保存为 674 点的[参考地图](sensors/results/reference_map.npy)。复驶时，以 100 Hz 读取六轮转速、前轮转向角和车体角速度来预测位姿，再以 10 Hz 用 ICP 将实时点云与地图对齐。输出为地图系下后四轮中心地面投影点的平面位置和航向角。

正式车按预设路线依次左转 90°、右转 60°、左转 45°。在含初始偏差、12 帧失配和 8 帧缺失的平地复驶中，纯里程计的位置均方根误差为 0.771 m，联合定位为 0.00574 m，联合定位航向均方根误差为 0.0248°。这些数据用于评价传感器定位精度。MPC 控制车辆受扰后回到路线的效果留待联合实验验证。[验收图](sensors/results/formal_sensor_validation.png) · [实测汇总](sensors/results/summary.json)

## 3. 第六章逐项完成情况

勾选项已有本地验收证据，空框项列出已有准备和仍需完成的动作。

### P0　必须完成（11/12）

- [x] **P0-01 确定本项目的传感器配置及用途。** 四类传感器用途及安装位。 [README.md](sensors/README.md) · [mounts.xml](sensors/mounts.xml) · [config.yaml](sensors/config.yaml) · [results/mounts.png](sensors/results/mounts.png)
- [x] **P0-02 建立独立的传感器测试场景。** 平地、岩障及三次转弯的独立场景。 [tests/formal_route.py](sensors/tests/formal_route.py) · [tests/model/rover.xml](sensors/tests/model/rover.xml) · [results/scene_and_scan.png](sensors/results/scene_and_scan.png)
- [x] **P0-03 实现二维 LiDAR 射线扫描。** 360 条水平射线。高箱前向距离 2.02 m。 [lidar.py](sensors/lidar.py) · [tests/run_acceptance.py](sensors/tests/run_acceptance.py) · [results/summary.json](sensors/results/summary.json)
- [x] **P0-04 实现二维点云生成及可视化。** CSV 保存静态高低箱实验的单帧 XY。图中展示路线起点扫描。 [lidar.py](sensors/lidar.py) · [results/static_lidar_points.csv](sensors/results/static_lidar_points.csv) · [results/scene_and_scan.png](sensors/results/scene_and_scan.png)
- [x] **P0-05 实现 IMU 加速度及角速度读取。** 三轴比力和角速度。静止 az 约 +1.62 m/s²。 [imu.xml](sensors/imu.xml) · [readings.py](sensors/readings.py) · [results/raw_sensors_100hz.csv](sensors/results/raw_sensors_100hz.csv)
- [x] **P0-06 实现六个车轮的编码器数据读取。** 六轮关节转角与角速度，列名后缀 rad、rad_s。 [readings.py](sensors/readings.py) · [results/raw_sensors_100hz.csv](sensors/results/raw_sensors_100hz.csv)
- [x] **P0-07 实现基本的二维里程计位姿推算。** 对照里程计和仿真真值。 [odometry.py](sensors/odometry.py) · [results/odometry_comparison.png](sensors/results/odometry_comparison.png)
- [x] **P0-08 实现二维点云坐标变换及累积建图。** 多帧变换到地图系，5 cm 网格取质心。 [mapping.py](sensors/mapping.py) · [results/reference_map.npy](sensors/results/reference_map.npy)
- [x] **P0-09 实现独立运行的二维 ICP 配准算法。** 可单独运行，验证已知刚体变换、部分重叠及失败回退。 [icp.py](sensors/icp.py) · [tests/test_icp.py](sensors/tests/test_icp.py)
- [x] **P0-10 完成 ICP 配准前后对比实验。** 首帧配准前后控制点位置误差约 0.3342 m、0.00467 m。 [results/formal_sensor_validation.png](sensors/results/formal_sensor_validation.png) · [results/lidar_10hz.csv](sensors/results/lidar_10hz.csv)
- [x] **P0-11 提供各模块的输入、输出及使用说明。** 模块调用、单位、坐标系、依赖、测试命令。 [README.md](sensors/README.md) · [requirements.txt](sensors/requirements.txt)
- [ ] **P0-12 将代码及必要测试文件提交至 GitHub 功能分支。** 待本人检查汇总后提交功能分支。本地包已备好。 [README.md](sensors/README.md)

### P1　本周尽量完成（5/7）

- [x] **P1-01 利用 MuJoCo 车辆实际扫描数据建立参考点云地图。** 274 帧示教，36,949 个点下采样到 674 点。 [mapping.py](sensors/mapping.py) · [results/reference_map.npy](sensors/results/reference_map.npy) · [results/summary.json](sensors/results/summary.json)
- [x] **P1-02 利用里程计预测结果作为 ICP 配准初值。** 同时间戳的轮速和 IMU 预测给 ICP 提供初值。 [localization.py](sensors/localization.py) · [results/lidar_10hz.csv](sensors/results/lidar_10hz.csv)
- [x] **P1-03 实现里程计与 ICP 的初步联合定位。** 100 Hz 预测和 10 Hz 地图修正。 [localization.py](sensors/localization.py) · [results/poses_100hz.csv](sensors/results/poses_100hz.csv)
- [x] **P1-04 实现配准质量评价及失败处理。** 254 帧接受、12 帧拒绝、8 帧缺失。异常期间保持预测。 [icp.py](sensors/icp.py) · [localization.py](sensors/localization.py) · [results/lidar_10hz.csv](sensors/results/lidar_10hz.csv)
- [x] **P1-05 输出车辆真实位姿与估计位姿的误差曲线。** 轨迹、位置和航向误差曲线。 [results/odometry_comparison.png](sensors/results/odometry_comparison.png) · [results/formal_sensor_validation.png](sensors/results/formal_sensor_validation.png)
- [ ] **P1-06 与机械负责人确定正式传感器安装位置。** 待 B 确认。本地已核对正式车外参和扫描高度。 [config.yaml](sensors/config.yaml) · [mounts.xml](sensors/mounts.xml) · [results/mounts.png](sensors/results/mounts.png)
- [ ] **P1-07 与控制负责人确认统一定位输出接口。** 待 D 确认地图系、控制点、时间戳、单位及输出字段。 [localization.py](sensors/localization.py) · [README.md](sensors/README.md) · [results/poses_100hz.csv](sensors/results/poses_100hz.csv)

### P2　后续完善（6/7）

- [x] **P2-01 接入正式 SolidWorks 转换后的 MJCF 模型。** 正式 MJCF 与五个 STL 用于复验。 [tests/model/rover.xml](sensors/tests/model/rover.xml) · [tests/model/assets/](sensors/tests/model/assets/) · [tests/formal_route.py](sensors/tests/formal_route.py)
- [x] **P2-02 接入前轮转向角编码器。** steer_l_rad、steer_r_rad 为实测转向角。 [readings.py](sensors/readings.py) · [results/raw_sensors_100hz.csv](sensors/results/raw_sensors_100hz.csv)
- [x] **P2-03 根据正式车辆尺寸完善里程计模型。** 按正式轮径、六轮位置和前轮转向角计算。 [odometry.py](sensors/odometry.py) · [config.yaml](sensors/config.yaml)
- [x] **P2-04 增加适量传感器噪声及零偏。** 陀螺仪含 Z 轴常值零偏，雷达与轮速加入噪声。 [tests/evidence.py](sensors/tests/evidence.py) · [results/robustness.json](sensors/results/robustness.json)
- [x] **P2-05 优化点云下采样及 ICP 运行效率。** 5 cm 网格压缩地图。map_benchmark 对同 5 帧比较耗时与误差。 [mapping.py](sensors/mapping.py) · [icp.py](sensors/icp.py) · [results/robustness.json](sensors/results/robustness.json)
- [x] **P2-06 测试不同位置及航向扰动下的定位性能。** 10 个位置、3 组初值偏差，共 30 次配准通过。 [tests/evidence.py](sensors/tests/evidence.py) · [results/perturbations.csv](sensors/results/perturbations.csv)
- [ ] **P2-07 与控制负责人共同完成定位与 MPC 回轨实验。** 待与 D 联合完成受扰回轨实验。所列文件提供定位接口。 [localization.py](sensors/localization.py) · [README.md](sensors/README.md)
