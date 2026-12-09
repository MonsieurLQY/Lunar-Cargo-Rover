# 场景 MJCF 集成说明（按 `models/rover.xml` 配置）

> 负责：环境仿真负责人 E ｜ 机器人参数来源：`models/rover.xml` + `parameters.yaml` + `sensors/mounts.xml`
> 本文件说明**环境资源如何与组长的机械模型拼成一个可运行场景**，以及本周围绕该模型做了哪些参数对齐。

---

## 1. 从 `models/rover.xml` 读到的关键参数（已据此配置环境）

| 项目 | 数值 | 来源 |
| --- | --- | --- |
| 坐标系 | +X 前进、+Y 左、+Z 上；地面 Z = 0 | `README.md` §2 |
| 车体原点初始位姿 | `(0, 0, 0.320)` m，`rover_pose` freejoint | `rover.xml` L34 |
| 车体结构尺寸 | 长 **1.720** m（−0.820…+0.900）、宽 **1.110** m（±0.555）、高 **1.040** m（驾驶舱顶） | `parameters.yaml` §3.1 |
| 装载包络 | **1.790 × 1.570 × 1.120** m（含后 LiDAR、货舱支腿脚垫、货舱顶） | 同上 |
| 轮系 | 6 轮，半径 **0.220** m、宽 0.150 m；半轮距 **0.480** m；轴距位置 **+0.650 / −0.100 / −0.650** m | `rover.xml` L59–115 |
| 前轮转向 | 2 个独立转向关节，范围 **±35°**（±0.610865 rad） | `rover.xml` L60 |
| 质量 | 车体碰撞体 24+8+10+4+1+1 = 48 kg；转向节 1.2×2；车轮 3.0×6；货舱 20 kg；支腿 0.8+0.4 ×4 | `rover.xml` L41–163 |
| 轮胎–地面摩擦 | `1.3 0.005 0.0001` | `rover.xml` L69 |
| 重力 / 步长 | `0 0 -1.62` m/s² / 0.002 s / `implicitfast` | `rover.xml` L2–3 |
| **车顶导航 2D LiDAR** | site `lidar_front_top`，车体系 `(0.680, 0, 0.805)` → 地面以上 **Z = 1.125 m**，水平 360° | `sensors/mounts.xml` L3 |
| **车尾 2D LiDAR** | site `lidar_rear`，`(−0.820, 0, 0.070)` → **Z = 0.390 m**，朝 −X 水平 | `mounts.xml` L6 |
| 前下视 LiDAR | site `lidar_front_down`，`(0.780, −0.045, 0.750)` → Z = 1.070 m，**下俯 30°** | `mounts.xml` L5 |
| 相机 / IMU | `camera_front` (0.920, 0, 0.100, fovy 60)、`camera_rear`、`imu_site` | `mounts.xml` L7–9 |

> **对场景的影响（本周已改）**：岩石高度分级从“0.38 m 扫描面”改为按模型的两个水平扫描面设计——
> **大型岩石 1.30–2.00 m**（与车顶 1.125 m 相交，主定位特征，10 块）、
> **中型岩石 0.50–0.90 m**（与车尾 0.390 m 相交，26 块连同大型一起可被低平面扫到）、
> 小型 0.12–0.24 m 仅作视觉装饰。俯视布局图与 `rock_layout.csv` 已按此重新生成。

---

## 2. 交付的三个 MJCF 文件

| 文件 | 内容 | 用途 |
| --- | --- | --- |
| `environments/flat.xml` | 30 × 20 m 水平地面（`material="regolith"`）+ 13° 低太阳角平行光 | **`rover.xml` 已经 include 它**（`<include file="../environments/flat.xml"/>`），放进去即可让机械模型跑在月面平地上 |
| `environments/rocks.xml` | 44 块岩石的 `<body>/<geom>` 片段（不含 asset） | 想保持 `rover.xml` 结构、只加岩石时使用（需先补 asset，见 §3-C） |
| `environments/scene_rover_lunar.xml` | **自包含完整场景**：机器人 + 传感器 site + 月壤地面 + 44 块岩石 + 太阳 + 纯黑天空 + 月壤材质 | 直接打开/仿真（推荐），由脚本生成，机械模型更新后重跑脚本即可 |
| `environments/scene_physics_check.xml` | 同上，但去掉机器人 5 个外观 STL 网格（碰撞/关节/执行器/LiDAR 不变） | 在没有 `models/assets/*.stl` 的机器上做物理与 LiDAR 验证 |

生成命令（在仓库根目录执行）：

```bash
python lunar_environment/tools/build_scene_xml.py --rover models/rover.xml --mounts sensors/mounts.xml
python lunar_environment/tools/check_scene_xml.py
```

---

## 3. 三种使用方式

### A. 只跑平地（最简单）

把 `environments/flat.xml` 放到 `environments/`，`rover.xml` 不用任何改动：

```bash
python -m mujoco.viewer --mjcf=models/rover.xml
```

此时地面是 `rover.xml` 里定义的灰色棋盘格 `regolith` 材质，光照/重力/摩擦已经按月面配置。
如果画面出现雾感，在 `rover.xml` 的 `<visual>` 中加一行 `<rgba haze="0 0 0 1"/>`（完整场景里已设置）。

### B. 用完整月面场景（推荐）

```bash
python -m scripts.run_demo --scene lunar --viewer
```

**本机一键打开**：双击 `tools\open_scene.bat`，或在根目录执行
`powershell -ExecutionPolicy Bypass -File tools\open_scene.ps1`。
脚本会自动选择场景（有 STL 用完整版，没有则用物理验证版）并设置 `_deps` 的
`PYTHONPATH`；详细操作与检查清单见 [`docs/如何打开MuJoCo场景.md`](../docs/如何打开MuJoCo场景.md)。

`scene_rover_lunar.xml` 已内联 `sensors/mounts.xml` 与 `sensors/imu.xml`，不依赖外部 include；
机器人 STL 网格仍引用 `../../models/assets/*.stl`（仓库根目录下的机械外观网格），岩石与纹理引用 `environments/assets/`。

启动位姿（布局图的起点 `S = (3.0, 10.0)`）。**注意 qpos 顺序不是“rover 后紧跟 cargo”**：
MuJoCo 按模型树顺序排列关节，本场景实际为
`rover_pose(0–6) → 2 个转向(7–8) → 6 个车轮(9–14) → cargo_pose(15–21) → 4 条支腿(22–25)`。
因此请按关节名取地址，不要硬编码下标：

```python
import mujoco
model = mujoco.MjModel.from_xml_path("environments/scene_rover_lunar.xml")
data = mujoco.MjData(model)

def free_qpos(name):
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    return int(model.jnt_qposadr[jid])

a = free_qpos("rover_pose")          # = 0
data.qpos[a:a + 3] = [3.0, 10.0, 0.32]
data.qpos[a + 3:a + 7] = [1, 0, 0, 0]        # w x y z, yaw = 0
b = free_qpos("cargo_pose")          # = 15
data.qpos[b:b + 3] = [2.75, 10.0, 0.78]
data.qpos[b + 3:b + 7] = [1, 0, 0, 0]
mujoco.mj_forward(model, data)
```

### C. 手工合并（保持 `rover.xml` 为唯一机器人源）

1. 把下面这段粘到 `rover.xml` 的 `<asset>` 末尾：

```xml
<texture name="regolith_tex" type="2d" file="../environments/assets/textures/lunar_ground_02_diff_2k.jpg"/>
<material name="regolith" texture="regolith_tex" texrepeat="8 6" texuniform="false"
          reflectance="0.03" specular="0.02" shininess="0.02"/>
<texture name="sky" type="skybox" builtin="flat" rgb1="0 0 0" rgb2="0 0 0" width="16" height="16"/>
<mesh name="rock_01" file="../environments/assets/meshes/rock_01.obj"/>
<mesh name="rock_02" file="../environments/assets/meshes/rock_02.obj"/>
<mesh name="rock_03" file="../environments/assets/meshes/rock_03.obj"/>
<mesh name="rock_04" file="../environments/assets/meshes/rock_04.obj"/>
<mesh name="rock_05" file="../environments/assets/meshes/rock_05.obj"/>
<mesh name="rock_06" file="../environments/assets/meshes/rock_06.obj"/>
<mesh name="rock_07" file="../environments/assets/meshes/rock_07.obj"/>
<texture name="rock_01_tex" type="2d" file="../environments/assets/meshes/textures/rock_01_diff.jpg"/>
<!-- … rock_02…07 同理 … -->
```

2. 在 `<worldbody>` 中 `flat.xml` 的 include 后面加一行（岩石的 asset 片段用 `rocks_assets.xml`）：

```xml
<include file="../environments/rocks.xml"/>
```

3. 删除或替换原有 `<texture name="lunar_ground" .../>`、`<material name="regolith" .../>`，避免重名。

---

## 4. 场景与岩石参数如何对应

当前演示在车头正前方的 `(15.0, 10.0) m` 新增大岩石 `R45`，高度约 1.90 m，高过车顶 LiDAR 的 1.125 m 扫描面。原布局的走廊净空不适用于这块演示障碍。

| 设计值 | 场景中的体现 |
| --- | --- |
| 30 × 20 m 水平地面 | `<geom name="ground" type="plane" size="15 10 0.1">`，摩擦 `1.3 0.005 0.0001` |
| 起点 (3.0, 10.0) | §3-B 的 `qpos` 赋值，布局图标注同值 |
| 岩石 44 块 | `rocks.xml`/`scene_rover_lunar.xml` 中 44 个 `<body name="rock_Rxx">`，位置/朝向/缩放来自 `design/rock_layout.csv` |
| 大型 1.30–2.00 m（10 块） | 与车顶 1.125 m 扫描面相交 → 导航 LiDAR 的 ICP 特征 |
| 中型 0.50–0.90 m（16 块） | 与车尾 0.390 m 扫描面相交 |
| 小型 0.12–0.24 m（18 块） | 低于两个水平扫描面，仅视觉 |
| 距路径中心线 ≥ 4.2 m | 生成时按 `dist_to_path_m` 约束，检查报告见 `design/scene_xml_check.md` |

---

## 5. 检查与已知限制

`python lunar_environment/tools/check_scene_xml.py` 会生成 `design/scene_xml_check.md`（结构级检查：XML 合法、无残留 include、无重名、引用文件存在、起点净距 ≥ 0.25 m）。

**运行时验证**（`tools/validate_scene_mujoco.py`，结果见 [`design/mujoco_validation.md`](design/mujoco_validation.md)）：
在 MuJoCo **3.17.0** 中编译 `scene_physics_check.xml` 并仿真通过：

| 项 | 结果 |
| --- | --- |
| 模型规模 | nbody 59 / ngeom 68 / nmesh 44 / nq **26** / nu **12**（与期望一致） |
| 静置 2 s | 高度 0.320 m → 0.320 m（下沉 < 0.1 mm），roll/pitch ≈ 0°，14 个接触 |
| 直线行驶 5 s（0.3 m/s） | 前进 **1.45 m**（0.29 m/s），横向漂移 < 0.1 cm，航向变化 ≈ 0° |
| LiDAR 射线（360 线） | 车顶 1.125 m：53 / 111 / 94 条命中（起点/中段/终点前），最近 4.35–5.84 m；车尾 0.390 m：78 / 146 / 109 条命中，最近 4.41–4.74 m |

**仍然限制**：

* 环境组交付报告验证了 `scene_physics_check.xml`。当前仓库已提供 STL，完整场景也已通过编译、直行与货舱锁定检查；
* 本机 MuJoCo wheel 未提供 `Renderer`（无 OpenGL），**离屏渲染不可用**，画面请在桌面端 `mujoco.viewer` 中查看；
* MuJoCo 3.17 的 wheel 只接受 PNG 纹理（JPEG 报 `unsupported content type`），所以场景纹理是
  `assets/textures/png/` 与 `assets/meshes/textures/png/` 下的 PNG（由 `tools/prepare_mujoco_textures.py` 生成）。

在装有完整模型与 MuJoCo 的机器上：

```bash
python -m scripts.run_demo --scene lunar --viewer
```

若报 `unknown attribute` / `expecting element`，优先检查 MuJoCo 版本（建议 ≥ 3.1）与 `<visual>` 子元素顺序。
