# 月面环境资源库 · environments/

> **第 13 周交付物（环境仿真负责人 E）**
> 真实月面环境调研 · 开源月面仿真项目调研 · 三维岩石网格 · 月壤地表纹理 · 30 m × 20 m 月面场景布局 · 资源清单与许可说明
> 分支：`feature/lunar-environment`（基于 `develop`），不直接提交 `main`

本目录的目标是：**让组长拿到资源后无需再搜索素材，即可直接搭建 MuJoCo 月面仿真场景**（水平地面 + 不规则岩石 + 2D LiDAR 定位 + 偏离回轨实验）。

---

## 0. 交付一览

| 交付物 | 路径 | 说明 |
| --- | --- | --- |
| 三维岩石网格（7 种） | `assets/meshes/rock_01.obj` … `rock_07.obj` | OBJ + MTL + Diffuse 贴图，Z-up、米制，均由 Poly Haven glTF 转换 |
| 岩石原始模型 | `assets/meshes/original/gltf/` | 原始 glTF 包（保留可再导出 STL/FBX/Blender） |
| 岩石预览图 | `assets/meshes/previews/`、`design/mesh_preview_sheet.png` | 每个模型三视角渲染 + 汇总对比图 |
| 月壤纹理（6 种） | `assets/textures/lunar_ground_0*.jpg` 等 | Diffuse 2K（+ Normal/Roughness 1K），可平铺 |
| 补充碎石纹理（2 种） | `assets/textures/lunar_gravel_0*.jpg` | ambientCG CC0，1K，使用前需调灰 |
| 真实月面参考照片（10 张） | `research/lunar_references/` | NASA Apollo 公共领域，附参考要点与汇总图 |
| 真实月面环境调研 | `research/lunar_environment.md` | 月壤颜色/纹理、岩石、光照、地平线、行驶区域 + 参数速查表 |
| 开源项目调研（网络检索 4 个） | `research/open_source_projects.md` | 平台、可复用素材、许可与推荐度 |
| 开源项目调研（本地复核 3 个） | `research/local_projects_review.md` | AsterLab / RILLE / HelionX 逐文件核对与采纳决定 |
| 参考样例（RILLE, MIT） | `assets/reference/riLLE_terrain_demo/` | 2 片合成地形瓦片 + rover profiles，用于 MJCF 导入测试与尺度参照 |
| MJCF 环境参数参考 | `design/mjcf_environment_reference.md` | 环境参数对照表 + 可套用的 MJCF 片段（供组长编写 MJCF 用） |
| 场景俯视布局图 | `design/scene_layout.png` / `.pdf` | 30 × 20 m，含起点、终点、行驶区域、回轨空间、44 块岩石 |
| 可运行 MJCF | `flat.xml`、`rocks.xml`、`scene_rover_lunar.xml` | 与 `models/rover.xml` 拼合的月面场景（机器人 + 地面 + 岩石 + 光照） |
| 岩石结构化布局 | `design/rock_layout.csv` / `.json` | 每块岩石的位置、朝向、缩放、高度、距路径距离，可直接驱动 MJCF |
| LiDAR 高度关系图 | `design/lidar_height_section.png` | 说明岩石高度与车顶 1.125 m / 车尾 0.390 m / 前下 1.070 m 三个扫描面的关系 |
| 资源清单 | `design/asset_catalog.csv` | 28 条资源，含原始尺寸、大小、来源、许可、推荐用途 |
| 来源与许可 | `design/asset_sources.md` | 逐资源记录作者、下载页、许可 |
| 完整性检查 | `design/asset_validation.md` | 网格封闭性、贴图、参考照片解码检查结果 |

---

## 1. 目录结构

```text
environments/
├── README.md                       # 本文件
├── MJCF_INTEGRATION.md             # 与 models/rover.xml 拼场景的说明（含 qpos、参数表）
├── flat.xml                        # rover.xml 已 include：水平地面 + 低太阳角平行光
├── rocks.xml                       # 44 块岩石的 worldbody 片段（可选）
├── scene_rover_lunar.xml           # 自包含完整场景（脚本生成）
├── assets/
│   ├── meshes/
│   │   ├── rock_01.obj  rock_01.mtl
│   │   ├── rock_02.obj  rock_02.mtl
│   │   ├── ...
│   │   ├── rock_07.obj  rock_07.mtl
│   │   ├── textures/               # rock_XX_diff.jpg（OBJ 使用的漫反射贴图）
│   │   ├── previews/               # rock_XX_preview.png（三视角）
│   │   ├── _mesh_stats.json        # 顶点/三角面/包围盒统计
│   │   └── original/gltf/rock_XX/  # 原始 glTF 包（.gltf + .bin + textures/）
│   ├── reference/
│   │   └── riLLE_terrain_demo/      # RILLE 地形瓦片 + rover profiles（MIT，测试用）
│   ├── textures/
│   │   ├── lunar_ground_01..04_diff_2k.jpg
│   │   ├── lunar_dust_01_diff_2k.jpg
│   │   ├── lunar_flat_01_diff_2k.jpg
│   │   ├── lunar_gravel_01..02_diff_1k.jpg
│   │   └── *_norm_1k.jpg / *_roug_1k.jpg   # 可选 PBR 贴图
│   └── backgrounds/                # 可选背景资源（当前为空，见 §9）
├── research/
│   ├── lunar_environment.md        # 真实月面视觉特征调研
│   ├── open_source_projects.md     # 开源月面仿真项目调研（网络检索 4 个）
│   ├── local_projects_review.md    # 本地下载复核的 3 个项目（AsterLab / RILLE / HelionX）
│   └── lunar_references/           # 10 张 NASA 参考照片 + 汇总图 + _references.json
└── design/
    ├── scene_layout.png / .pdf
    ├── lidar_height_section.png
    ├── mesh_preview_sheet.png
    ├── texture_preview_sheet.png
    ├── mjcf_environment_reference.md  # 环境参数对照 + MJCF 片段
    ├── rock_layout.csv / .json
    ├── asset_catalog.csv
    ├── asset_sources.md
    ├── asset_validation.md
    ├── ambientcg_manifest.json
    ├── download_manifest.json
    └── README.md                   # 布局设计说明与 MJCF 使用建议
```

---

## 2. 三维岩石模型

7 个岩石网格全部来自 **Poly Haven 的 Moon Rock 系列（CC0）**，经 `tools/gltf_to_obj.py` 由 glTF 转为 OBJ：
保留 UV 与法线、按 MuJoCo 的 **Z-up** 约定旋转、**单位统一为米**、**未缩放**（原始网格只有 5–25 cm，需在 MJCF 中按需放大）。

| 文件 | 三角面 / 顶点 | 原始尺寸 (mm) | 缩放到 1 m 高 | 场景中的用途 | 许可 |
| --- | ---: | --- | ---: | --- | --- |
| `rock_01.obj` | 18 668 / 10 505 | 212 × 112 × 75 | ×13.3 | 大型漂砾、主定位特征（轮廓复杂） | CC0 |
| `rock_02.obj` | 3 304 / 1 847 | 246 × 251 × 202 | ×5.0 | 大型/中型块状岩石，主定位特征 | CC0 |
| `rock_03.obj` | 5 598 / 3 046 | 112 × 86 × 58 | ×17.2 | 中型片状岩石，辅助定位特征 | CC0 |
| `rock_04.obj` | 7 636 / 4 067 | 120 × 174 × 54 | ×18.6 | 中型缓坡状岩石，辅助定位特征 | CC0 |
| `rock_05.obj` | 9 850 / 5 246 | 72 × 81 × 73 | ×13.6 | 中型块状多面岩石 | CC0 |
| `rock_06.obj` | 6 920 / 3 861 | 86 × 92 × 55 | ×18.2 | 小型岩石 / 碎石群 | CC0 |
| `rock_07.obj` | 6 820 / 3 789 | 97 × 74 × 60 | ×16.6 | 小型岩石 / 碎石群 | CC0 |

* 三角面 3.3k–18.7k，单文件 0.3–1.8 MB；7 个模型合计约 5.5 MB。
* **缩放不要用各向同性的整数倍随手放大**：本项目按“目标高度 ÷ 网格高度”计算缩放（见 `design/rock_layout.csv` 的 `scale_x/y/z`），
  这样每块岩石的实际高度可控，可直接对应 LiDAR 扫描平面。
* `rock_01` 为摄影测量网格，焊接后存在少量内部重叠面（非流形边），**可视化正常**；若用作碰撞体，
  建议用 MuJoCo 凸包（`<geom type="mesh" convex="true">`）或先简化。
* 详细来源、作者与许可见 [`design/asset_sources.md`](design/asset_sources.md)。

---

## 3. 月壤地表纹理

| 文件 | 类型 | 分辨率 | 平铺尺寸 | 实测平均亮度 / 饱和度 | 推荐用途 |
| --- | --- | --- | --- | --- | --- |
| `lunar_ground_02_diff_2k.jpg` | 粗糙月壤 | 2048² | 3.1 m | 121 / 0.13 | **默认地面**（颗粒感最强） |
| `lunar_ground_01_diff_2k.jpg` | 平坦月壤 | 2048² | 3.1 m | 120 / 0.13 | 主行驶区域基底 |
| `lunar_ground_03_diff_2k.jpg` | 细密月壤 | 2048² | 3.2 m | 130 / 0.12 | 备选（偏亮，近景细节好） |
| `lunar_ground_04_diff_2k.jpg` | 灰褐色月壤 | 2048² | 3.2 m | 132 / 0.12 | 备选（色调偏暖，可做分区差异） |
| `lunar_dust_01_diff_2k.jpg` | 月尘 / 浮土 | 2048² | 0.37 m | 121 / 0.13 | 小范围细节层（脚印、尘土区） |
| `lunar_flat_01_diff_2k.jpg` | 极平坦月壤 | 2048² | 0.37 m | 131 / 0.13 | 远景/大范围地面 |
| `lunar_gravel_01_diff_1k.jpg` | 灰色细碎石 | 1024² | 1.6 m | 107 / 0.06 | 碎石细节层（**需降饱和后使用**） |
| `lunar_gravel_02_diff_1k.jpg` | 浅色砾石 | 1024² | 1.5 m | 150 / 0.16 | 砾石密集区细节层（**需调灰压暗**） |

* Poly Haven 的 6 张纹理均附带 1K Normal / Roughness（`*_norm_1k.jpg`、`*_roug_1k.jpg`），可选使用；
  本项目不需要位移贴图生成起伏地面。
* 实测平均饱和度仅 0.12–0.14、色相略偏暖（RGB≈127/120/110），与真实月海月壤“深灰略褐”一致；
  真实反照率 0.07–0.13，**渲染时 base color 建议按反照率给值，不要照抄照片亮度**（见 `research/lunar_environment.md`）。
* ambientCG 的两张碎石纹理原始色调偏亮偏暖，仅作为“带细碎石月壤”的补充，建议在材质里降低饱和度并压暗后再用。

---

## 4. 月面场景布局（30 m × 20 m）

| 参数 | 取值 |
| --- | --- |
| 场景范围 | 30 m (X) × 20 m (Y)，水平地面 Z = 0（**物理碰撞面为平面，不作起伏**） |
| 机器人 | 按 `models/rover.xml`：车体 **1.72 × 1.11 × 1.04 m**，装载包络 **1.79 × 1.57 × 1.12 m**，轮半径 0.22 m、6 轮、轴距 1.30 m |
| 机器人起点 S | (3.0, 10.0)，yaw = 0°（车头 +X）；`rover_pose` 地址 0、货舱 `cargo_pose` 地址 **15**（不是紧接 rover，见 MJCF_INTEGRATION §3-B） |
| 货运终点 G | (27.0, 10.0)，交付区半径 2 m |
| 标准行驶路线 | 通过 5 个航点的平滑曲线，长度 ≈ 24.6 m；标准行驶区域半宽 1.5 m |
| 回轨实验空间 | 路径中心线两侧各 3.2 m 净空（可横向偏离 2 m 以上并回轨） |
| 岩石 | 44 块（大型 10：1.30–2.00 m / 中型 16：0.50–0.90 m / 小型 18：0.12–0.24 m）+ 碎石群 61 颗 |
| 岩石最小侧向距离 | 4.2 m 以上，不阻挡标准路线（起点处与车体包络净距 ≥ 0.25 m） |
| 可被车顶 1.125 m 扫描面探测 | **10 块**（大型，导航 LiDAR 的 ICP 主特征） |
| 可被车尾 0.390 m 扫描面探测 | **26 块**（大型 + 中型） |

* 俯视布局图：[`design/scene_layout.png`](design/scene_layout.png)（同时提供 `.pdf`，可直接打印）。
* 逐块岩石参数：[`design/rock_layout.csv`](design/rock_layout.csv)。字段：
  `rock_id, mesh, type, role, x_m, y_m, yaw_deg, scale_x, scale_y, scale_z, height_m, footprint_radius_m, dist_to_path_m, lidar_roof_1p125m_hit, lidar_rear_0p39m_hit`
  —— 可直接写脚本批量生成 MJCF 的 `<body>/<geom>` 列表。
* 设计规则、坐标约定与 MJCF 生成建议：[`design/README.md`](design/README.md)。
* 岩石高度与扫描面关系图：[`design/lidar_height_section.png`](design/lidar_height_section.png)。

---

## 5. 在 MuJoCo 中导入（已与 `models/rover.xml` 对齐）

本目录直接提供三个可用的 MJCF 文件（详见 [`MJCF_INTEGRATION.md`](MJCF_INTEGRATION.md)）：

| 文件 | 用途 |
| --- | --- |
| `flat.xml` | `models/rover.xml` 已经 `<include file="../environments/flat.xml"/>`，放进去即可跑水平月面 + 低太阳角平行光 |
| `rocks.xml` | 44 块岩石的 `<body>/<geom>` 片段（需在 asset 中注册 7 个岩石网格） |
| `scene_rover_lunar.xml` | 自包含完整场景（机器人 + 传感器 site + 月壤地面 + 44 块岩石 + 太阳 + 纯黑天空），直接仿真 |
| `scene_physics_check.xml` | 同上但去掉机器人外观 STL（用于无 `models/assets` 时的物理/LiDAR 验证，已实测通过） |
| `tools/open_scene.ps1` / `.bat` | 一键打开查看器（自动选场景、自动设 `_deps`），用法见 [`docs/如何打开MuJoCo场景.md`](../docs/如何打开MuJoCo场景.md) |

```bash
# 手动打开查看器（Windows 一键）：tools\open_scene.bat
python -m mujoco.viewer --mjcf=environments/scene_rover_lunar.xml
python tools/validate_scene_mujoco.py     # 运行时验证（见 design/mujoco_validation.md）
python tools/build_scene_xml.py --rover models/rover.xml --mounts sensors/mounts.xml   # 机械模型更新后重生成
python tools/check_scene_xml.py                                                        # 结构检查
```

环境参数的完整对照（天空盒 / headlight / haze / 平行太阳光 / 摩擦 / 纹理平铺）见
[`design/mjcf_environment_reference.md`](design/mjcf_environment_reference.md)；下面是独立最小示例。

```xml
<mujoco model="lunar_scene">
  <compiler meshdir="assets/meshes" texturedir="assets/meshes/textures"/>

  <asset>
    <!-- 地面：月壤纹理平铺（texrepeat 根据地面尺寸/纹理平铺尺寸设置） -->
    <texture name="regolith" type="2d" file="../assets/textures/lunar_ground_02_diff_2k.jpg"/>
    <material name="regolith_mat" texture="regolith" texrepeat="8 6" reflectance="0.05"/>

    <!-- 岩石：OBJ 已是 Z-up、米制；scale 取 rock_layout.csv 的 scale_x/y/z -->
    <mesh name="rock_02" file="rock_02.obj" scale="5.0 5.0 5.0"/>
    <texture name="rock02_tex" type="2d" file="../assets/meshes/textures/rock_02_diff.jpg"/>
    <material name="rock02_mat" texture="rock02_tex" specular="0.05" shininess="0.05"/>
  </asset>

  <worldbody>
    <!-- 水平月面：摩擦参考 sensors/config.yaml 的 tire_ground_friction -->
    <geom name="ground" type="plane" size="15 10 0.1" material="regolith_mat"
          friction="1.3 0.005 0.0001"/>

    <!-- 例：布局图 R02 → 位置/朝向/缩放直接来自 design/rock_layout.csv -->
    <body name="rock_R02" pos="14.62 4.31 0" euler="0 0 147.3">
      <geom type="mesh" mesh="rock_02" material="rock02_mat"
            contype="1" conaffinity="1" friction="0.9 0.005 0.0001"/>
    </body>
  </worldbody>
</mujoco>
```

注意事项：

1. **轴向**：OBJ 已按 Z-up 导出（glTF 的 Y-up 已转换）。若使用的导入工具把 OBJ 当作 Y-up，岩石会“躺倒”，
   此时在 `<mesh>` 上加 `euler="-90 0 0"` 即可；请以实际加载结果为准。
2. **单位**：OBJ 顶点单位为米；`scale` 会再乘一次，取值见 `rock_layout.csv`（岩石网格为 Z-up，无需再旋转）。
3. **碰撞**：MuJoCo 对 `type="mesh"` 的 geom 默认使用凸包做碰撞，不需要额外的 `convex` 属性；
   小型岩石（< 0.25 m）可以只保留可视化、不设碰撞体。
4. **纹理路径**：`compiler` 的 `texturedir` / `meshdir` 均为相对 MJCF 文件目录。
5. **光照**：建议单方向低太阳角平行光（10°–15°）+ 无环境雾，天空纯黑，详见调研文档。

---

## 6. 调研文档

* [`research/lunar_environment.md`](research/lunar_environment.md)：月壤颜色与反照率、表面纹理、岩石尺寸分布、光照与阴影、地平线距离、月球车行驶区域；
  含“月面视觉参数速查表”（12 项）与 10 张 NASA 参考照片的逐张设计要点。
* [`research/open_source_projects.md`](research/open_source_projects.md)：`space_robotics_gz_envs`、Space ROS `lunar_terrain`、`MoonSim`、`coppeliasim_lunar_terrain`
  四个网络检索项目的平台、场景实现方式、可复用素材、许可与推荐度，以及对本项目的 5 条启示。
* [`research/local_projects_review.md`](research/local_projects_review.md)：**本地下载逐文件复核**的三个项目——
  AsterLab（Apache-2.0，MuJoCo 的 skybox/headlight/平行光写法）、RILLE（MIT，MuJoCo 月面地形瓦片 + rover profile）、
  HelionX（MIT，Three.js + MuJoCo WASM 的月面驾驶训练器），含“采用 / 不采用”的逐项理由。

---

## 7. 许可与署名

| 平台 | 许可 | 修改 | 再分发 | 署名 |
| --- | --- | --- | --- | --- |
| Poly Haven | CC0 1.0 | 允许 | 允许 | 无强制要求（建议注明） |
| ambientCG | CC0 1.0 | 允许 | 允许 | 无强制要求（建议注明） |
| NASA Image Library | 公共领域 | 允许 | 允许 | 建议注明 “NASA” |
| RILLE（参考样例） | MIT | 允许 | 允许 | 需保留版权与许可声明 |

建议在 README / 报告中保留以下署名：

```text
Lunar rock meshes and regolith textures: Poly Haven (https://polyhaven.com/), CC0 1.0.
Gravel ground reference textures: ambientCG (https://ambientcg.com/), CC0 1.0.
Lunar surface reference photographs: NASA Apollo Program, public domain.
Reference terrain tiles and rover profiles: RILLE (https://github.com/leoask2002/RILLE), MIT.
```

未使用任何来源不明、禁止再分发或许可不清的素材；Sketchfab 等平台的资源本次未采用（许可核查成本高）。

---

## 8. 体积构成与体积控制

| 部分 | 体积 | 说明 |
| --- | ---: | --- |
| `assets/meshes/*.obj` + MTL + 贴图 | ≈ 8 MB | 7 个 OBJ（0.3–1.8 MB）与 7 张 1K 漫反射贴图 |
| `assets/meshes/original/gltf/` | ≈ 12 MB | 原始 glTF 包（可再导出 STL/FBX/Blender） |
| `assets/textures/` | ≈ 20.5 MB | 6 张 2K Diffuse + 1K Normal/Rough + 2 张 1K 碎石 + 场景用 PNG |
| `research/lunar_references/` | ≈ 4.6 MB | 10 张 1600 px 参考照片 |
| `design/` | ≈ 5 MB | 布局图、预览图、清单 |
| `assets/reference/riLLE_terrain_demo/` | ≈ 0.3 MB | RILLE 2 片合成地形瓦片 + rover profiles（MIT，测试用） |
| **合计** | **≈ 55 MB** | 未下载 4K/8K 纹理，未上传整包素材库 |

如需进一步瘦身：删除 `assets/meshes/original/gltf/*/textures/`（保留 `.gltf` + `.bin` 仍可再导出网格），
或删除不建议使用的 `*_norm_1k.jpg`。

---

## 9. 待确认事项 / 后续工作（需要组长与传感器负责人协助）

| 事项 | 现状 | 需要谁 |
| --- | --- | --- |
| LiDAR 安装高度确认 | 已按 `models/rover.xml` + `sensors/mounts.xml`：车顶 1.125 m、车尾 0.390 m、前下 1.070 m；岩石分级已对齐 | 传感器负责人复核 |
| 运行时验证 | MuJoCo 3.17.0 编译/静置/直线行驶/LiDAR 射线全部通过（`design/mujoco_validation.md`）；完整场景待补 `models/assets/*.stl` 后复跑 | 组长 |
| 场景尺寸/比例 | 暂定 30 × 20 m，岩石按 0.42–1.55 m 高度分层 | 组长按机器人尺寸确认 |
| MJCF 编写与网格导入 | 本周不提供 MJCF；OBJ 已就绪，`rock_layout.csv` 可直接生成 | 组长 |
| 物理参数 | 建议地面 `friction="1.3 0.005 0.0001"`（与 `sensors/config.yaml` 一致） | 组长 |
| 远景山体 / 地平线背景 | `assets/backgrounds/` 暂空；调研文档给出实现建议（黑色天空 + 灰色山脊剪影） | 本周 P1，可下周补 |
| 场景布局微调 | 布局生成脚本可复现（种子 20261313），改参数即可重排 | 组长 + E |

---

## 10. 复现与工具链

所有资源与图件均由 `tools/` 下的脚本生成，可完整复现（Windows + Python 3.13+，依赖 numpy / Pillow）：

| 脚本 | 作用 |
| --- | --- |
| `tools/download_polyhaven.py` | 按清单下载 Poly Haven glTF 包与纹理，生成 `design/download_manifest.json` |
| `tools/download_ambientcg.py` | 下载 2 张 ambientCG 碎石纹理（1K Diffuse） |
| `tools/gltf_to_obj.py` | glTF → OBJ/MTL（Z-up、米制），生成 `_mesh_stats.json` |
| `tools/render_assets.py` | 岩石三视角预览、接触表、纹理细节图 |
| `tools/fetch_nasa_refs.py` | 下载 NASA 参考照片并压缩到 1600 px |
| `tools/build_reference_sheet.py` | 选取 10 张参考照片并生成带说明的汇总图 |
| `tools/make_scene_layout.py` | 生成 30 × 20 m 布局图、`rock_layout.csv/.json`（种子固定） |
| `tools/make_lidar_figure.py` | 生成 LiDAR 高度剖面示意图 |
| `tools/make_catalog.py` | 资源校验 + 生成 `asset_catalog.csv`、`asset_sources.md`、`asset_validation.md` |
