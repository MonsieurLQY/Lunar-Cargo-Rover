# 开源月面仿真项目调研

> 负责：环境仿真负责人 E ｜ 目的：了解已有项目如何构建月面环境、是否存在可直接复用的三维模型/纹理/地形素材
> 调研方式：GitHub / 官方项目页 / 论文 / 官方文档检索。本机网络无法直连 GitHub，部分仓库细节来自搜索摘要，
> 已在表中标注“待人工复核”；具体文件名与许可条款请以仓库原文为准。
> 说明：本项目**不要求复现**这些项目，也不要求安装 Gazebo / Isaac Sim / Unreal Engine。

---

## 0. 总体结论

四个代表性项目可以分为两类：

* **真实地形路线**：Space ROS `lunar_terrain` 用 NASA **LOLA DEM**（月球南极 Shackleton 附近）生成世界，
  `space_robotics_gz_envs` 用 **Blender 程序化生成**坑洼地形与岩石并自动导出 SDF；
  它们追求“真实起伏”，与本项目“**水平地面 + 平面碰撞**”的要求相反。
* **素材路线**：`coppeliasim_lunar_terrain` 直接提供**可导入的岩石 STL 集合**与 NASA 月壤纹理，
  许可为 CC BY；`MoonSim` 用射线追踪/扩散模型生成逼真月面纹理与 64 个地形 mesh，但属论文项目、资产未确认公开。

本周共调研 **7 个项目**：下面 4 个来自网络检索，另 3 个（AsterLab / RILLE / HelionX）是下载到本地逐文件复核的，见 §7。

对本项目的启示很直接：**只取素材，不取平台**。我们已经有 CC0 的岩石与月壤纹理（Poly Haven），
这些项目更适合用来对照“别人的岩石怎么摆、纹理怎么做、光照怎么设”，而不是照搬其工程。

---

## 1. AndrejOrsula / space_robotics_gz_envs

| 信息 | 内容 |
| --- | --- |
| 项目名称 | Space Robotics Gazebo Environments |
| 项目地址 | <https://github.com/AndrejOrsula/space_robotics_gz_envs> |
| 仿真平台 | Gazebo（SDF 世界）；Blender 作为离线资产生产工具 |
| 主要特点 | 所有资产由 Blender 程序化生成并自动导出为 SDF；生成管线在子模块 `srb_assets` 中。地形以平面为基准、经程序化噪声位移形成撞击坑，岩石由 Blender Geometry Nodes 生成、烘焙 PBR 后由 Python 脚本导出（[README](https://github.com/AndrejOrsula/space_robotics_gz_envs)、[作者博士论文](https://andrejorsula.github.io/phd_thesis/thesis_AndrejOrsula.pdf)）|
| 可复用资源 | 程序化地形/岩石的生成脚本与 SDF 模型；具体文件名**待人工复核**；同源素材库 [`srb_assets`](https://github.com/AndrejOrsula/srb_assets) 以 CC0 发布 |
| 使用许可 | 代码 MIT 或 Apache-2.0 双许可；程序化管线产物与贡献者资产为 CC0 1.0，少量第三方资产需按 attributions 署名；允许修改与再分发 |
| 推荐程度 | **中**：CC0 网格可转 OBJ/STL 进 MuJoCo，但 Gazebo/SDF 工作流不能直接复用 |

---

## 2. Space ROS / lunar_terrain（`space-ros/demos`）

| 信息 | 内容 |
| --- | --- |
| 项目名称 | Space ROS Lunar Terrain Demo（`lunar_terrain` 包） |
| 项目地址 | <https://github.com/space-ros/demos/tree/main/lunar_terrain> |
| 仿真平台 | Gazebo Sim + Space ROS（ROS 2），以 world SDF 组织场景 |
| 主要特点 | 包含 world SDF、**DEM 文件、月面纹理**及纹理制作工具；地形使用 LOLA DEM，模拟南极 Shackleton 陨石坑附近区域，并按星历数据驱动太阳动态光照；`display.launch.py` 默认只启动 Gazebo、不生成 rover（[提交说明](https://github.com/space-ros/demos/commit/01e9881dd6a7171b79e1bb23d630f69360637a43)）|
| 可复用资源 | DEM 高度场、月面纹理、world SDF；具体 DEM 分辨率与文件名**待人工复核** |
| 使用许可 | 仓库 Apache-2.0（2024 年加入 LICENSE），允许修改与再分发，需保留版权与许可声明；DEM 源自 NASA LOLA，数据条款**待确认** |
| 推荐程度 | **低**：真实 DEM 起伏地形与本项目“水平地面”设定相反，Gazebo 资产转换成本高；纹理与光照做法可借鉴 |

---

## 3. MoonSim（MuJoCo + Unreal Engine 5）

| 信息 | 内容 |
| --- | --- |
| 项目名称 | MoonSim: A Photorealistic Lunar Environment Simulator |
| 项目地址 | <https://anonymousi079j.github.io/moonsim/> |
| 仿真平台 | **MuJoCo（物理）+ Unreal Engine 5（渲染）** 混合框架 |
| 主要特点 | 构建含 **64 个地形 mesh** 的 geometry bank；用扩散模型从真实月面影像与物理材质合成纹理库；MuJoCo 负责物理，UE5 提供光照与照片级渲染，支持 locomotion / navigation 任务（[项目页](https://anonymousi079j.github.io/moonsim/)）|
| 可复用资源 | 64 个地形 mesh 与纹理库，是否公开发布**待确认** |
| 使用许可 | **待确认**：项目页为匿名评审版，作者主页标注 “under review”，未发现公开代码仓库或许可声明（[作者主页](https://koi953215.github.io/)）|
| 推荐程度 | **低**：与本项目同为 MuJoCo，思路（地形 mesh 库 + 纹理库 + 物理与渲染分离）**最有参考价值**，但资产与代码未确认开放、UE5 依赖重 |

---

## 4. drodriguezSRL / coppeliasim_lunar_terrain

| 信息 | 内容 |
| --- | --- |
| 项目名称 | CoppeliaSim Lunar Terrain |
| 项目地址 | <https://github.com/drodriguezSRL/coppeliasim_lunar_terrain> |
| 仿真平台 | CoppeliaSim 场景文件（`.ttt`） |
| 主要特点 | 提供月面地形场景、**岩石集合**与 SpaceIL/IAI Beresheet 着陆器模型；默认场景不含岩石，可通过 *File > Import > Mesh* 导入 `rocks` 文件夹中的多个 STL（[README](https://github.com/drodriguezSRL/coppeliasim_lunar_terrain)）|
| 可复用资源 | `rocks/` 下的岩石 STL、Beresheet 模型、NASA 月壤纹理；具体 STL 文件名**待人工复核** |
| 使用许可 | 岩石（作者 BREXIT）与 Beresheet（IdoPrints）均为 **CC BY**，允许修改与再分发、需署名；月壤纹理来源 NASA；仓库自身 LICENSE **待确认** |
| 推荐程度 | **高**：岩石 STL 许可清晰、可直接转 OBJ 进 MuJoCo，是四个项目中最实用的岩石素材源（本项目因已获得 CC0 素材而未采用，但建议留作备选）|

---

## 5. 汇总对比

| 项目 | 平台 | 地形生成方式 | 可复用素材 | 许可 | 推荐 |
| --- | --- | --- | --- | --- | --- |
| [space_robotics_gz_envs](https://github.com/AndrejOrsula/space_robotics_gz_envs) | Gazebo + Blender | 程序化（噪声位移 + Geometry Nodes） | 地形/岩石 SDF、生成管线 | MIT/Apache-2.0；资产 CC0 | 中 |
| [space-ros lunar_terrain](https://github.com/space-ros/demos/tree/main/lunar_terrain) | Gazebo Sim / Space ROS | 真实 DEM（LOLA，南极） | DEM、月面纹理、world SDF | Apache-2.0；DEM 条款待确认 | 低 |
| [MoonSim](https://anonymousi079j.github.io/moonsim/) | MuJoCo + UE5 | 地形 mesh 库（64 个）+ 纹理合成 | 地形 mesh、纹理库（未确认公开） | 待确认 | 低 |
| [coppeliasim_lunar_terrain](https://github.com/drodriguezSRL/coppeliasim_lunar_terrain) | CoppeliaSim | 手工场景 + 岩石 STL | 岩石 STL、Beresheet、NASA 纹理 | 岩石/模型 CC BY；仓库许可待确认 | 高 |

---

> 说明：上表为网络检索的 4 个项目；另有 **3 个本地下载复核** 的项目（AsterLab / RILLE / HelionX）见 §7，
> 合计调研 7 个项目。

## 6. 对本项目的启示

1. **地形不是重点，素材才是**。除 `lunar_terrain` 用真实 DEM 外，其余三个项目都用“平地 + 程序化/手工摆石”的方式构造场景；
   本项目“水平地面 + 岩石 mesh”的方案与业界常见做法一致，无需引入 DEM。
2. **岩石获取有两条路**：程序化生成（`space_robotics_gz_envs`，许可最干净、可控性好）与 CC BY 扫描模型
   （`coppeliasim_lunar_terrain`）。本项目选择了第三条：**Poly Haven Moon Rock 系列（CC0）**，
   既有真实扫描质感，又无署名负担，是当前最优解。
3. **MuJoCo 场景的可行架构**（参考 MoonSim）：把环境拆成“物理层（平面 + 岩石碰撞体）”与“表现层（纹理、光照、背景）”，
   物理层保持简单稳定，表现层再追求真实感——这正是本项目布局设计的思路。
4. **没有项目提供现成的 2D LiDAR / ICP 定位管线**：这 7 个项目多为视觉导航、运动控制或渲染；
   LiDAR 扫描、ICP 配准与回轨控制需要本组自行实现（属组长/传感器负责人范围）。
5. **落地建议**：以 MuJoCo `plane` + 本项目 7 个 CC0 岩石网格 + 月壤纹理起步，先跑通“平坦地面 + 岩石 + 2D LiDAR 扫描”，
   再考虑远景 skybox 与视觉增强；不引入 Gazebo/UE5 依赖，避免与现有 `sensors/` 模块冲突。

---

## 7. 本地已下载并复核的项目（3 个）

除上面的网络检索，本周还把三个项目 **实际下载到本地逐文件核对**（许可核验到 `LICENSE` / `NOTICE` 原文，
素材核验到具体路径与体积），详细记录见
[`local_projects_review.md`](local_projects_review.md)。摘要如下：

| 项目 | 平台 | 许可（已核验） | 可复用素材 | 推荐 |
| --- | --- | --- | --- | --- |
| [AsterLab](https://github.com/AsterdockSpace/AsterLab) | MuJoCo + 自研控制台 | Apache-2.0（无 NOTICE） | **MJCF 环境写法**：skybox `gridsize="6 1" gridlayout="RLUDFB"`、`<visual><headlight>`、`haze`、平行光 `castshadow`、地面 `texrepeat`/`reflectance`；月面环境是一份 JSON 配置 | 中 |
| [RILLE](https://github.com/leoask2002/RILLE) | MuJoCo（CPU / CUDA-Warp）+ Isaac Sim | MIT；DEM / 正射影像 CC BY 4.0 | **`benchmarks/fixture/` 合成地形瓦片（MIT）与 rover profiles**；地形瓦片 schema、太阳/相机 case、rover 参数映射 | **高** |
| [HelionX](https://github.com/Rimon-Hamo/HelionX)（地址待复核） | Three.js + MuJoCo 3.16 WASM | MIT（代码）；NOTICE 声明 Perseverance 网格来自 NASA/JPL URDF | lunasynth 式月面合成（基底起伏 + 隆起坑缘的陨石坑）；Apollo LM / 夜空 / 砾石素材**许可未标注，不采用** | 低 |

**为什么这三个值得单独复核**：

* AsterLab 与 RILLE 都是 **MuJoCo** 项目，恰好能回答“MuJoCo 里月面环境怎么写”这个本项目最关心的问题——
  前者给出 skybox / headlight / haze / 平行光的 MJCF 写法，后者给出地形瓦片、太阳方位角与 rover profile 的组织方式；
* 三个项目的许可都能核到文件级：AsterLab Apache-2.0、RILLE MIT（DEM 为 CC BY 4.0）、HelionX MIT（素材除外）；
* 同时也要说清**不能拿什么**：AsterLab 的月面贴图是随机种子绘制的占位画面，HelionX 的 Apollo LM 与夜空图片没有来源标注，
  按任务书 6.4 均不进入公共仓库。

**采纳结果**：RILLE 的合成地形瓦片与 rover profiles（MIT）已放入
`environments/assets/reference/riLLE_terrain_demo/`，作为 MJCF 导入烟雾测试与尺度参照；
AsterLab 的参数结构已整理为 [`../design/mjcf_environment_reference.md`](../design/mjcf_environment_reference.md)。

---

## 8. 检索关键词记录

```text
Lunar rover simulation environment
Moon surface simulation
Lunar terrain simulation GitHub
Lunar rover MuJoCo
Lunar rover Gazebo simulation
Lunar surface 3D assets
Moon environment open source
Lunar regolith texture
Lunar rock 3D model
```

实际检索中发现的主要入口：GitHub 仓库（上表 4 个）、Poly Haven（CC0 岩石与月壤素材）、
ambientCG（CC0 碎石材质）、NASA 影像库（真实月面照片与全景）。
Sketchfab 虽资源丰富，但许可需逐个核查，且下载需登录，本周末采用。
