# 本地复核：三个已下载开源项目（AsterLab / RILLE / HelionX）

> 负责：环境仿真负责人 E ｜ 复核日期：2026-12-08
> 与 `open_source_projects.md` 的区别：那份文档基于 **网络检索**（GitHub 直连受限，部分细节只能标注“待人工复核”）；
> 本文件是 **把三个项目实际下载到本地后逐文件核对** 的结果——许可核验到 `LICENSE` / `NOTICE` / `THIRD_PARTY_NOTICES` 原文，
> 可复用素材核验到具体路径与文件大小，并给出“采用 / 不采用”的判断。

---

## 0. 复核结论

| 项目 | 平台 | 许可（已核验） | 与本项目的关系 | 采用情况 |
| --- | --- | --- | --- | --- |
| **AsterLab**（AsterdockSpace） | MuJoCo + 自研控制台 | Apache-2.0（无 NOTICE 文件） | MuJoCo 场景的 **skybox / 平行光 / headlight / 地面 repeat 与 haze** 写法可直接借鉴；其“月面”环境是一份 JSON 配置 | 采纳**参数与 MJCF 写法**（见 `../design/mjcf_environment_reference.md`）；**不采用**其月面图片（自述为占位画面） |
| **RILLE** | MuJoCo（CPU / CUDA-Warp）+ Isaac Sim | MIT（代码与合成地形）；DEM / 正射影像为 CC BY 4.0 | 同为 MuJoCo 月面场景：地形瓦片、rover profile、太阳/相机工况组织方式；rover 尺度可对照 | 采纳 `benchmarks/fixture` 的 **合成地形瓦片 + rover profiles（MIT）**，作为导入测试与尺度参照（`../assets/reference/riLLE_terrain_demo/`）；**不下载**其 CC BY 4.0 DEM（地面须为平面） |
| **HelionX** | Three.js + **MuJoCo 3.16 WebAssembly** | MIT（代码）；NOTICE 声明 Perseverance 网格来自 NASA/JPL URDF | 浏览器中的月面驾驶训练器：月面合成方法（lunasynth：基底起伏 + 带隆起坑缘的陨石坑）、双车与命令脚本 | **不采用**其素材：Apollo LM 的 glb 与 sky/gravel 图片来源未标注，无法确认再分发许可；仅作方法参考 |

**总体判断**：三个项目都值得写进调研，但只有 RILLE 提供了 **许可清晰、体积小、可直接验证** 的素材；
AsterLab 的价值在“MJCF 环境参数怎么写”，HelionX 的价值在“月面怎么合成、交互怎么做”。

---

## 1. AsterLab（AsterdockSpace / AsterLab）

| 信息 | 内容 |
| --- | --- |
| 项目地址 | <https://github.com/AsterdockSpace/AsterLab> |
| 本地位置 | `新建文件夹/AsterLab-main/AsterLab-main` |
| 仿真平台 | **MuJoCo**（README：“物理由 MuJoCo 计算”）+ 六层控制栈与命令行工具链；UI 为 `wormcontrol` |
| 许可 | **Apache License 2.0**（`LICENSE` 全文核验；仓库无 `NOTICE` 文件） |
| 规模与结构 | `wormlab/`（仿真核心，`scene.py` 中 50 处 MuJoCo 调用）、`wormcontrol/`（UI）、`assets/`、`scenes/`、`config/` |

### 1.1 对本项目有用的 MuJoCo 事实

`wormlab/scene.py` 用 ElementTree 直接拼 MJCF，其中有几处写法正好是我们缺的：

| 能力 | AsterLab 的写法（`wormlab/scene.py` 行号） | 对本项目的意义 |
| --- | --- | --- |
| 天空盒 | `<texture name="sky" type="skybox" file=… gridsize="6 1" gridlayout="RLUDFB"/>`（199 行） | 六面 skybox 的 `gridlayout` 顺序，可直接套用到远景背景板 |
| 纯黑天空兜底 | `<texture name="sky" type="skybox" builtin="flat" rgb1=".005 .005 .005" width="16" height="16"/>`（195 行） | 与我们“天空纯黑 #000000”的结论一致，可作为无背景资源时的默认值 |
| 地面纹理 | `<texture type="2d" file=…/>` + `<material texture=… texrepeat="6 6" reflectance="0"/>`（200–201 行） | 对应我们 `texrepeat` 与 `reflectance` 的建议值 |
| 地形材质 | `<material name="terrain_mat" texuniform="true" texrepeat="1 1">`（203 行） | 均匀纹理坐标（不随网格拉伸）写法 |
| 车灯与整体照明 | `<visual><headlight diffuse="…" ambient="…" specular="…"/>`（107 行） | headlight/ambient 的取值方式 |
| 雾/浑浊 | `<visual><rgba haze="0.012 0.012 0.012 1"/>`（108 行） | 月面无雾，haze 应接近 0（我们用 0） |
| 平行太阳光 | `<light pos dir castshadow="true" type="directional" cutoff="75" diffuse=…>`（224–231 行） | 低太阳角硬阴影用 `type="directional"` + `castshadow="true"` |

### 1.2 其“月面”环境参数（`assets/environments/moon/environment.json`）

```json
{ "id": "moon", "gravity_m_s2": 1.62, "floating_base": false,
  "sky":   { "file": "sky.png" },
  "ground":{ "file": "ground.png", "terrain": true, "repeat": 6.0, "reflectance": 0.0,
             "haze": [0.012, 0.012, 0.012] },
  "light": { "parallel": true, "headlight": 0.18, "ambient": 0.07, "lamp": 1.0,
             "azimuth_deg": 120.0, "elevation_deg": 30.0 } }
```

该文件自身的 `status` 为 `"placeholder"`，`source` 字段明确写着：
> “天空盒的星点与月壤贴图为本工具按随机种子绘制的占位画面，不是实测星图和月面影像”

因此 **不能把它的 `sky.png` / `ground.png` 当作月面素材**（我们已实测：`moon/sky.png` 为随机星点、
`moon/ground.png` 为程序化灰面）。它的价值在于**参数结构**：重力、天空、地面 repeat/reflectance/haze、平行光方位/高度角、
headlight/ambient/lamp 六个量，正好对应我们 `design/mjcf_environment_reference.md` 里的 MJCF 映射表。

**采用**：参数结构与 MJCF 写法（改写为本项目数值：太阳高度角 12°–15°、方位角与布局图阴影一致、haze = 0）。
**不采用**：任何图片素材。

---

## 2. RILLE（Reproducible Illumination and Locomotion in Lunar Environments）

| 信息 | 内容 |
| --- | --- |
| 项目地址 | <https://github.com/leoask2002/RILLE>，论文 arXiv:2612.01146 |
| 本地位置 | `新建文件夹/RILLE-main/RILLE-main` |
| 仿真平台 | **MuJoCo**（CPU 物理 + CUDA/Warp 光线），另有 OpenUSD / Isaac Sim 工作流 |
| 许可 | **MIT**（`LICENSE` 核验）；`THIRD_PARTY_NOTICES.md` 逐项列出：MuJoCo Warp 补丁 Apache-2.0、Chang'e-4 S1 DEM 与正射影像 **CC BY 4.0**、LROC NAC DTM 公共领域、NAIF 星历、嫦娥四号影像（再分发许可待确认） |

### 2.1 工程结构（与本项目最接近的一个）

* 坐标系：**ENU**（east, north, up），单位 m，右手系；地形瓦片 2.4 m × 2.4 m、**5 cm** 顶点间距，
  拼接缝共享顶点高程，`manifest.json` 记录网格、SHA256、路线、种子、许可；
* MuJoCo 适配器把同一组高程点 **重建为刚体高度场**（CPU）或保留原始三角网格（OpenUSD 静态碰撞）；
* 地形 OBJ 的校验规则很严格：只允许 `v`/`f` 两种行、`f` 必须是三顶点三角面、顶点数必须等于
  `post_rows × post_cols`、所有值有限——这与我们 `tools/validate_assets.py` 的思路一致；
* 太阳与相机写成 JSON “case”（方位角**从正北顺时针**、高度角，单位度），图像随 case 一起保存以便复现；
* rover 用 JSON profile 描述：`chassis_half_size_m`、`wheel_radius_m`、`wheel_width_m`、`track_half_m`、
  `axles_body_x_m`、`drive_torque_nm`、`drive_target_m_s`，传感器用 body 系平移 + 四元数 + `vertical_fov_deg`。

### 2.2 机器人尺度对照（RILLE profile vs 本项目）

| 参数 | RILLE `compact-four` | RILLE `survey-six` | **本项目**（`sensors/config.yaml`） |
| --- | ---: | ---: | ---: |
| 整备质量 | 32 + 4×2 kg | 24 + 6×1.4 kg | 48 + 6×3 = 68.4 kg（未载货） |
| 轮半径 | 0.17 m | 0.11 m | **0.22 m** |
| 轮宽 | 0.105 m | 0.09 m | 0.15 m |
| 半轮距 | 0.265 m | 0.225 m | **0.48 m** |
| 轴距布置 | ±0.30 m（4 轮） | −0.27 / 0 / +0.27 m（6 轮） | −0.65 / −0.10 / +0.65 m（6 轮，轴距 1.30 m） |
| 车体尺寸 | 0.8 × 0.4 × 0.18 m | 0.72 × 0.3 × 0.16 m | **1.72 × 1.11 × 1.04 m** |

结论：本项目机器人比 RILLE 的代用 rover **大约 2 倍**，因此 30 × 20 m 场景、1.5 m 半宽行驶区、
0.42–1.55 m 岩石高度分级是合理的；若直接照搬 RILLE 的 2.4 m 瓦片作为地面，尺度会明显偏小。

### 2.3 采用情况

* **采用**：`benchmarks/fixture/` 的 `east.obj`、`west.obj`、`manifest.json`、`rover-profiles.json`、`LICENSE.txt`
  （全部 MIT），放在 `environments/assets/reference/riLLE_terrain_demo/`，用途是 **MJCF 导入烟雾测试 + 尺度参照**，
  不参与本项目正式场景；SHA256 已与 `manifest.json` 核对一致。
* **不采用**：嫦娥四号 S1 DEM 与正射影像（CC BY 4.0）。原因：① 本项目地面必须是平面；
  ② CC BY 4.0 需要署名并保留数据集引用，体积也远大于本次交付目标。若后续要做“真实地形对照实验”，
  可按 `THIRD_PARTY_NOTICES.md` 的条目单独下载并署名。

---

## 3. HelionX（浏览器月面驾驶训练器）

| 信息 | 内容 |
| --- | --- |
| 项目地址 | <https://github.com/Rimon-Hamo/HelionX>（本地 README 未写仓库地址，按包名推断，**待人工复核**） |
| 本地位置 | `新建文件夹/HelionX-main/HelionX-main` |
| 仿真平台 | Three.js（渲染）+ **MuJoCo 3.16 官方 WebAssembly 构建**（物理），月面重力 1.62 m/s² |
| 许可 | **MIT**（代码，`LICENSE` 核验，Copyright 2026 Rimon Hamo）；`NOTICE` 声明 Perseverance 网格改编自 NASA/JPL-Caltech `nasa-jpl/m2020-urdf-models`（URS307049），仍受上游条款约束 |

### 3.1 值得记录的实现细节

* **月面合成**：`src/components/mission/moon.ts` 注释写明 “Synthetic lunar surface. Method follows NASA JPL
  lunasynth: a base relief, then craters with raised rims. Not a LOLA tile.”——即基底起伏 + 带隆起坑缘的陨石坑，
  共用一个 `CRATERS` 数组（含 `x, y, r, depth`），与我们“撞击坑缘岩石富集”的调研结论一致；
* **场景内容**：一辆 Perseverance 级 rover + 一辆原创月球车同场，支持命令序列（Python/C++ 子集）与摩擦/速度测试工况，
  月面白天/夜晚灯光切换；
* **模型资产**：`public/models/apollo-lm.glb`（135 节点 / 134 网格 / 12 材质，Blender glTF 导出，**无版权元数据**）、
  `public/models/m2020/`（NASA/JPL Perseverance glTF + 纹理）、`public/sky-night*.jpg`、`public/gravel.jpg`、`public/earth.jpg`。

### 3.2 采用情况

* **不采用任何二进制素材**：
  * `apollo-lm.glb` 的版权/来源在仓库内没有任何标注（`NOTICE` 只覆盖 Perseverance 网格），
    按任务书 6.4“来源不明确的资源不应直接上传至公共仓库”，仅作为“货运终点标志”的**候选**记录；
  * `sky-night*.jpg`、`gravel.jpg` 同样缺少来源与许可说明，不能用；
  * Perseverance 网格虽来自 NASA/JPL（公共领域性质），但它是**火星车**，与月面场景不符，且本项目不需要第二台 rover。
* **采纳**：仅借鉴“lunasynth 式陨石坑 + 双车工况”的方法思路（见 `lunar_environment.md` §4 的坑缘富集结论）。

---

## 4. 与任务书 2.2 调研表的对应

任务书要求记录“项目名称 / 项目地址 / 仿真平台 / 主要特点 / 可复用资源 / 使用许可 / 推荐程度”。
三个本地项目的填写结果如下（与 `open_source_projects.md` §8 一致）：

| 信息 | AsterLab | RILLE | HelionX |
| --- | --- | --- | --- |
| 项目名称 | AsterLab（AsterdockSpace） | RILLE | HelionX |
| 项目地址 | github.com/AsterdockSpace/AsterLab | github.com/leoask2002/RILLE | 本地 README 未标注（待复核） |
| 仿真平台 | MuJoCo + 自研控制台 | MuJoCo（CPU/CUDA）+ Isaac Sim | Three.js + MuJoCo WASM |
| 主要特点 | 七自由度尺蠖机械臂的在轨/月面任务仿真；环境=配置（重力、天空、平行光、地面参数） | 可重复光照的月面驾驶与渲染；地形瓦片 + rover profile + case 复现 | 浏览器内月面驾驶训练器；lunasynth 合成月面、双车、命令脚本 |
| 可复用资源 | MJCF 写法与月面环境参数（无可用图片素材） | 合成地形瓦片 OBJ（MIT）、rover profiles（MIT） | Apollo LM / Perseverance glTF、夜空与砾石贴图（许可不明） |
| 使用许可 | Apache-2.0 | MIT；DEM 为 CC BY 4.0 | MIT（代码）；素材来源待确认 |
| 推荐程度 | 中（写法参考） | **高**（工程结构与参数最接近） | 低（平台与素材都不适用） |

---

## 5. 采纳清单

| 采纳内容 | 落地位置 | 许可 | 说明 |
| --- | --- | --- | --- |
| RILLE 合成地形瓦片（2 × OBJ）+ manifest + rover profiles | `environments/assets/reference/riLLE_terrain_demo/` | MIT | 导入烟雾测试与尺度参照，**非正式场景** |
| AsterLab 的 MJCF 环境写法与参数结构 | `environments/design/mjcf_environment_reference.md` | Apache-2.0（仅借鉴，不复制代码） | skybox / headlight / 平行光 / haze / texrepeat |
| RILLE 的 rover profile 字段与尺度对照 | 同上 + 本文件 §2.2 | MIT | 机器人参数映射参考 |
| HelionX 的 lunasynth 方法描述 | `lunar_environment.md` §4 | MIT（仅方法） | 坑缘岩石富集的设计依据 |

## 6. 未采纳及原因

| 资源 | 原因 |
| --- | --- |
| AsterLab `assets/environments/moon/{sky,ground}.png` | 仓库自述为程序化占位画面，不是真实月面影像 |
| AsterLab `assets/orbit_skybox.png`（78 MB） | 地球轨道背景，与月面无关，且体积过大 |
| RILLE 嫦娥四号 S1 DEM / 正射影像 | CC BY 4.0 需署名且体积大；本项目地面须为平面 |
| HelionX `apollo-lm.glb` | 来源与版权未标注，无法确认可再分发 |
| HelionX `sky-night*.jpg` / `gravel.jpg` | 同上，且贴图质量不及 Poly Haven CC0 素材 |
| HelionX Perseverance 网格 | 火星车，与月面场景不符（且本项目仅需一辆货运 rover） |
