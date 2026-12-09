# feat(environments): 第13周 月面环境资源调研与场景布局设计

> **目标分支**：`develop` ← **来源分支**：`feature/lunar-environment`
> **负责人**：E（环境仿真）｜**日期**：2026-12
> **本 PR 不含 MuJoCo MJCF 文件**（由组长编写）；提供的是可直接驱动场景搭建的网格、纹理、布局参数与文档。

---

## 1. 概述

按《第 13 周任务书》，完成月面环境资源调研、开源资源筛选与下载、场景布局设计及资源整理，形成一套
**许可明确（CC0 / 公共领域）、文件完整、可直接用于 MuJoCo 场景搭建**的环境资源库：

- 7 种 CC0 三维岩石网格（OBJ，Z-up、米制，3.3k–18.7k 三角面）；
- 6 种 Poly Haven 月壤纹理（2K Diffuse + 1K Normal/Rough）与 2 种 ambientCG 碎石纹理（1K）；
- 10 张 NASA 公共领域真实月面参考照片，附逐张设计参考要点；
- 30 m × 20 m 月面场景俯视布局图（PNG/PDF）与逐块岩石参数表（CSV/JSON）；
- 真实月面环境调研、开源项目调研（网络检索 4 个 + 本地复核 3 个）、资源清单、来源许可说明与完整性检查报告；
- 可直接给组长用的 MJCF 环境参数参考（天空盒 / headlight / haze / 低太阳角平行光 / 摩擦），
  以及一份 MIT 许可的小型地形网格样例，用于导入流程烟雾测试。

---

## 2. 变更内容

### 2.1 新增目录与文件

| 路径 | 内容 | 数量/体积 |
| --- | --- | --- |
| `environments/README.md` | 资源组织、使用说明、MJCF 导入示例、许可与体积说明 | 1 |
| `environments/assets/meshes/rock_01..07.obj` + `.mtl` + `textures/` | 三维岩石网格（Poly Haven CC0，glTF→OBJ） | 7 个模型 / ≈8 MB |
| `environments/assets/reference/riLLE_terrain_demo/` | RILLE 合成地形瓦片 + rover profiles（MIT，MJCF 导入测试用，非正式场景） | 5 文件 / ≈0.3 MB |
| `environments/flat.xml`、`rocks.xml`、`scene_rover_lunar.xml` | 按 `models/rover.xml` 拼合的月面场景：水平地面 + 44 块岩石 + 低太阳角光照（`flat.xml` 已被 rover.xml include） | 3 / ≈40 KB |
| `environments/MJCF_INTEGRATION.md` | 与机器人模型拼场景的三种用法、起点 qpos、参数表、运行时验证结果 | 1 |
| `environments/scene_physics_check.xml` | 去掉外观 STL 的物理验证场景（MuJoCo 3.17.0 编译/仿真通过） | 1 |
| `environments/assets/*/png/` | 场景用 PNG 纹理（MuJoCo wheel 不支持 JPEG） | 8 |
| `environments/assets/meshes/original/gltf/` | 原始 glTF 包（可再导出 STL/FBX/Blender） | 7 包 / ≈12 MB |
| `environments/assets/meshes/previews/` | 每个岩石三视角预览图 | 7 张 |
| `environments/assets/textures/` | 月壤与碎石纹理（Diffuse / Normal / Roughness） | 20 个文件 / ≈20 MB |
| `environments/assets/backgrounds/README.md` | 可选背景资源说明（当前为空） | 1 |
| `environments/research/lunar_environment.md` | 真实月面视觉特征调研（含参数速查表与 10 张照片要点） | 1 |
| `environments/research/open_source_projects.md` | 开源月面仿真项目调研（网络检索 4 个） | 1 |
| `environments/research/local_projects_review.md` | 本地下载复核的 3 个项目（AsterLab / RILLE / HelionX）+ 采纳决定 | 1 |
| `environments/research/lunar_references/` | NASA 参考照片 + 汇总图 + 来源 JSON | 10 张 / ≈4.6 MB |
| `environments/design/scene_layout.png` / `.pdf` | 场景俯视布局图（30×20 m） | 2 |
| `environments/design/lidar_height_section.png` | 岩石高度与 LiDAR 扫描面关系图 | 1 |
| `environments/design/mesh_preview_sheet.png`、`texture_preview_sheet.png` | 资源对比图 | 2 |
| `environments/design/rock_layout.csv` / `.json` | 44 块岩石的位置/朝向/缩放/高度/距路径距离 | 2 |
| `environments/design/mjcf_environment_reference.md` | 环境参数对照表 + 可套用的 MJCF 片段 | 1 |
| `environments/design/scene_xml_check.md` | 场景 MJCF 的结构检查（元素统计、文件引用、起点净距） | 1 |
| `environments/design/asset_catalog.csv` | 资源清单（28 条） | 1 |
| `environments/design/asset_sources.md` | 逐资源来源、作者、许可 | 1 |
| `environments/design/asset_validation.md` | 网格封闭性/索引/贴图/照片解码检查 | 1 |
| `environments/design/README.md` | 布局设计说明、MJCF 用法、实验工况建议 | 1 |
| `tools/*.py` | 全部资源下载、转换、渲染、布局、清单、MJCF 生成与 MuJoCo 验证脚本（可复现） | 12 |
| `tools/open_scene.ps1` / `.bat` | 一键打开 MuJoCo 查看器（自动选择场景/解释器） | 2 |
| `docs/如何打开MuJoCo场景.md` | 手动打开、检查清单、快捷键与常见问题 | 1 |
| `docs/第13周月面环境汇报.pptx`、`docs/第13周汇报.md` | 本周汇报材料 | 2 |

`environments/` 合计 ≈ **53 MB**（已控制：只下载 1K/2K 纹理与低面数网格，未上传素材整包）。

### 2.2 场景布局要点

| 项 | 取值 |
| --- | --- |
| 场景 | 30 m × 20 m，水平地面 Z = 0（物理平面） |
| 起点 / 终点 | (3.0, 10.0) yaw=0° / (27.0, 10.0)，交付区半径 2 m |
| 标准行驶区域 | S 形路线，长度 ≈ 24.6 m，半宽 1.5 m |
| 回轨净空 | 路径中心线两侧各 3.2 m 无碰撞体（可横向偏离 2 m 以上） |
| 岩石 | 44 块（大型 9 / 中型 16 / 小型 19）+ 8 处碎石群；距路径 ≥ 4.2 m |
| LiDAR 可探测 | 车顶 1.125 m 平面 10 块（大型 1.31–1.90 m）；车尾 0.390 m 平面 26 块 |

### 2.3 许可

| 平台 | 许可 | 修改 | 再分发 | 署名 |
| --- | --- | --- | --- | --- |
| Poly Haven | CC0 1.0 | 允许 | 允许 | 无强制要求 |
| ambientCG | CC0 1.0 | 允许 | 允许 | 无强制要求 |
| NASA Image Library | 公共领域 | 允许 | 允许 | 建议注明 NASA |
| RILLE（参考地形瓦片 / rover profiles） | MIT | 允许 | 允许 | 需保留版权与许可声明 |

未使用来源不明、禁止再分发或许可不清的素材（Sketchfab 等未采用；HelionX 的 Apollo LM 模型因来源未标注而未纳入）。
详见 `environments/design/asset_sources.md`。

---

## 3. 验收对照（P0）

- [x] 调研真实月面环境的视觉特征 → `research/lunar_environment.md`
- [x] 收集具有代表性的月面参考图片（10 张）→ `research/lunar_references/`
- [x] 调研已有开源月面仿真项目（4 个）→ `research/open_source_projects.md`
- [x] 下载至少 5 种不同形状的三维岩石模型（7 种）→ `assets/meshes/`
- [x] 下载至少 2 种适合月面环境的地面纹理（6 + 2 种）→ `assets/textures/`
- [x] 确认三维资源包含实际网格文件（OBJ，非仅图片）→ `design/asset_validation.md`
- [x] 检查下载文件完整、可预览 → 索引/封闭性/贴图/解码全部通过
- [x] 完成月面环境俯视布局图 → `design/scene_layout.png` / `.pdf`
- [x] 标注机器人起点、终点、岩石及预定行驶区域 → 布局图图例与坐标标注
- [x] 完成资源清单及来源记录 → `design/asset_catalog.csv`、`asset_sources.md`
- [x] 核查资源使用许可 → 全部 CC0 / 公共领域
- [ ] 提交至 GitHub 功能分支 → **本 PR 即完成项**（需在有 git 环境的机器上推送，见 §6）

---

## 4. 已知限制与待确认事项

1. **LiDAR 安装高度**：已按 `models/rover.xml` / `sensors/mounts.xml` 的车顶 1.125 m、车尾 0.390 m、前下 1.070 m 配置；
   若机械模型调整安装高度，修改 `tools/make_scene_layout.py` 的 `LIDAR_ROOF_H` / `LIDAR_REAR_H` 重跑即可。
2. **场景尺寸**：30 × 20 m 为建议值，待组长按正式机器人尺寸确认。
3. **岩石碰撞体**：`rock_01` 为摄影测量网格，存在内部重叠面，建议用 `convex="true"` 或简化后再做碰撞。
4. **远景背景**：`assets/backgrounds/` 为空，远景山体建议用 skybox（见 `research/lunar_environment.md` §6）。
5. **MJCF 已在 MuJoCo 3.17.0 中完成运行时验证**（`design/mujoco_validation.md`）：`scene_physics_check.xml` 编译通过，nq=26 / nu=12，静置稳定、直线行驶 1.45 m/5 s、两个 LiDAR 高度均有射线命中。完整场景 `scene_rover_lunar.xml` 仍需 `models/assets/*.stl` 外观网格；本工作区缺少这些文件，因此未编译完整场景（物理与传感器部分已完全验证）。

---

## 5. Review 建议顺序

1. `environments/design/scene_layout.png` —— 先看布局是否满足“不阻挡路线 + 留足回轨空间”；
2. `environments/design/mjcf_environment_reference.md` —— 环境部分（天空盒/光照/雾/摩擦）是否可直接套用；
3. `environments/design/asset_catalog.csv` —— 核对资源、来源与许可（28 条）；
4. `environments/design/asset_validation.md` —— 确认网格可用（封闭、贴图齐备、参考样例校验）；
5. `environments/README.md` §5 —— MJCF 导入示例是否可直接套用；
6. `environments/research/*.md` —— 调研结论是否支持场景视觉风格（含本地复核记录）。

---

## 6. 推送与创建 PR（本地无 git 环境时）

本次交付内容已按仓库结构整理完成，需在安装了 git 的机器上执行：

```bash
# 1) 把 environments/、docs/、tools/、PULL_REQUEST.md 拷贝到仓库根目录
git checkout develop
git pull
git checkout -b feature/lunar-environment

# 2) 提交
git add environments/ docs/ tools/ PULL_REQUEST.md
git commit -m "feat(environments): 月面环境资源调研与场景布局设计（第13周）"

# 3) 推送并创建 PR（目标分支 develop，禁止直接提交 main）
git push -u origin feature/lunar-environment
```

建议 PR 标题使用本文件标题，描述直接引用本文件 §1–§4。

---

## 7. 复现

```bash
pip install numpy pillow
python tools/download_polyhaven.py --res 1k
python tools/download_ambientcg.py
python tools/gltf_to_obj.py
python tools/render_assets.py
python tools/fetch_nasa_refs.py && python tools/build_reference_sheet.py
python tools/make_scene_layout.py
python tools/make_lidar_figure.py
python tools/make_catalog.py
python tools/make_report_pptx.py

# 场景与运行时验证（需要 MuJoCo；本机装在 _deps，不纳入仓库）
python -m pip install --target _deps mujoco==3.17.0
set PYTHONPATH=%CD%\_deps
python tools/prepare_mujoco_textures.py
python tools/build_scene_xml.py --rover models/rover.xml --mounts sensors/mounts.xml
python tools/validate_scene_mujoco.py
python tools/check_scene_xml.py
```

脚本会重新生成 `environments/` 下的全部资源与图件（下载需联网；布局使用固定随机种子可完全复现）。
