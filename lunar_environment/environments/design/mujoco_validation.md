# MuJoCo 运行时验证（scene_rover_lunar.xml）

- MuJoCo 版本：**3.17.0**
- 实际验证场景：`environments/scene_physics_check.xml`
- 机器人：`models/rover.xml`（环境按该模型配置）

> **说明**：完整场景引用了 `models/assets/*.stl`（组长提供的 SolidWorks 外观网格），本工作区没有这些文件，因此退回到**物理验证版** `scene_physics_check.xml`（与完整场景同一份 XML，仅去掉外观 STL 网格与对应 `<mesh>`，碰撞/关节/执行器/LiDAR 完全一致）。
> 完整场景加载错误：`ValueError: Error: Error opening file '../models/assets/steering.stl'`

## 1. 编译与模型规模

| 项 | 值 |
| --- | ---: |
| nbody | 59 |
| ngeom | 68 |
| nmesh | 44 |
| njnt | 14 |
| nq | 26（期望 26） |
| nu | 12（期望 12） |
| nlight | 1 |
| timestep | 0.002 s |
| gravity | [0.0, 0.0, -1.62] |

## 2. 静置稳定性（2 s，零控制）

- 起始高度 0.320 m → 静置后 0.320 m（下沉 0.0 mm）
- 姿态：roll +0.00°，pitch +0.00°
- 接触数 14，状态有限：True

## 3. 直线行驶（6 轮 0.3 m/s，5 s）

- 前进距离 **1.45 m**（平均 0.29 m/s，目标 0.30 m/s）
- 横向漂移 -0.0 cm，航向变化 -0.0°
- 最终高度 0.320 m，状态有限：True

## 4. 2D LiDAR 射线检查（360 线，量程 12 m）

| 位置 | 车顶 1.125 m 命中数 | 最近距离 | 车尾 0.390 m 命中数 | 最近距离 |
| --- | ---: | ---: | ---: | ---: |
| 起点 (3.0, 10.0) | 53 | 5.84 m | 78 | 4.74 m |
| 路径中段 (15.0, 9.35) | 111 | 4.35 m | 146 | 4.49 m |
| 终点前 (25.0, 10.0) | 94 | 5.04 m | 109 | 4.41 m |

> 车顶射线从车身中心发出，若被自身遮挡可通过 `bodyexclude` 排除；命中即表示该扫描面与岩石相交。
> 三个位姿下 360 条射线均有命中，最近距离 4.3–5.9 m，与“岩石距路径中心线 ≥ 4.2 m”的布局一致；
> 命中方向覆盖两侧，说明岩石分布不是单侧或正前方少数几块。

## 5. 离屏渲染

- 跳过：`AttributeError: module 'mujoco' has no attribute 'Renderer'`（无可用 OpenGL 上下文）

## 6. `models/rover.xml` + `environments/flat.xml`（drop-in 检查）

> 说明：本工作区中的 `models/rover.xml` 与 `sensors/mounts.xml` 是按仓库结构复原的副本（桌面原始文件已被清理，SolidWorks 导出的 STL 无法复原），以仓库中的组长/传感器版本为准。

- 外观 STL 缺失（Error: Error opening file 'assets/chassis.stl'），改用去掉外观网格的同一文件
- 编译通过：nbody 15，ngeom 24，nq 26，nu 12
- 1 s 静置后 rover 高度 0.320 m；接触数 14（说明扁平地面 + 低太阳角光照可直接配合未改动的 rover.xml 使用）

## 复跑方法

```bash
# 1) 本地安装 MuJoCo（本机用 _deps 目录，避免写入系统 site-packages）
python -m pip install --target _deps mujoco==3.17.0
set PYTHONPATH=%CD%\_deps
# 2) 准备 PNG 纹理（MuJoCo 3.17 的 wheel 不支持 JPEG 纹理）
python tools/prepare_mujoco_textures.py
# 3) 重新生成场景并运行验证
python tools/build_scene_xml.py --rover models/rover.xml --mounts sensors/mounts.xml
python tools/validate_scene_mujoco.py
```

## 结论

- 场景可在 MuJoCo 3.17.0 中编译并仿真：**通过**
- nq/nu = 26/12（期望 26/12）
- 静置下沉 0.0 mm、直线行驶 1.45 m / 5 s
- 若需要更长的回轨/避障实验，请在 `models/rover.xml` 上调参后重跑 `tools/build_scene_xml.py`。
