# 场景 MJCF 结构检查（scene_rover_lunar.xml）

## 结论

- XML 结构：**通过**（root = `mujoco`，未展开 include：0）
- 引用文件：**全部存在**；外部引用 5 个（来自 `models/`，需与仓库同目录）
- 名称冲突：无
- 起点处岩石与车体包络的最小净距：**全部 ≥ 0.25 m**

## 元素统计

| 元素 | 数量 |
| --- | ---: |
| body | 58 |
| geom | 84 |
| mesh | 49 |
| texture | 9 |
| material | 8 |
| light | 1 |
| site | 5 |
| joint | 12 |
| freejoint | 2 |
| actuator | 12 |

## 检查说明

- 该检查为**结构级**检查（XML 解析、文件引用、几何净距）；
- **运行时编译与仿真验证**见 [`mujoco_validation.md`](mujoco_validation.md)（MuJoCo 3.17.0，`scene_physics_check.xml`，nq=26 / nu=12，静置与直线行驶稳定，LiDAR 射线命中正常）；
- 完整场景 `scene_rover_lunar.xml` 需要 `models/assets/*.stl` 外观网格才能编译（组长提供），物理验证版 `scene_physics_check.xml` 去掉这些外观网格但保留全部碰撞/关节/执行器。
