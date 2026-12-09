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
| mesh | 12 |
| texture | 9 |
| material | 8 |
| light | 1 |
| site | 5 |
| joint | 12 |
| freejoint | 2 |
| actuator | 12 |

## 检查说明

- 该检查为**结构级**检查（XML 解析、文件引用、几何净距）；
- 本机 PyPI 不可达，`mujoco` 包未能安装，因此**未做 MuJoCo 运行时编译/仿真验证**；
- 在装有 MuJoCo 的机器上建议执行：
  ```bash
  python -c "import mujoco; m=mujoco.MjModel.from_xml_path('environments/scene_rover_lunar.xml'); print(m.nbody, m.ngeom, m.nq)"
  ```
