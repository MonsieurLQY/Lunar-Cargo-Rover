# RILLE 参考样例（MIT）— 仅作导入测试，不是本项目地面

本目录内容来自开源项目 **RILLE**（Reproducible Illumination and Locomotion in Lunar Environments）
的 `benchmarks/fixture/`，用于：

1. **MJCF 网格导入烟雾测试**：在切换为本项目水平地面之前，先用这份小而完整的三角网格验证
   `meshdir` / `<mesh>` / 碰撞体 / 材质是否配置正确；
2. **尺度参照**：两片 2.4 m × 2.4 m 的合成月面瓦片 + `rover-profiles.json`，可对照本项目
   `sensors/config.yaml` 中的 6 轮机器人尺寸核对场景比例。

> **本项目的地面仍然是平面（Z = 0）**，按任务书要求不引入真实起伏地形；
> 本目录只是测试样例，不参与正式场景。

## 文件

| 文件 | 内容 | 许可 |
| --- | --- | --- |
| `east.obj` | 东侧 2.4 m 地形瓦片（49×49 顶点，5 cm 间距） | MIT |
| `west.obj` | 西侧 2.4 m 地形瓦片（拼接缝与东侧共享顶点高程） | MIT |
| `manifest.json` | RILLE `lodestar.portable-terrain/1.0` 清单：坐标系 ENU、单位 m、瓦片网格、SHA256、路线、生成种子 | MIT |
| `rover-profiles.json` | 两个代用 rover 的刚体/轮系参数（`compact-four`、`survey-six`） | MIT |
| `LICENSE.txt` | 原始 MIT 许可全文 | MIT |

来源：<https://github.com/leoask2002/RILLE>（v0.1.0rc1 分支的 `benchmarks/fixture/`），
项目论文：arXiv:2612.01146。作者：Leonidas Askianakis，MIT License，允许修改与再分发，需保留版权与许可声明。

`east.obj` 与 `west.obj` 的 SHA256 与 `manifest.json` 中记录的一致（已核验）：

```text
east.obj  c3c630e912eece2113c1622e4d46aa378973e61e63d6d4e65e077c15c1b5b652
west.obj  0b5594dc962147f1587e2702b983e1f2d1f5b0d142917eedd74e88d10f6ab199
```

## 最小验证步骤（MuJoCo）

```xml
<mujoco>
  <compiler meshdir="."/>
  <asset>
    <mesh name="tile_west" file="west.obj"/>
    <mesh name="tile_east" file="east.obj"/>
  </asset>
  <worldbody>
    <geom type="mesh" mesh="tile_west" pos="0 0 0" rgba="0.55 0.53 0.5 1"/>
    <geom type="mesh" mesh="tile_east" pos="2.4 0 0" rgba="0.55 0.53 0.5 1"/>
  </worldbody>
</mujoco>
```

加载后应看到两片无缝拼接、带一处浅洼地与 24 个浮雕状岩块的月面瓦片；
若出现接缝台阶或法线翻转，说明导入/单位设置有误，先修好再导入本项目场景。

## 与本项目的关系

- **不改变** `design/rock_layout.csv` 与 `design/scene_layout.png` 中的任何坐标或尺寸；
- 仅用于验证“组长拿到 OBJ 后能否正确导入 MuJoCo”，以及核对机器人尺度
  （RILLE 的 `survey-six` 轮径 0.11 m，本项目轮径 0.22 m，约为其 2 倍）。