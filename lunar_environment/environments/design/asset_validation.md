# 资源完整性检查报告（asset_validation）

检查时间：2026-12-09T03:29:13Z

## 结论

- 三维模型：7 个，索引有效、无开口边、MTL 与贴图齐备：**通过**
- 说明：OBJ 导出时沿 UV 接缝会复制顶点，表中“封闭/开口边”按位置焊接后统计；`rock_01` 为摄影测量网格，焊接后仍存在内部重叠面（非流形边），不影响可视化渲染，用于碰撞时建议使用 MuJoCo 的凸包（`convex`）或简化网格。
- 纹理：20 个文件，均可被 Pillow 正常解码：**通过**（另有 8 个场景用 PNG 派生纹理，见 asset_sources.md §8）
- 参考照片：10 个，均可解码
- 原始 glTF 包保留在 `assets/meshes/original/gltf/`，可用于重新导出 STL/FBX

## 三维网格

| 模型 | 顶点 | 三角面 | 包围盒尺寸 (m) | 索引有效 | 流形封闭 | 开口边 | 非流形边 | 贴图 |
| --- | ---: | ---: | --- | --- | --- | ---: | ---: | --- |
| rock_01 | 10505 | 18668 | 0.212 × 0.112 × 0.075 | 是 | 否 | 0 | 1154 | 1024px |
| rock_02 | 1847 | 3304 | 0.246 × 0.251 × 0.202 | 是 | 是 | 0 | 0 | 1024px |
| rock_03 | 3046 | 5598 | 0.112 × 0.086 × 0.058 | 是 | 是 | 0 | 0 | 1024px |
| rock_04 | 4067 | 7636 | 0.120 × 0.174 × 0.054 | 是 | 是 | 0 | 0 | 1024px |
| rock_05 | 5246 | 9850 | 0.072 × 0.081 × 0.073 | 是 | 是 | 0 | 0 | 1024px |
| rock_06 | 3861 | 6920 | 0.086 × 0.092 × 0.055 | 是 | 是 | 0 | 0 | 1024px |
| rock_07 | 3789 | 6820 | 0.097 × 0.074 × 0.060 | 是 | 是 | 0 | 0 | 1024px |

## 纹理

| 文件 | 分辨率 | 模式 | 大小 |
| --- | --- | --- | ---: |
| lunar_dust_01_diff_2k.jpg | 2048 × 2048 | RGB | 2.61 MB |
| lunar_dust_01_norm_1k.jpg | 1024 × 1024 | RGB | 1.19 MB |
| lunar_dust_01_roug_1k.jpg | 1024 × 1024 | L | 0.29 MB |
| lunar_flat_01_diff_2k.jpg | 2048 × 2048 | RGB | 2.45 MB |
| lunar_flat_01_norm_1k.jpg | 1024 × 1024 | RGB | 0.40 MB |
| lunar_flat_01_roug_1k.jpg | 1024 × 1024 | L | 0.24 MB |
| lunar_gravel_01_diff_1k.jpg | 1024 × 1024 | RGB | 0.39 MB |
| lunar_gravel_02_diff_1k.jpg | 1024 × 1024 | RGB | 0.40 MB |
| lunar_ground_01_diff_2k.jpg | 2048 × 2048 | RGB | 1.49 MB |
| lunar_ground_01_norm_1k.jpg | 1024 × 1024 | RGB | 1.30 MB |
| lunar_ground_01_roug_1k.jpg | 1024 × 1024 | L | 0.11 MB |
| lunar_ground_02_diff_2k.jpg | 2048 × 2048 | RGB | 1.52 MB |
| lunar_ground_02_norm_1k.jpg | 1024 × 1024 | RGB | 1.27 MB |
| lunar_ground_02_roug_1k.jpg | 1024 × 1024 | L | 0.13 MB |
| lunar_ground_03_diff_2k.jpg | 2048 × 2048 | RGB | 1.04 MB |
| lunar_ground_03_norm_1k.jpg | 1024 × 1024 | RGB | 1.32 MB |
| lunar_ground_03_roug_1k.jpg | 1024 × 1024 | L | 0.09 MB |
| lunar_ground_04_diff_2k.jpg | 2048 × 2048 | RGB | 1.05 MB |
| lunar_ground_04_norm_1k.jpg | 1024 × 1024 | RGB | 1.29 MB |
| lunar_ground_04_roug_1k.jpg | 1024 × 1024 | L | 0.28 MB |

## 参考照片

| 文件 | 大小 |
| --- | ---: |
| 01_apollo_as11-40-5878.jpg | 0.49 MB |
| 02_apollo_as11-40-5903.jpg | 0.50 MB |
| 03_apollo_as11-40-5874.jpg | 0.50 MB |
| 04_apollo_as11-40-5931.jpg | 0.43 MB |
| 05_apollo_as11-40-5954.jpg | 0.41 MB |
| 06_apollo_as14-64-9099.jpg | 0.34 MB |
| 07_apollo_as15-85-11451.jpg | 0.52 MB |
| 08_apollo_as15-88-11866.jpg | 0.66 MB |
| 09_apollo_as16-113-18339.jpg | 0.52 MB |
| 10_apollo_as11-44-6552.jpg | 0.17 MB |

## 参考样例：RILLE 合成地形瓦片（MIT）

| 瓦片 | 顶点 | 三角面 | 网格规格 | 索引有效 | SHA256 与 manifest 一致 | 尺寸 (m) |
| --- | ---: | ---: | --- | --- | --- | --- |
| east.obj | 2401 | 4608 | 49×49 顶点 / 三角网格 | 是 | 是 | 2.4 × 2.4 × 0.34 |
| west.obj | 2401 | 4608 | 49×49 顶点 / 三角网格 | 是 | 是 | 2.4 × 2.4 × 0.33 |

> 该目录仅用于 MJCF 网格导入烟雾测试与尺度参照，不参与本项目正式场景（地面为平面）。


## 体积统计

- `environments/` 总计：**55.0 MB**（含预览图与原始 glTF 包）
- 场景布局岩石数量：44（大型 10 / 中型 16 / 小型 18），碎石 61 颗
- 可被车顶 1.125 m 扫描面探测：10 块；车尾 0.390 m 扫描面：26 块
