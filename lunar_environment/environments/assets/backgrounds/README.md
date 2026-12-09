# assets/backgrounds/

可选资源目录（任务书 3.3）。当前为**空**：本周优先保证核心岩石与地面纹理交付。

如需远景背景，建议方案（按优先级）：

1. **纯黑天空 + 灰色山脊剪影**：用一张 NASA 月平线照片（`research/lunar_references/10_apollo_as11-44-6552.jpg`）
   下半部分裁切成 1024×512 的 skybox 贴图，在 MJCF 中用 `<texture type="skybox">` 加载；
2. **自绘 skybox**：黑色背景 + 3–5 道低矮、锯齿状灰脊（参考照片 07/08 的山脊轮廓），更容易控制色调与地平线高度；
3. **不使用背景板**：MuJoCo 默认纯黑背景已能满足“无大气散射、天空纯黑”的要求。

不建议使用带云、植被、建筑或明显地球元素的照片作为背景。

放置新资源时请同时更新：
- `design/asset_catalog.csv`（新增一行）
- `design/asset_sources.md`（来源、许可、作者）
- 本目录 `README.md`（说明用途与来源）
