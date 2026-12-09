# MJCF 环境参数参考（给组长用）

> 负责：环境仿真负责人 E ｜ 依据：`sensors/config.yaml`、本项目调研结论，以及本地复核的三个开源项目
> （AsterLab 的 MJCF 写法、RILLE 的 rover profile 字段、HelionX 的 lunase 合成方法，见
> [`../research/local_projects_review.md`](../research/local_projects_review.md)）
> **本文不是完整 MJCF 文件**（按任务书，MJCF 由组长编写），只给“环境部分怎么写”的参数与片段。

---

## 1. 环境参数对照表

下表左边是可参考的开源实现里的字段，中间是 MuJoCo 对应的属性，右边是**本项目建议值**。

| 参数 | 参考实现中的位置 | MuJoCo 属性 | 本项目建议值 |
| --- | --- | --- | --- |
| 重力 | AsterLab `moon/environment.json` → `gravity_m_s2: 1.62` | `<option gravity="0 0 -1.62"/>` | `0 0 -1.62` |
| 天空 | AsterLab `<texture type="skybox" gridsize="6 1" gridlayout="RLUDFB">` | `<texture type="skybox" file="…" gridsize="6 1" gridlayout="RLUDFB"/>` | 无背景图时用 `builtin="flat" rgb1="0 0 0"`；有 skybox 时用 `assets/backgrounds/` 的图 |
| 地面纹理 | AsterLab `texrepeat` + `reflectance` | `<material texture=… texrepeat="…" reflectance="…"/>` | `texrepeat="8 6"`（30×20 m ÷ 3.1 m 平铺）、`reflectance="0.03"` |
| 地面材质的均匀纹理 | AsterLab `terrain_mat` → `texuniform="true"` | `texuniform` | 平面地面用 `false`（按世界坐标重复），网格地形才用 `true` |
| 雾 / 浑浊 | AsterLab `haze: [0.012, 0.012, 0.012]`；`<visual><rgba haze=…>` | `rgba haze` | **`0 0 0 1`**（月面无大气散射，不能有雾） |
| 平行太阳光 | AsterLab `light.parallel: true` + `<light type="directional" castshadow="true">` | `<light directional="true" castshadow="true">` | `directional="true" castshadow="true"`，高度角 12°–15° |
| 太阳方位角 / 高度角 | AsterLab `azimuth_deg: 120, elevation_deg: 30`；RILLE 用“从正北顺时针”的太阳方位角 | `<light dir="…">`（光传播方向） | 与布局图阴影方向一致：阴影朝 +X/+Y 偏东南 → `dir="0.58 0.50 -3.32"`（≈ 13°） |
| 车灯 / 环境光 | AsterLab `headlight: 0.18, ambient: 0.07` | `<visual><headlight diffuse ambient specular/>` | `diffuse="0.18 0.18 0.18"`、`ambient="0.07 0.07 0.07"` |
| 主光强度 | AsterLab `lamp: 1.0` | `<light diffuse=…>` | `diffuse="1.05 1.02 0.96"`（略偏暖，模拟月面反射光谱） |
| 地面摩擦 | — | `<geom friction>` | `friction="1.3 0.005 0.0001"`（与 `sensors/config.yaml` 的 `tire_ground_friction` 一致） |

> 说明：AsterLab 在代码里把平行光写成 `type="directional"`，而 MJCF 的规范属性是 `directional="true"`；
> 两种写法在不同 MuJoCo 版本上兼容性不同，**优先用 `directional="true"`**，若报未知属性再退回。

---

## 2. 可直接套用的环境片段

```xml
<mujoco model="lunar_scene">
  <compiler meshdir="../assets/meshes" texturedir="../assets/textures"
            angle="degree" autolimits="true"/>

  <option timestep="0.002" gravity="0 0 -1.62" integrator="implicitfast"/>

  <visual>
    <!-- 月面无大气：不开雾；车灯与环境光只做最低限度补光，保证岩石可读 -->
    <headlight diffuse="0.18 0.18 0.18" ambient="0.07 0.07 0.07" specular="0.05 0.05 0.05"/>
    <rgba haze="0 0 0 1"/>
    <global offwidth="1920" offheight="1080" fovy="45"/>
  </visual>

  <asset>
    <!-- 天空：默认纯黑；要背景板时换成 6 面 skybox（gridlayout 顺序 RLUDFB = 右左上下前后） -->
    <texture name="sky" type="skybox" builtin="flat" rgb1="0 0 0" rgb2="0 0 0" width="16" height="16"/>
    <!-- <texture name="sky" type="skybox" file="../assets/backgrounds/lunar_skybox.png"
             gridsize="6 1" gridlayout="RLUDFB"/> -->

    <!-- 月壤地面 -->
    <texture name="regolith" type="2d" file="lunar_ground_02_diff_2k.jpg"/>
    <material name="regolith_mat" texture="regolith" texrepeat="8 6" texuniform="false"
              reflectance="0.03" specular="0.02" shininess="0.02"/>

    <!-- 岩石：OBJ 为 Z-up、米制。MuJoCo 的 scale 只能写在 <mesh> 上，
         所以同一网格的不同尺寸要各建一个 mesh（scene_rover_lunar.xml 即如此生成） -->
    <mesh name="rock_02_mesh" file="assets/meshes/rock_02.obj" scale="6.879 6.514 6.164"/>
    <texture name="rock_02_tex" type="2d" file="../assets/meshes/textures/rock_02_diff.jpg"/>
    <material name="rock_02_mat" texture="rock_02_tex" specular="0.03" shininess="0.03"
              reflectance="0.0"/>
  </asset>

  <worldbody>
    <!-- 30 × 20 m 水平月面：物理上是平面，视觉上靠纹理 -->
    <geom name="ground" type="plane" size="15 10 0.1" material="regolith_mat"
          friction="1.3 0.005 0.0001" condim="3" contype="1" conaffinity="1"/>

    <!-- 低太阳角平行光：dir 为光的传播方向，水平分量决定阴影朝向 -->
    <light name="sun" pos="0 0 20" dir="0.58 0.50 -3.32" directional="true"
           castshadow="true" diffuse="1.05 1.02 0.96" specular="0.25 0.25 0.25"
           ambient="0.02 0.02 0.02"/>

    <!-- 岩石（示例：R02，完整 44 块请从 design/rock_layout.csv 生成） -->
    <body name="rock_R02" pos="8.08 16.15 0" euler="0 0 162.4">
      <geom type="mesh" mesh="rock_02_mesh" material="rock_02_mat"
            friction="0.9 0.005 0.0001" contype="1" conaffinity="1"/>
    </body>
  </worldbody>
</mujoco>
```

要点：

1. `dir` 是**光的传播方向**（不是“太阳位置方向”）。要让阴影朝 +X/+Y，就给正的水平分量；
   `dir_z` 由太阳高度角决定：`|dir_z| = 水平分量长度 / tan(高度角)`。本例 `sqrt(0.58² + 0.50²) / tan(13°) ≈ 3.32`。
2. `castshadow="true"` 是长阴影的关键；配合低 `headlight`/`ambient` 才会有“锐利强对比”的月面观感。
3. `haze="0 0 0 1"` 关闭雾效；若用 skybox，背景色应与天空盒一致，避免地平线出现亮边。
4. 岩石**不需要** `convex` 属性：MuJoCo 对 `type="mesh"` 的 geom 默认使用凸包做碰撞，足以保证 2D LiDAR 射线求交稳定；
   `rock_01` 为摄影测量网格（焊接后存在内部重叠面），用默认凸包即可。
5. 地面 `condim="3"`：只需要法向 + 两个切向摩擦，滚动摩擦由 `friction` 第三项（0.0001）给出。

---

## 3. 视觉检查清单（渲染一帧即可判断）

- [ ] 天空是纯黑，没有灰白渐变或雾；
- [ ] 岩石有明显长阴影（阴影长度 ≈ 4–5 倍岩石高度），且方向一致；
- [ ] 地面能看出月壤颗粒，30 m 范围内不明显重复（`texrepeat` 8×6 时约 3.75 m 一个周期）；
- [ ] 岩石边缘不过曝、不出现强高光（月尘覆盖效果）；
- [ ] 车辆与岩石的尺度关系正确（车体 1.72 m、装载包络 1.79 m；大型岩石 1.31–1.90 m，约为车高 1.04 m 的 1.3–1.9 倍）。

---

## 4. 机器人参数：`models/rover.xml` ↔ RILLE profile

> 本周已按 `models/rover.xml`（组长维护的机械模型）重新配置环境：车体 1.72 × 1.11 × 1.04 m、
> 装载包络 1.79 × 1.57 × 1.12 m、6 轮（r = 0.22 m、半轮距 0.48 m、轴距 1.30 m）。
> 相机/LiDAR 的安装高度取自 `sensors/mounts.xml`：车顶 1.125 m、车尾 0.390 m、前下 1.070 m（下俯 30°）。
> 完整的场景拼装、qpos 与三种用法见 [`../MJCF_INTEGRATION.md`](../MJCF_INTEGRATION.md)。

RILLE 用 JSON profile 描述 rover，字段与我们 `sensors/config.yaml` 基本一一对应，便于交叉检查：

| RILLE 字段 | 含义 | 本项目对应字段 | 本项目值 |
| --- | --- | --- | --- |
| `body_mass_kg` | 车体质量 | `rover.xml` 碰撞体质量之和 | 48.0 kg（24+8+10+4+1+1） |
| `chassis_half_size_m` | 车体半尺寸 (x, y, z) | `parameters.yaml` §3.1 | 0.860 / 0.555 / 0.520 m |
| `wheel_radius_m` | 轮半径 | `geometry.r_wheel_radius_m` | 0.220 m |
| `wheel_width_m` | 轮宽 | `geometry.w_wheel_width_m` | 0.150 m |
| `track_half_m` | 半轮距 | `geometry.B_track_width_m / 2` | 0.480 m |
| `axles_body_x_m` | 各轴 x 位置 | `wheel_centers_in_rover_frame_m` 的 x | −0.650 / −0.100 / +0.650 m |
| `drive_torque_nm` | 驱动扭矩 | `dynamics.wheel_max_drive_torque_nm` | 35.0 N·m |
| `drive_target_m_s` | 目标速度 | `wheel_max_angular_speed_rad_s × r` | 8.0 × 0.22 ≈ 1.76 m/s |
| 传感器 `pos_m` + `quaternion_body_from_mount_wxyz` | 安装位置与姿态 | `sensors.*.pos_in_rover_frame_m` | 见 `sensors/config.yaml` §3.4 |
| 传感器 `vertical_fov_deg` | 相机垂直视场 | `sensors.camera_front.fovy_deg` | 60° |

---

## 5. 导入测试：用 RILLE 的 2.4 m 瓦片先跑通网格

在导入本项目 44 块岩石之前，建议先用
[`../assets/reference/riLLE_terrain_demo/`](../assets/reference/riLLE_terrain_demo/) 里的两片 MIT 合成地形瓦片
验证 `meshdir`、单位、法线方向是否正确（步骤见该目录 `README.md`）。
确认无误后再切回本项目平面地面 + 岩石，可避免“到底是网格导入错了还是场景参数错了”的排查困难。

---

## 6. 已知差异与风险

| 项 | 说明 |
| --- | --- |
| 太阳参数来源 | 本项目的 13° 是取阿波罗着陆太阳高度角 5°–15° 的中值偏上；AsterLab 用 30°（占位）、RILLE 示例用 20°。若希望阴影更长，可降到 10°（`dir_z ≈ -4.34`） |
| 阴影方向 | 布局图的阴影朝 +X/+Y（东南），与 `dir="0.58 0.50 -3.32"` 一致；修改太阳方位角时**必须同步重画布局图**，否则图与画面不符 |
| 纹理平铺 | `texrepeat` 依赖贴图的实际平铺尺寸（本批 Poly Haven 为 3.1–3.2 m）；换贴图后要重算 |
| skybox | 当前 `assets/backgrounds/` 为空；用 `builtin="flat"` 纯黑即可满足“无大气散射”的视觉结论 |
