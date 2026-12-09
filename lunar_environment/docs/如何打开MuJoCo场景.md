# 如何手动打开并验证 MuJoCo 场景

> 适用：本机（Windows，MuJoCo 3.17.0 已装在 `_deps\`）或任何装好 MuJoCo 的机器
> 场景文件：`environments/scene_rover_lunar.xml`（完整）/ `environments/scene_physics_check.xml`（无外观 STL）

---

## 1. 最快：双击

打开 `tools\` 文件夹，双击 **`open_scene.bat`**。

脚本会自动：

* 把 `_deps` 加入 `PYTHONPATH`，并用支持它的 **CPython 3.12** 启动；
* 若 `models\assets\*.stl` 存在 → 打开完整场景 `scene_rover_lunar.xml`；
* 若不存在（当前工作区就是这种情况）→ 打开 `scene_physics_check.xml`，并在窗口里提示"外观 STL 已移除"。

> 双击闪退时，请改用下面的命令行方式，能看到具体报错。

---

## 2. 命令行（推荐，能看到日志）

在 PowerShell 中进入工程根目录（`default-workspace`），执行：

```powershell
powershell -ExecutionPolicy Bypass -File tools\open_scene.ps1
```

想指定场景或只看命令不启动：

```powershell
powershell -ExecutionPolicy Bypass -File tools\open_scene.ps1 -Scene environments\scene_physics_check.xml
powershell -ExecutionPolicy Bypass -File tools\open_scene.ps1 -NoLaunch
```

它等价于下面两行（可手动执行，便于排查）：

```powershell
$env:PYTHONPATH = "$PWD\_deps"
& "C:\Users\41270\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe" `
    -m mujoco.viewer --mjcf=environments\scene_physics_check.xml
```

**注意**：`_deps` 里的 MuJoCo 是 CPython **3.12** 的二进制，必须用 3.12 解释器；
直接敲 `python` 可能指向 3.15（WindowsApps），会报 `No module named mujoco`。

---

## 3. 自己的虚拟环境 / 仓库

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install mujoco==3.17.0 glfw absl-py etils
python -m mujoco.viewer --mjcf=environments\scene_rover_lunar.xml
```

如果 `pip install` 因为无法写临时目录而失败（本沙箱环境就是这种情况），用：

```powershell
python tools\install_mujoco_local.py          # 从 PyPI 直接下载 wheel 到 _deps\
```

---

## 4. 打开后检查什么

| # | 检查项 | 期望现象 |
| --- | --- | --- |
| 1 | 天空与雾 | 纯黑天空、无灰白雾；若看到渐变/雾，说明 `visual` 没生效 |
| 2 | 地面 | 月壤颗粒纹理；**若是灰白棋盘格**，说明加载的是 `rover.xml` 里自带的占位材质（不是本项目场景） |
| 3 | 岩石 | 44 块，全部**贴地**（不悬空、不半埋），分布在行驶走廊两侧 4 m 以外 |
| 4 | 光照 | 单方向低角度阳光，阴影方向一致，长度约为岩石高度的 4–5 倍 |
| 5 | 机器人 | 6 个轮子着地，车身高度约 0.32 m；按空格开始后不抖动、不下沉 |
| 6 | 接触 | 右侧 **Visualisation** 面板勾选 `Contacts`，静置时应约 14 个接触点 |
| 7 | 验证版差异 | `scene_physics_check.xml` 中机器人**外观不可见**（只有碰撞几何），这是正常的 |

---

## 5. 视角与快捷键

* **左键拖拽**：旋转视角；**右键拖拽**：平移；**滚轮**：缩放
* **空格**：暂停 / 继续；**退格**：重置；**Esc** 或窗口关闭按钮：退出
* 右侧面板：
  * **Rendering**：阴影（Shadow）、天空盒（Skybox）、雾（Fog）等显示开关
  * **Visualisation**：接触点 / 接触力、关节、几何组、透明等
  * **Physics**：暂停、步进、时间步长与重力

---

## 6. 常见问题

| 现象 | 原因与处理 |
| --- | --- |
| `ModuleNotFoundError: No module named 'mujoco'` | 没有设 `PYTHONPATH`，或解释器不是 3.12。用 `open_scene.ps1`，或先 `python tools\install_mujoco_local.py` |
| `ModuleNotFoundError: No module named 'glfw'` / `'absl'` | 查看器依赖未装：`pip install glfw absl-py etils`（或同上本地安装） |
| `Error opening file '../models/assets/chassis.stl'` | 缺组长的外观 STL。改用 `scene_physics_check.xml`，或把 STL 放回 `models\assets\` |
| 窗口一闪而过 / `GLFW error` | 远程桌面或无可用显卡会话。请在实体桌面登录后运行；可尝试 `$env:MUJOCO_GL="wgl"` |
| 画面很卡 | 在 Rendering 面板关阴影、降低窗口尺寸；或使用独显 |
| 双击 `.bat` 无反应 | 改在 PowerShell 执行 `open_scene.ps1` 查看报错 |
| 想确认物理数据 | 运行 `python tools\validate_scene_mujoco.py`，看 `environments\design\mujoco_validation.md` |

---

## 7. 录制演示视频

当前 MuJoCo wheel 没有离屏 `Renderer`，所以不能用脚本直接出图；可行做法：

1. 用 `open_scene.ps1` 打开窗口，拖动视角到合适位置；
2. 用 OBS / Windows 游戏录制（`Win+G`）录窗口；
3. 按空格开始仿真，演示机器人直行与岩石阴影；
4. 若需要固定机位，可在脚本里用 `mujoco.viewer.launch_passive()` 设置 `cam.lookat/distance/azimuth/elevation` 后再录屏。
