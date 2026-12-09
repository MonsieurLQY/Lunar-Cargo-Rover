#requires -Version 5.1
<#
  打开月面场景的 MuJoCo 交互式查看器。

  用法（在任意终端）：
    powershell -ExecutionPolicy Bypass -File tools\open_scene.ps1
    powershell -ExecutionPolicy Bypass -File tools\open_scene.ps1 -Scene environments\scene_physics_check.xml
    powershell -ExecutionPolicy Bypass -File tools\open_scene.ps1 -NoLaunch     # 只打印将要执行的命令

  说明：
    * 优先用仓库内 _deps 里的 MuJoCo（本次验证装在 default-workspace\_deps）；
    * 若 models\assets\*.stl 存在，用完整场景 scene_rover_lunar.xml，否则自动用
      scene_physics_check.xml（去掉外观网格，物理/传感器一致）；
    * 可用 -Python 指定解释器，默认依次尝试 python、py、DSH 运行时 Python。
#>
param(
  [string]$Scene = "",
  [string]$Python = "",
  [switch]$NoLaunch
)

$ErrorActionPreference = "Stop"
$root = Split-Path $PSScriptRoot -Parent
Push-Location $root
try {
  # ---- 本地依赖（先确定是否有 _deps，它只兼容 CPython 3.12）---------------
  $deps = Join-Path $root "_deps"
  $dsh = "C:\Users\41270\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe"
  if (Test-Path $deps) {
    $env:PYTHONPATH = $deps
    Write-Host "[deps] PYTHONPATH=$deps"
  }

  # ---- 选择解释器 -------------------------------------------------------
  $py = $Python
  if (-not $py -and (Test-Path $deps) -and (Test-Path $dsh)) {
    $py = $dsh                       # _deps 里的 .pyd 是 cp312，优先用 3.12
  }
  if (-not $py) {
    foreach ($cand in @("python", "py")) {
      $cmd = Get-Command $cand -ErrorAction SilentlyContinue
      if ($cmd) { $py = $cmd.Source; break }
    }
  }
  if (-not $py) {
    if (Test-Path $dsh) { $py = $dsh }
  }
  if (-not $py) { throw "找不到 Python，请用 -Python <python.exe> 指定" }

  # ---- 预检：mujoco / glfw 是否可导入 -----------------------------------
  & $py -c "import mujoco, glfw" 2>$null
  if ($LASTEXITCODE -ne 0) {
    throw "当前解释器 $py 无法导入 mujoco/glfw。请安装依赖：`n  $py -m pip install mujoco==3.17.0 glfw absl-py etils`n或用 -Python 指定装了 MuJoCo 的 3.12 解释器。"
  }

  # ---- 选择场景 ---------------------------------------------------------
  if (-not $Scene) {
    $stl = Get-ChildItem (Join-Path $root "models\assets\*.stl") -ErrorAction SilentlyContinue
    if ($stl) {
      $Scene = "environments\scene_rover_lunar.xml"
      Write-Host "[scene] 找到 models\assets\*.stl，使用完整场景"
    } else {
      $Scene = "environments\scene_physics_check.xml"
      Write-Host "[scene] 未找到 models\assets\*.stl，使用物理验证场景（外观 STL 已移除，物理/传感器一致）"
    }
  }
  $scenePath = Join-Path $root $Scene
  if (-not (Test-Path $scenePath)) { throw "场景文件不存在：$scenePath" }

  # ---- 启动 -------------------------------------------------------------
  $args = @("-m", "mujoco.viewer", "--mjcf=$scenePath")
  Write-Host "[run] `"$py`" $($args -join ' ')"
  if ($NoLaunch) { return }

  & $py @args
} finally {
  Pop-Location
}
