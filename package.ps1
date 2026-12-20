param(
    [string]$Version = "1.2.0"
)

$ErrorActionPreference = "Stop"

$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$RhpSrc = "$Root\dist\v$Version\Rhino7_8_9\RoboJoint.rhp"
if (!(Test-Path $RhpSrc)) {
    throw "Compiled plugin not found at $RhpSrc. Run build.ps1 first."
}

$ReleaseDir = "$Root\release"
$StageDir = "$ReleaseDir\_stage"
$YakStage = "$StageDir\yak"
$RhiStage = "$StageDir\rhi"
$BundleStage = "$StageDir\bundle"

if (Test-Path $StageDir) { Remove-Item $StageDir -Recurse -Force }
New-Item -ItemType Directory -Force -Path $ReleaseDir, $YakStage, $RhiStage, $BundleStage | Out-Null

# 1. Generate a crisp 128x128 PNG icon for Yak package & documentation
Add-Type -AssemblyName System.Drawing
$IconPath = "$YakStage\icon.png"
$bmp = New-Object System.Drawing.Bitmap 128, 128
$g = [System.Drawing.Graphics]::FromImage($bmp)
$g.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::AntiAlias
$g.Clear([System.Drawing.Color]::FromArgb(24, 34, 52))
$penArm = New-Object System.Drawing.Pen ([System.Drawing.Color]::FromArgb(59, 130, 246)), 14
$penArm.StartCap = [System.Drawing.Drawing2D.LineCap]::Round
$penArm.EndCap = [System.Drawing.Drawing2D.LineCap]::Round
$brushBase = New-Object System.Drawing.SolidBrush ([System.Drawing.Color]::FromArgb(148, 163, 184))
$brushJoint = New-Object System.Drawing.SolidBrush ([System.Drawing.Color]::FromArgb(245, 158, 11))
$g.FillRectangle($brushBase, 24, 96, 80, 16)
$g.DrawLine($penArm, 64, 96, 38, 58)
$g.DrawLine($penArm, 38, 58, 86, 28)
$g.FillEllipse($brushJoint, 50, 82, 28, 28)
$g.FillEllipse($brushJoint, 24, 44, 28, 28)
$g.FillEllipse($brushJoint, 74, 16, 24, 24)
$bmp.Save($IconPath, [System.Drawing.Imaging.ImageFormat]::Png)
$g.Dispose(); $bmp.Dispose(); $penArm.Dispose(); $brushBase.Dispose(); $brushJoint.Dispose()

# 2. Build Official .yak Package using Rhino's Yak.exe
Copy-Item $RhpSrc "$YakStage\RoboJoint.rhp" -Force
$ManifestYml = @"
name: RoboJoint
version: $Version
authors:
- RoboJoint
description: Layer-based N-DOF robotic arm (6/7/8+ axis) FK/IK simulation, collision intersection curve generation, zero-pose trace mapping, and MuJoCo-ready URDF + Binary STL export for Rhino 7 / 8 / 9.
url: https://www.rhino3d.com
icon: icon.png
keywords:
- robotics
- robot-arm
- kinematics
- ik
- collision
- 7-axis
- urdf
- mujoco
"@
[System.IO.File]::WriteAllText("$YakStage\manifest.yml", $ManifestYml, (New-Object System.Text.UTF8Encoding $false))

$YakExe = "C:\Program Files\Rhino 9\System\Yak.exe"
$YakOutFile = $null
if (Test-Path $YakExe) {
    Write-Host "=== Building official .yak package via Yak.exe ==="
    Push-Location $YakStage
    try {
        & $YakExe build
        if ($LASTEXITCODE -ne 0) { throw "Yak.exe build failed with exit code $LASTEXITCODE" }
        $builtYak = Get-ChildItem -Filter "*.yak" | Select-Object -First 1
        if ($builtYak) {
            $YakOutFile = "$ReleaseDir\$($builtYak.Name)"
            Copy-Item $builtYak.FullName $YakOutFile -Force
            Write-Host "SUCCESS: $YakOutFile ($((Get-Item $YakOutFile).Length) bytes)"
        }
    } finally {
        Pop-Location
    }
}

# 3. Build Official .rhi One-Click Double-Click Installer Package (Rhino 7 / 8 / 9)
Write-Host "=== Building official .rhi installer ==="
Copy-Item $RhpSrc "$RhiStage\RoboJoint.rhp" -Force

$UsageTxt = @"
============================================================
  RoboJoint v$Version — Rhino 多轴机械臂运动与碰撞交线插件
  支持版本：Rhino 7 / Rhino 8 / Rhino 9（6轴 / 7轴及任意高自由度）
============================================================

【一键安装方式（任选其一）】

方式 1（最推荐）：双击运行 "一键安装_Install.bat"
  - 自动检测并调用 Rhino 官方插件安装程序，或自动部署到 Rhino 7 / 8 / 9 插件目录。

方式 2：直接双击 "RoboJoint_v$Version.rhi"
  - 按 Rhino 插件安装向导提示点击“下一步 -> 完成”即可。

方式 3（免安装直拖）：
  - 直接将 "RoboJoint.rhp" 拖入打开的 Rhino 7 / 8 / 9 视口即可立即加载。

【打开插件】
  安装完成并重启 Rhino 后，在命令行输入：
    RoboJointPanel
  即可打开侧边停靠控制面板。

【升级 / 避免 “ID 已被使用” 提示】
  如果电脑上曾从其他路径拖入过旧版 RoboJoint.rhp，请不要同时从两个不同目录加载。
  解决方法：
    1. 关闭 Rhino，使用本安装包的“一键安装_Install.bat”安装（或覆盖原路径文件）；
    2. 或在 Rhino 中打开「工具 -> 选项 -> 插件」，找到旧的 RoboJoint 取消勾选或卸载后重启再装。

【核心功能速览】
  1. 图层即关节：点 [+ 基座] / [+ 添加 Joint] 或 [一键建链]（默认 7 轴，支持 1~32 轴）。
     把零件放进对应图层即可，无需逐个零件绑定！
  2. 绑定旋转轴：点每个关节行的 [设轴]，拾取现有直线或用 [两点画轴] 直接绘制中心线。
  3. FK 正向运动：拖动滑块或输入角度，下游连杆及轴线级联随动。
  4. IK 末端牵引：点 [末端拖拽牵引 (IK Drag)] 拖动末端，前级关节自动牵引跟随；
     勾选 [IK 锁末端姿态] 可在 6 轴 / 7 轴及更高自由度下保持末端朝向，并自动启用零空间防限位优化。
  5. 碰撞交线 + 归零贴合：点 [检测碰撞并生成相交线] 或 [单轴扫掠出交线]；
     点 [全部归零 Reset] 后，零件精准回 0 位，相交线自动随各自碰撞零件回到 0 位表面方便修模！
  6. 导出 MuJoCo URDF (Binary STL)：
     - 点击各关节行的 [质量] 按钮，可设置手动质量（优先）、材料密度（辅助自动计算）、
       以及独立修正质心 CoM (m) 与 3×3 惯性张量 (kg·m²)，实时校验正定性与三角不等式。
     - 点击 [导出 MuJoCo URDF (STL)] 自动完成单位转米、局部坐标归位、双份视觉/碰撞 STL 写出
       并自动注入 <mujoco><compiler meshdir="meshes" balanceinertia="true" .../></mujoco>，
       导出文件夹可直接加载到 MuJoCo！

【命令行快捷指令】
  RoboJointPanel       打开侧边面板
  RoboJointCreateChain 一键创建 N 轴串联图层链（如 6 / 7 / 10 轴）
  RoboJointAdd         在当前图层下新建子关节图层
  RoboJointSetAxis     为关节绑定或两点绘制旋转轴线
  RoboJointIK          视口交互式末端拖拽牵引
  RoboJointCollide     检测碰撞并生成双份绑定相交线
  RoboJointReset       全部归零（交线随零件回到 0 位表面）
  RoboJointExportURDF  导出 MuJoCo URDF 与二进制 STL 网格
============================================================
"@
[System.IO.File]::WriteAllText("$RhiStage\README.txt", $UsageTxt, (New-Object System.Text.UTF8Encoding $true))

$RhiOutFile = "$ReleaseDir\RoboJoint_v$Version.rhi"
$RhiTempZip = "$StageDir\RoboJoint_v$Version.rhi.zip"
Add-Type -AssemblyName System.IO.Compression.FileSystem
if (Test-Path $RhiTempZip) { Remove-Item $RhiTempZip -Force }
[System.IO.Compression.ZipFile]::CreateFromDirectory($RhiStage, $RhiTempZip)
Copy-Item $RhiTempZip $RhiOutFile -Force
Write-Host "SUCCESS: $RhiOutFile ($((Get-Item $RhiOutFile).Length) bytes)"

# 4. Build One-Click Installer Batch Script (GBK/UTF-8 safe with chcp 65001)
$InstallBat = @"
@echo off
chcp 65001 >nul
setlocal EnableDelayedExpansion

echo ============================================================
echo   RoboJoint v$Version 一键安装程序 (Rhino 7 / 8 / 9 通用)
echo ============================================================
echo.

set "SCRIPT_DIR=%~dp0"
set "RHI_FILE=%SCRIPT_DIR%RoboJoint_v$Version.rhi"
set "RHP_FILE=%SCRIPT_DIR%RoboJoint.rhp"

if not exist "%RHP_FILE%" (
    echo [错误] 未找到 RoboJoint.rhp，请先将压缩包完整解压后再运行本安装脚本！
    pause
    exit /b 1
)

echo [提示] 安装前请先关闭正在运行的 Rhino 窗口，避免旧版本占用导致“ID 已被使用”。
echo.

set "RHIEXEC="
if exist "C:\Program Files\McNeel\Rhino Installer Engine\x64\rhiexec.exe" (
    set "RHIEXEC=C:\Program Files\McNeel\Rhino Installer Engine\x64\rhiexec.exe"
) else if exist "C:\Program Files (x86)\McNeel\Rhino Installer Engine\x64\rhiexec.exe" (
    set "RHIEXEC=C:\Program Files (x86)\McNeel\Rhino Installer Engine\x64\rhiexec.exe"
)

if defined RHIEXEC if exist "%RHI_FILE%" (
    echo 检测到 Rhino 官方插件安装引擎，正在启动一键安装向导...
    echo 请在弹出窗口中点击“下一步”完成安装。
    echo.
    "%RHIEXEC%" "%RHI_FILE%"
    echo.
    echo ============================================================
    echo 安装向导已结束！
    echo 启动 Rhino 7 / 8 / 9 后，在命令行输入 RoboJointPanel 即可使用。
    echo ============================================================
    pause
    exit /b 0
)

echo 未检测到 Rhino Installer Engine，自动改用标准包目录部署...
set "INSTALLED=0"
for %%V in (7.0 8.0 9.0) do (
    if exist "%APPDATA%\McNeel\Rhinoceros\%%V" (
        set "TARGET_DIR=%APPDATA%\McNeel\Rhinoceros\packages\%%V\RoboJoint\$Version"
        if not exist "!TARGET_DIR!" mkdir "!TARGET_DIR!"
        copy /Y "%RHP_FILE%" "!TARGET_DIR!\RoboJoint.rhp" >nul
        echo   [已部署] Rhino %%V -^> !TARGET_DIR!\RoboJoint.rhp
        set "INSTALLED=1"
    )
)

if "!INSTALLED!"=="0" (
    set "TARGET_DIR=%APPDATA%\McNeel\Rhinoceros\packages\7.0\RoboJoint\$Version"
    if not exist "!TARGET_DIR!" mkdir "!TARGET_DIR!"
    copy /Y "%RHP_FILE%" "!TARGET_DIR!\RoboJoint.rhp" >nul
    echo   [已部署] 默认目录 -^> !TARGET_DIR!\RoboJoint.rhp
)

echo.
echo ============================================================
echo 安装完成！请重启 Rhino，然后在命令行输入：RoboJointPanel
echo （若首次未自动加载，也可直接将本文件夹中的 RoboJoint.rhp 拖入 Rhino 窗口）
echo ============================================================
pause
"@
[System.IO.File]::WriteAllText("$BundleStage\一键安装_Install.bat", $InstallBat, (New-Object System.Text.UTF8Encoding $false))

# Populate Shareable Bundle Folder
Copy-Item $RhiOutFile "$BundleStage\RoboJoint_v$Version.rhi" -Force
Copy-Item $RhpSrc "$BundleStage\RoboJoint.rhp" -Force
if ($YakOutFile -and (Test-Path $YakOutFile)) {
    Copy-Item $YakOutFile "$BundleStage\$(Split-Path -Leaf $YakOutFile)" -Force
}
[System.IO.File]::WriteAllText("$BundleStage\使用说明.txt", $UsageTxt, (New-Object System.Text.UTF8Encoding $true))

# Zip final shareable release bundle
$FinalZip = "$ReleaseDir\RoboJoint_v${Version}_一键安装包.zip"
if (Test-Path $FinalZip) { Remove-Item $FinalZip -Force }
[System.IO.Compression.ZipFile]::CreateFromDirectory($BundleStage, $FinalZip)

# Clean staging folder
Remove-Item $StageDir -Recurse -Force

Write-Host ""
Write-Host "=== RELEASE PACKAGES READY ==="
Get-ChildItem $ReleaseDir | Select-Object Name, Length
