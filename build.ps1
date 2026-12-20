param(
    [string]$Configuration = "Release"
)

$ErrorActionPreference = "Stop"

$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$Csc = "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\MSBuild\Current\Bin\Roslyn\csc.exe"
$FxDir = "C:\Windows\Microsoft.NET\Framework64\v4.0.30319"

if (!(Test-Path $Csc)) {
    throw "Roslyn csc.exe not found at $Csc"
}

$Sources = @(
    "$Root\Properties\AssemblyInfo.cs",
    "$Root\Core\JointNode.cs",
    "$Root\Core\KinematicTree.cs",
    "$Root\Core\PoseEngine.cs",
    "$Root\Core\IkSolver.cs",
    "$Root\Core\CollisionEngine.cs",
    "$Root\Core\UrdfExporter.cs",
    "$Root\Interaction\AxisPreviewConduit.cs",
    "$Root\Interaction\IkDragTool.cs",
    "$Root\UI\LinkInertiaDialog.cs",
    "$Root\UI\UrdfExportDialog.cs",
    "$Root\UI\RoboJointPanel.cs",
    "$Root\Commands\RoboJointCommands.cs",
    "$Root\RoboJointPlugin.cs"
)

function Build-Target {
    param(
        [string]$Name,
        [string]$RhinoLibDir,
        [string]$OutPath
    )

    $OutDir = Split-Path -Parent $OutPath
    New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

    Write-Host "=== Building $Name -> $OutPath ==="

    $ArgsList = @(
        "/nologo",
        "/target:library",
        "/platform:anycpu",
        "/optimize+",
        "/debug:portable",
        "/langversion:latest",
        "/nostdlib+",
        "/out:$OutPath",
        "/r:$FxDir\mscorlib.dll",
        "/r:$FxDir\System.dll",
        "/r:$FxDir\System.Core.dll",
        "/r:$FxDir\System.Drawing.dll",
        "/r:$FxDir\System.ObjectModel.dll",
        "/r:$FxDir\System.Runtime.dll",
        "/r:$FxDir\System.Xml.dll",
        "/r:$FxDir\netstandard.dll",
        "/r:$RhinoLibDir\RhinoCommon.dll",
        "/r:$RhinoLibDir\Rhino.UI.dll",
        "/r:$RhinoLibDir\Eto.dll"
    ) + $Sources

    & $Csc @ArgsList
    if ($LASTEXITCODE -ne 0) {
        throw "Compilation failed for $Name (exit code $LASTEXITCODE)"
    }
    Write-Host "SUCCESS: $OutPath ($((Get-Item $OutPath).Length) bytes)"
}

$Version = "1.2.0"

function Try-CopyIfUnlocked {
    param([string]$Src, [string]$Dst)
    try {
        $DstDir = Split-Path -Parent $Dst
        New-Item -ItemType Directory -Force -Path $DstDir | Out-Null
        Copy-Item -Path $Src -Destination $Dst -Force -ErrorAction Stop
        Write-Host "  Updated latest copy: $Dst"
    } catch {
        Write-Warning "  Skipped updating $Dst (file currently loaded by a running Rhino instance)."
    }
}

# 1. Rhino 7 (compatible with Rhino 7, 8, and 9)
$Rhino7Lib = "$Root\libs\rhino7\extracted\lib\net45"
if (Test-Path "$Rhino7Lib\RhinoCommon.dll") {
    $Out7 = "$Root\dist\v$Version\Rhino7_8_9\RoboJoint.rhp"
    Build-Target -Name "Rhino 7 / 8 / 9 Universal (RhinoCommon 7.0)" -RhinoLibDir $Rhino7Lib -OutPath $Out7
    Try-CopyIfUnlocked -Src $Out7 -Dst "$Root\dist\Rhino7_8_9\RoboJoint.rhp"
} else {
    Write-Warning "Rhino 7 reference assemblies not found at $Rhino7Lib"
}

# 2. Rhino 9 Native
$Rhino9Lib = "C:\Program Files\Rhino 9\System"
if (Test-Path "$Rhino9Lib\RhinoCommon.dll") {
    $Out9 = "$Root\dist\v$Version\Rhino9\RoboJoint.rhp"
    Build-Target -Name "Rhino 9 Native (RhinoCommon 9.2)" -RhinoLibDir $Rhino9Lib -OutPath $Out9
    Try-CopyIfUnlocked -Src $Out9 -Dst "$Root\dist\Rhino9\RoboJoint.rhp"
} else {
    Write-Warning "Rhino 9 reference assemblies not found at $Rhino9Lib"
}
