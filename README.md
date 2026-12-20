# RoboJoint

**Layer-based N-DOF Robotic Arm Kinematics (FK/IK), Collision Intersection & MuJoCo URDF Exporter for Rhinoceros 3D (Rhino 7 / 8 / 9).**

面向机械臂与机器人结构设计师的 Rhino 原生 C# 插件（`.rhp`），无需导出到外部软件即可在 Rhino 内直接完成：**图层级联旋转（FK）、末端拖拽牵引（6/7/8+ 轴冗余 IK）、精确碰撞相交线生成、归零贴合修模，以及一键导出 MuJoCo URDF（Binary STL）**。

---

## 核心特性 (v1.2.0)

- **图层即关节（Layer = Joint）**
  - 利用 Rhino 原生父子图层树管理机械臂运动学链，支持一键创建 `6 轴 / 7 轴 / 10 轴+` 串联关节链，也支持直接绑定已有图层。
  - **零件无需逐个绑定**：放进该图层（及其非关节子图层）的 Brep / Extrusion / SubD / Mesh / Block 均自动随该关节旋转轴运动；所有配置随 `.3dm` 文件持久保存。
- **正向运动（FK）与高自由度逆向牵引（IK）**
  - **FK**：输入角度或拖动滑块，下游连杆与旋转轴线零漂移级联随动。
  - **IK**：支持 3-DOF 位置牵引与 **6-DOF 锁末端姿态牵引**；针对 **7 轴及更高自由度**自动启用零空间（Null-Space）姿态优化与防限位保护，视口 60fps 流畅预览。
- **精确碰撞检测 + 相交线自动随零件回 0 位表面**
  - 支持当前姿态检测与**单轴扫掠检测**，默认忽略相邻父子关节铰链处配合接触。
  - 为碰撞双方各生成一份带归属标记的精确相交线，点击 **Reset 归零**后，零件无漂移回到 0° 位，**所有相交线自动随各自碰撞零件精准贴回 0 位表面**，方便直接在 0 位修模、倒角和挖避让槽。
- **一键导出 MuJoCo URDF（Binary STL）**
  - 自动处理 0 位提取、单位转米（m）、角度转弧度、世界坐标转 Link 局部坐标及 ASCII 命名规范化。
  - **物理惯性混合体系**：**手动质量优先**（按闭合实体等比缩放惯量）→ **材料密度自动计算辅助**（内置铝/钢/碳纤/ABS/钛预设，开放曲面自动包围盒兜底）→ **质心 CoM 与 3×3 惯性张量允许独立修正**（内置正定性与三角不等式实时校验）。
  - 自动写入 `<mujoco><compiler meshdir="meshes" balanceinertia="true" .../></mujoco>`，支持按独立零件拆分碰撞 STL，导出文件夹可直接加载到 MuJoCo 仿真。

---

## 快速安装（推荐直接从 Releases 下载）

前往本仓库右侧 **[Releases](../../releases)** 下载最新 **`v1.2.0`** 安装包（支持 **Rhino 7 / Rhino 8 / Rhino 9**）：

1. **最省心（推荐）**：下载 `RoboJoint_v1.2.0_一键安装包.zip` → 解压 → 双击运行 **`一键安装_Install.bat`**。
2. **官方安装包**：下载 `RoboJoint_v1.2.0.rhi` → 直接双击按向导安装。
3. **免安装直拖**：解压后直接将 `RoboJoint.rhp` 拖入打开的 Rhino 窗口即可加载。

安装完成并重启 Rhino 后，在命令行输入 **`RoboJointPanel`** 即可打开侧边控制面板。

---

## 命令行指令一览

| 命令 | 说明 |
| :--- | :--- |
| `RoboJointPanel` | 打开 / 聚焦 RoboJoint 侧边停靠面板 |
| `RoboJointCreateChain` | 一键创建 N 轴串联关节图层链（如 6 / 7 / 10 轴） |
| `RoboJointAdd` | 在当前图层下新建子关节图层 |
| `RoboJointSetAxis` | 拾取现有直线或两点绘制关节旋转中心轴线 |
| `RoboJointIK` | 视口交互式末端拖拽牵引（支持 `KeepOrientation=On/Off`） |
| `RoboJointCollide` | 检测碰撞并生成双份绑定相交线 |
| `RoboJointReset` | 全部归零至 0°，并将所有交线带回各自零件 0 位表面 |
| `RoboJointExportURDF` | 打开 MuJoCo URDF（Binary STL）导出对话框 |

---

## 从源码编译

使用 Visual Studio 2022 或 .NET SDK 编译 `RoboJoint.csproj`（通过 NuGet 自动拉取 `RhinoCommon 7.0.20314.3001`，编译产物兼容 Rhino 7 / 8 / 9）：

```powershell
dotnet build RoboJoint.csproj -c Release
```

## License

[MIT License](LICENSE)
