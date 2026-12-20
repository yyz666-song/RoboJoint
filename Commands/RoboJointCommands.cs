using System;
using System.Linq;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;
using Rhino.UI;
using RoboJoint.Core;
using RoboJoint.Interaction;
using RoboJoint.UI;

namespace RoboJoint.Commands
{
    /// <summary>
    /// Opens or focuses the RoboJoint dockable control panel.
    /// </summary>
    public class RoboJointPanelCommand : Command
    {
        public override string EnglishName => "RoboJointPanel";

        protected override Result RunCommand(RhinoDoc doc, RunMode mode)
        {
            var panelId = RoboJointPanel.PanelId;
            if (!Panels.IsPanelVisible(panelId))
            {
                Panels.OpenPanel(panelId);
            }
            else
            {
                Panels.OpenPanel(panelId, true);
            }

            RoboJointPlugin.Instance?.RefreshAllPanels();
            return Result.Success;
        }
    }

    /// <summary>
    /// Creates a new child Joint layer under the current layer (or last joint).
    /// </summary>
    public class RoboJointAddCommand : Command
    {
        public override string EnglishName => "RoboJointAdd";

        protected override Result RunCommand(RhinoDoc doc, RunMode mode)
        {
            var curLayer = doc.Layers.CurrentLayer;
            Guid parentId = (curLayer != null && !curLayer.IsDeleted && JointNode.IsJointLayer(curLayer))
                ? curLayer.Id
                : Guid.Empty;

            Guid newId = KinematicTree.CreateJointLayer(doc, parentId, isBase: false);
            if (newId == Guid.Empty) return Result.Failure;

            var created = doc.Layers.FindId(newId);
            RhinoApp.WriteLine($"[RoboJoint] 已新建关节图层: {created?.FullPath}");
            RoboJointPlugin.Instance?.RefreshAllPanels();
            return Result.Success;
        }
    }

    /// <summary>
    /// Picks an existing straight curve or draws a 2-point line to serve as a Joint's rotation axis.
    /// </summary>
    public class RoboJointSetAxisCommand : Command
    {
        public override string EnglishName => "RoboJointSetAxis";

        protected override Result RunCommand(RhinoDoc doc, RunMode mode)
        {
            var tree = KinematicTree.BuildFromDocument(doc);
            JointNode target = ResolveTargetJoint(doc, tree);
            if (target == null)
            {
                RhinoApp.WriteLine("[RoboJoint] 未找到可设置轴线的 Joint 图层，请先在面板中新建或绑定 Joint。");
                return Result.Nothing;
            }

            using (var go = new GetObject())
            {
                go.SetCommandPrompt($"为 [{target.Name}] 选择旋转轴线 (直线/曲线)，或点击 [两点画轴]");
                go.GeometryFilter = ObjectType.Curve;
                go.SubObjectSelect = false;
                go.EnablePreSelect(false, true);
                int optTwoPoints = go.AddOption("TwoPoints", "两点画轴");

                var res = go.Get();
                if (res == GetResult.Object)
                {
                    var objRef = go.Object(0);
                    if (KinematicTree.BindAxisFromCurveObject(doc, target, objRef.ObjectId))
                    {
                        RhinoApp.WriteLine($"[RoboJoint] 已为 [{target.Name}] 绑定旋转轴线。");
                        RoboJointPlugin.Instance?.RefreshAllPanels();
                        doc.Views.Redraw();
                        return Result.Success;
                    }
                    RhinoApp.WriteLine("[RoboJoint] 所选曲线无法提取有效方向（起点与终点重合）。");
                    return Result.Failure;
                }
                else if (res == GetResult.Option && go.OptionIndex() == optTwoPoints)
                {
                    return PickTwoPointsAxis(doc, target);
                }
                else
                {
                    return Result.Cancel;
                }
            }
        }

        private static Result PickTwoPointsAxis(RhinoDoc doc, JointNode target)
        {
            Point3d p0, p1;
            using (var gp0 = new GetPoint())
            {
                gp0.SetCommandPrompt($"为 [{target.Name}] 指定旋转轴起点");
                if (gp0.Get() != GetResult.Point) return Result.Cancel;
                p0 = gp0.Point();
            }

            using (var gp1 = new GetPoint())
            {
                gp1.SetCommandPrompt($"为 [{target.Name}] 指定旋转轴终点 (决定右手法则正向)");
                gp1.SetBasePoint(p0, true);
                gp1.DrawLineFromPoint(p0, true);
                if (gp1.Get() != GetResult.Point) return Result.Cancel;
                p1 = gp1.Point();
            }

            Guid lineId = KinematicTree.CreateAndBindAxisLine(doc, target, p0, p1);
            if (lineId == Guid.Empty)
            {
                RhinoApp.WriteLine("[RoboJoint] 两点距离过近，无法创建旋转轴线。");
                return Result.Failure;
            }

            RhinoApp.WriteLine($"[RoboJoint] 已为 [{target.Name}] 创建并绑定旋转轴线。");
            RoboJointPlugin.Instance?.RefreshAllPanels();
            return Result.Success;
        }

        private static JointNode ResolveTargetJoint(RhinoDoc doc, KinematicTree tree)
        {
            var plugin = RoboJointPlugin.Instance;
            if (plugin != null && plugin.PendingTargetLayerId != Guid.Empty)
            {
                var found = tree.FindByLayerId(plugin.PendingTargetLayerId);
                plugin.PendingTargetLayerId = Guid.Empty;
                if (found != null && !found.IsBase) return found;
            }

            var cur = doc.Layers.CurrentLayer;
            if (cur != null)
            {
                var found = tree.FindByLayerId(cur.Id);
                if (found != null && !found.IsBase) return found;
            }

            return tree.Nodes.FirstOrDefault(n => !n.IsBase);
        }
    }

    /// <summary>
    /// Interactive end-effector dragging with live Damped Least Squares IK.
    /// </summary>
    public class RoboJointIkCommand : Command
    {
        public override string EnglishName => "RoboJointIK";

        protected override Result RunCommand(RhinoDoc doc, RunMode mode)
        {
            var plugin = RoboJointPlugin.Instance;
            if (plugin == null) return Result.Failure;

            var tree = KinematicTree.BuildFromDocument(doc);
            JointNode endNode = null;

            if (plugin.PendingTargetLayerId != Guid.Empty)
            {
                endNode = tree.FindByLayerId(plugin.PendingTargetLayerId);
                plugin.PendingTargetLayerId = Guid.Empty;
            }

            if (endNode == null || endNode.IsBase)
            {
                endNode = tree.Nodes
                    .Where(n => !n.IsBase && n.HasValidAxis)
                    .OrderByDescending(n => n.Depth)
                    .FirstOrDefault();
            }

            if (endNode == null)
            {
                RhinoApp.WriteLine("[RoboJoint] 没有可用于 IK 拖拽的旋转关节，请先添加 Joint 并绑定旋转轴。");
                return Result.Nothing;
            }

            var res = IkDragTool.RunInteractiveDrag(doc, tree, endNode, plugin.Conduit, plugin.PendingIkKeepOrientation, () =>
            {
                plugin.SyncAllPanels($"IK 拖拽已更新 [{endNode.Name}] 姿态。");
            });

            plugin.SyncAllPanels();
            return res;
        }
    }

    /// <summary>
    /// Detects collisions between joint layers and outputs dual-attached intersection curves.
    /// </summary>
    public class RoboJointCollideCommand : Command
    {
        public override string EnglishName => "RoboJointCollide";

        protected override Result RunCommand(RhinoDoc doc, RunMode mode)
        {
            var tree = KinematicTree.BuildFromDocument(doc);
            if (tree.Nodes.Count < 2)
            {
                RhinoApp.WriteLine("[RoboJoint] 至少需要 2 个关节/基座图层才能进行碰撞检测。");
                return Result.Nothing;
            }

            var report = CollisionEngine.CheckCurrentPose(doc, tree, ignoreAdjacentJoints: true, includeExternalLayers: false);
            if (report.Collisions.Count == 0)
            {
                RhinoApp.WriteLine("[RoboJoint] 当前姿态未检测到碰撞。");
                RoboJointPlugin.Instance?.SyncAllPanels("当前姿态未检测到碰撞。");
            }
            else
            {
                string msg = $"检测到 {report.Collisions.Count} 组碰撞，共生成 {report.TotalCurvesCreated} 条交线（已绑定至各自零件，Reset 后自动回到0位表面）。";
                RhinoApp.WriteLine("[RoboJoint] " + msg);
                RoboJointPlugin.Instance?.SyncAllPanels(msg);
            }

            return Result.Success;
        }
    }

    /// <summary>
    /// Batch-creates an N-DOF serial robot arm layer chain (e.g., 6-axis, 7-axis, 10-axis).
    /// </summary>
    public class RoboJointCreateChainCommand : Command
    {
        public override string EnglishName => "RoboJointCreateChain";

        protected override Result RunCommand(RhinoDoc doc, RunMode mode)
        {
            int dof = 7;
            var res = RhinoGet.GetInteger("输入要创建的旋转关节自由度数 (如 6 / 7 / 8 / 10)", true, ref dof, 1, 64);
            if (res != Result.Success) return res;

            Guid leafId = KinematicTree.CreateSerialChain(doc, dof, includeBase: true);
            if (leafId == Guid.Empty) return Result.Failure;

            RhinoApp.WriteLine($"[RoboJoint] 已一键创建 Base + {dof} 轴串联关节图层链。");
            RoboJointPlugin.Instance?.RefreshAllPanels();
            return Result.Success;
        }
    }

    /// <summary>
    /// Opens the MuJoCo-ready URDF + Binary STL export dialog.
    /// </summary>
    public class RoboJointExportUrdfCommand : Command
    {
        public override string EnglishName => "RoboJointExportURDF";

        protected override Result RunCommand(RhinoDoc doc, RunMode mode)
        {
            var tree = KinematicTree.BuildFromDocument(doc);
            if (tree.Nodes.Count == 0)
            {
                RhinoApp.WriteLine("[RoboJoint] 当前文档没有可导出的 Joint / Base 图层。");
                return Result.Nothing;
            }

            using (var dlg = new UrdfExportDialog(doc, tree))
            {
                var report = dlg.ShowModal(RhinoEtoApp.MainWindow);
                if (report != null && report.Success)
                {
                    RhinoApp.WriteLine($"[RoboJoint] URDF 已导出至: {report.UrdfFilePath} (连杆:{report.LinkCount}, 关节:{report.JointCount}, STL:{report.StlFileCount}, 总质量:{report.TotalMassKg:F4} kg)");
                    return Result.Success;
                }
            }
            return Result.Cancel;
        }
    }

    /// <summary>
    /// Resets all joints to 0° while transforming all collision curves back onto each colliding part's 0-position surface.
    /// </summary>
    public class RoboJointResetCommand : Command
    {
        public override string EnglishName => "RoboJointReset";

        protected override Result RunCommand(RhinoDoc doc, RunMode mode)
        {
            var tree = KinematicTree.BuildFromDocument(doc);
            PoseEngine.ResetAllToZero(doc, tree, redraw: true);
            RhinoApp.WriteLine("[RoboJoint] 所有关节已归零至 0° 位，碰撞相交线已随各自零件精准贴回 0 位表面。");
            RoboJointPlugin.Instance?.RefreshAllPanels();
            return Result.Success;
        }
    }
}
