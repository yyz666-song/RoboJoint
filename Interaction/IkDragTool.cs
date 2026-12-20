using System;
using System.Collections.Generic;
using Rhino;
using Rhino.Commands;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;
using RoboJoint.Core;

namespace RoboJoint.Interaction
{
    /// <summary>
    /// Interactive Rhino viewport tool that lets the user drag an end-effector (or any chosen joint)
    /// in 3D space while upstream joints automatically follow via Damped Least Squares IK
    /// with Null-Space Redundancy Optimization (supporting 3-DOF..6-DOF, 7-DOF, and higher-DOF arms).
    /// </summary>
    public static class IkDragTool
    {
        public static Result RunInteractiveDrag(
            RhinoDoc doc,
            KinematicTree tree,
            JointNode endNode,
            AxisPreviewConduit conduit,
            bool keepOrientation = false,
            Action onPoseCommitted = null)
        {
            if (doc == null || tree == null || endNode == null)
                return Result.Failure;

            var chain = KinematicTree.GetChainToRoot(endNode);
            int movableCount = 0;
            foreach (var n in chain)
            {
                if (!n.IsBase && !n.IsLocked && n.HasValidAxis)
                    movableCount++;
            }

            if (movableCount == 0)
            {
                RhinoApp.WriteLine("[RoboJoint] 当前链条上没有可动关节（请先为关节设置旋转轴线，且确保未锁定）。");
                return Result.Nothing;
            }

            // Step 1: Pick TCP grip point on the end-effector (Enter uses auto-estimated center)
            Point3d defaultTcp = KinematicTree.EstimateCurrentTcp(doc, endNode);
            Point3d pickedTcpWorld = defaultTcp;

            using (var gpStart = new GetPoint())
            {
                gpStart.SetCommandPrompt($"点选 [{endNode.Name}] 上的末端牵引点 (当前 {movableCount} 自由度，按 Enter 使用默认中心点)");
                gpStart.AcceptNothing(true);
                gpStart.SetBasePoint(defaultTcp, false);

                var res = gpStart.Get();
                if (res == GetResult.Point)
                {
                    pickedTcpWorld = gpStart.Point();
                }
                else if (res != GetResult.Nothing)
                {
                    return Result.Cancel;
                }
            }

            // Convert world TCP & starting orientation frame into 0-pose coordinates
            Transform invEnd = Transform.Identity;
            if (!endNode.AppliedTransform.TryGetInverse(out invEnd))
                invEnd = Transform.Identity;

            Point3d tcpZeroPose = invEnd * pickedTcpWorld;

            // Define current world TCP orientation frame (aligned with WorldXY at grab start)
            Plane startWorldFrame = new Plane(pickedTcpWorld, Vector3d.XAxis, Vector3d.YAxis);
            Vector3d zeroX = invEnd * startWorldFrame.XAxis;
            Vector3d zeroY = invEnd * startWorldFrame.YAxis;
            zeroX.Unitize();
            zeroY.Unitize();
            Plane tcpFrameZeroPose = new Plane(tcpZeroPose, zeroX, zeroY);

            bool use6D = keepOrientation && movableCount >= 6;
            if (keepOrientation && movableCount < 6)
            {
                RhinoApp.WriteLine($"[RoboJoint] 当前可动关节为 {movableCount} 轴（<6轴），自动切换为 3-DOF 位置牵引模式。");
            }

            // Step 2: Interactive drag loop (click to commit pose, toggle KeepOrientation, Enter/Esc to finish)
            double[] committedAngles = CaptureChainAngles(chain);
            bool anyCommitted = false;

            try
            {
                while (true)
                {
                    // Refresh preview meshes from current applied RhinoDoc pose
                    conduit.BeginIkPreview(doc, tree);
                    conduit.IkTcpCurrent = endNode.ComputedTransform * tcpZeroPose;
                    conduit.IkTcpTarget = conduit.IkTcpCurrent;
                    conduit.IkShowOrientationTriad = use6D;
                    conduit.IkTcpFrame = startWorldFrame;

                    using (var gpDrag = new IkDragGetPoint(
                        tree, chain, tcpFrameZeroPose, startWorldFrame, conduit, committedAngles, use6D))
                    {
                        var optKeepOri = new OptionToggle(use6D, "Off", "On");
                        if (movableCount >= 6)
                            gpDrag.AddOptionToggle("KeepOrientation", ref optKeepOri);

                        string modeTag = use6D
                            ? (movableCount >= 7 ? $"6-DOF保姿+{movableCount - 6}维零空间优化" : "6-DOF保姿")
                            : (movableCount > 3 ? $"3-DOF位置+{movableCount - 3}维零空间优化" : "3-DOF位置");

                        gpDrag.SetCommandPrompt($"拖动 [{endNode.Name}] ({movableCount}轴 / {modeTag}) — 左键确认，Ctrl升降Z，Enter/Esc结束");
                        gpDrag.AcceptNothing(true);

                        var res = gpDrag.Get();
                        if (res == GetResult.Option)
                        {
                            use6D = optKeepOri.CurrentValue;
                            // Update locked orientation frame to current committed pose when switching modes
                            Point3d curTcp = endNode.AppliedTransform * tcpZeroPose;
                            Vector3d curX = endNode.AppliedTransform * tcpFrameZeroPose.XAxis;
                            Vector3d curY = endNode.AppliedTransform * tcpFrameZeroPose.YAxis;
                            curX.Unitize();
                            curY.Unitize();
                            startWorldFrame = new Plane(curTcp, curX, curY);
                            RestoreChainAngles(tree, chain, committedAngles);
                            conduit.EndIkPreview();
                            continue;
                        }
                        else if (res == GetResult.Point)
                        {
                            gpDrag.SolveTo(gpDrag.Point());
                            conduit.EndIkPreview();

                            PoseEngine.ApplyPose(doc, tree, recordUndo: true, redraw: true);
                            committedAngles = CaptureChainAngles(chain);

                            // Keep orientation locked to same world axes at new position
                            Point3d newTcp = endNode.AppliedTransform * tcpZeroPose;
                            Vector3d newX = endNode.AppliedTransform * tcpFrameZeroPose.XAxis;
                            Vector3d newY = endNode.AppliedTransform * tcpFrameZeroPose.YAxis;
                            newX.Unitize();
                            newY.Unitize();
                            startWorldFrame = new Plane(newTcp, newX, newY);

                            anyCommitted = true;
                            onPoseCommitted?.Invoke();
                        }
                        else
                        {
                            RestoreChainAngles(tree, chain, committedAngles);
                            conduit.EndIkPreview();
                            doc.Views.Redraw();
                            break;
                        }
                    }
                }
            }
            finally
            {
                conduit.EndIkPreview();
                doc.Views.Redraw();
            }

            return anyCommitted ? Result.Success : Result.Cancel;
        }

        private static double[] CaptureChainAngles(IList<JointNode> chain)
        {
            double[] arr = new double[chain.Count];
            for (int i = 0; i < chain.Count; i++)
                arr[i] = chain[i].AngleDeg;
            return arr;
        }

        private static void RestoreChainAngles(KinematicTree tree, IList<JointNode> chain, double[] angles)
        {
            for (int i = 0; i < chain.Count && i < angles.Length; i++)
                chain[i].AngleDeg = angles[i];
            tree.ComputeForwardKinematics();
        }

        private class IkDragGetPoint : GetPoint
        {
            private readonly KinematicTree _tree;
            private readonly List<JointNode> _chain;
            private readonly Plane _tcpFrameZeroPose;
            private readonly Plane _lockedWorldOrientation;
            private readonly AxisPreviewConduit _conduit;
            private readonly bool _use6D;
            private double[] _currentAngles;

            public IkDragGetPoint(
                KinematicTree tree,
                List<JointNode> chain,
                Plane tcpFrameZeroPose,
                Plane lockedWorldOrientation,
                AxisPreviewConduit conduit,
                double[] initialAngles,
                bool use6D)
            {
                _tree = tree;
                _chain = chain;
                _tcpFrameZeroPose = tcpFrameZeroPose;
                _lockedWorldOrientation = lockedWorldOrientation;
                _conduit = conduit;
                _use6D = use6D;
                _currentAngles = (double[])initialAngles.Clone();
            }

            public void SolveTo(Point3d targetWorld)
            {
                IkResult ik;
                if (_use6D)
                {
                    Plane targetFrame = new Plane(
                        targetWorld,
                        _lockedWorldOrientation.XAxis,
                        _lockedWorldOrientation.YAxis);

                    ik = IkSolver.SolvePose6D(
                        _chain,
                        _tcpFrameZeroPose,
                        targetFrame,
                        _currentAngles,
                        maxIterations: 45,
                        positionTolerance: 1e-2,
                        orientationToleranceDeg: 0.25,
                        enableNullSpace: true);
                }
                else
                {
                    ik = IkSolver.SolvePosition(
                        _chain,
                        _tcpFrameZeroPose.Origin,
                        targetWorld,
                        _currentAngles,
                        maxIterations: 45,
                        positionTolerance: 1e-2,
                        enableNullSpace: true);
                }

                _currentAngles = ik.SolvedAnglesDeg;
                for (int i = 0; i < _chain.Count; i++)
                    _chain[i].AngleDeg = _currentAngles[i];

                _tree.ComputeForwardKinematics();
                _conduit.IkTcpCurrent = ik.AchievedTcp;
                _conduit.IkTcpTarget = targetWorld;
                _conduit.IkTcpFrame = ik.AchievedFrame;
                _conduit.IkShowOrientationTriad = _use6D;
                _conduit.IkOrientationErrorDeg = ik.FinalOrientationErrorDeg;
            }

            protected override void OnDynamicDraw(GetPointDrawEventArgs e)
            {
                SolveTo(e.CurrentPoint);
                base.OnDynamicDraw(e);
            }
        }
    }
}
