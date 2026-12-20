using System;
using System.Collections.Generic;
using System.Drawing;
using Rhino;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;
using RoboJoint.Core;

namespace RoboJoint.Interaction
{
    /// <summary>
    /// Draws rotation axes, joint angle labels, and (when IK dragging is active) a 60fps
    /// real-time shaded mesh preview of the moving robot arm without mutating RhinoDoc.
    /// </summary>
    public class AxisPreviewConduit : DisplayConduit
    {
        public bool ShowAxes { get; set; } = true;
        public Guid SelectedLayerId { get; set; } = Guid.Empty;

        // Live IK preview state (active only while dragging)
        public bool IsIkPreviewActive { get; private set; }
        public Point3d IkTcpCurrent { get; set; } = Point3d.Unset;
        public Point3d IkTcpTarget { get; set; } = Point3d.Unset;
        public Plane IkTcpFrame { get; set; } = Plane.Unset;
        public bool IkShowOrientationTriad { get; set; }
        public double IkOrientationErrorDeg { get; set; }

        private KinematicTree _cachedTree;
        private readonly HashSet<Guid> _suppressedObjectIds = new HashSet<Guid>();
        private readonly List<PreviewJointMeshes> _previewJoints = new List<PreviewJointMeshes>();

        private class PreviewJointMeshes
        {
            public JointNode Node;
            public Transform AppliedInverse;
            public List<Mesh> Meshes = new List<Mesh>();
            public DisplayMaterial Material;
            public Color WireColor;
        }

        public void UpdateTree(KinematicTree tree)
        {
            _cachedTree = tree;
        }

        /// <summary>
        /// Captures render meshes of all joint layers so IK dragging renders smoothly at 60fps
        /// without modifying Rhino document objects until the user clicks to commit.
        /// </summary>
        public void BeginIkPreview(RhinoDoc doc, KinematicTree tree)
        {
            EndIkPreview();
            if (doc == null || tree == null) return;

            _cachedTree = tree;
            _suppressedObjectIds.Clear();
            _previewJoints.Clear();

            foreach (var node in tree.Nodes)
            {
                if (node.IsBase) continue;

                Transform invApplied = Transform.Identity;
                node.AppliedTransform.TryGetInverse(out invApplied);

                var layer = doc.Layers.FindId(node.LayerId);
                Color layerColor = (layer != null) ? layer.Color : Color.SteelBlue;

                var pj = new PreviewJointMeshes
                {
                    Node = node,
                    AppliedInverse = invApplied,
                    Material = new DisplayMaterial(layerColor, 0.12),
                    WireColor = Color.FromArgb(40, 40, 40)
                };

                var objs = KinematicTree.GetOwnedObjects(doc, node);
                foreach (var obj in objs)
                {
                    if (obj == null || obj.IsDeleted || !obj.Visible) continue;
                    _suppressedObjectIds.Add(obj.Id);

                    if (obj.Id == node.AxisObjectId) continue;
                    if (obj.Attributes.UserDictionary.GetBool(JointNode.KeyIsCollisionCurve, false)) continue;

                    CollectPreviewMeshes(obj, pj.Meshes);
                }

                _previewJoints.Add(pj);
            }

            IsIkPreviewActive = true;
            Enabled = true;
        }

        public void EndIkPreview()
        {
            IsIkPreviewActive = false;
            IkTcpCurrent = Point3d.Unset;
            IkTcpTarget = Point3d.Unset;
            IkTcpFrame = Plane.Unset;
            IkShowOrientationTriad = false;
            IkOrientationErrorDeg = 0.0;
            _suppressedObjectIds.Clear();
            _previewJoints.Clear();
            Enabled = ShowAxes;
        }

        private static void CollectPreviewMeshes(RhinoObject obj, List<Mesh> output)
        {
            if (obj is MeshObject mo && mo.MeshGeometry != null)
            {
                output.Add(mo.MeshGeometry.DuplicateMesh());
                return;
            }

            var renderMeshes = obj.GetMeshes(MeshType.Render);
            if (renderMeshes != null && renderMeshes.Length > 0)
            {
                foreach (var rm in renderMeshes)
                {
                    if (rm != null && rm.Vertices.Count > 0)
                        output.Add(rm.DuplicateMesh());
                }
                return;
            }

            // Fallback: quickly mesh Brep / Extrusion if render mesh hasn't been generated yet
            Brep brep = null;
            if (obj.Geometry is Brep b) brep = b;
            else if (obj.Geometry is Extrusion ext) brep = ext.ToBrep(true);
            else if (obj.Geometry is SubD subd) brep = subd.ToBrep(new SubDToBrepOptions());

            if (brep != null)
            {
                var created = Mesh.CreateFromBrep(brep, MeshingParameters.FastRenderMesh);
                if (created != null)
                {
                    foreach (var m in created)
                    {
                        if (m != null && m.Vertices.Count > 0)
                            output.Add(m);
                    }
                }
            }
        }

        protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
        {
            base.CalculateBoundingBox(e);
            if (_cachedTree == null) return;

            foreach (var node in _cachedTree.Nodes)
            {
                if (node.HasValidAxis && KinematicTree.GetCurrentWorldAxis(node, out var o, out var _))
                {
                    e.IncludeBoundingBox(new BoundingBox(
                        o - new Vector3d(50, 50, 50),
                        o + new Vector3d(50, 50, 50)));
                }
            }

            if (IsIkPreviewActive && IkTcpTarget.IsValid)
            {
                e.IncludeBoundingBox(new BoundingBox(
                    IkTcpTarget - new Vector3d(50, 50, 50),
                    IkTcpTarget + new Vector3d(50, 50, 50)));
            }
        }

        protected override void PreDrawObject(DrawObjectEventArgs e)
        {
            if (IsIkPreviewActive && e.RhinoObject != null && _suppressedObjectIds.Contains(e.RhinoObject.Id))
            {
                // Suppress drawing the original stationary pose while live IK preview renders the moved pose
                e.DrawObject = false;
            }
        }

        protected override void PostDrawObjects(DrawEventArgs e)
        {
            if (!IsIkPreviewActive || _previewJoints.Count == 0) return;

            foreach (var pj in _previewJoints)
            {
                Transform delta = pj.Node.ComputedTransform * pj.AppliedInverse;
                e.Display.PushModelTransform(delta);
                try
                {
                    foreach (var mesh in pj.Meshes)
                    {
                        e.Display.DrawMeshShaded(mesh, pj.Material);
                    }
                }
                finally
                {
                    e.Display.PopModelTransform();
                }
            }
        }

        protected override void DrawOverlay(DrawEventArgs e)
        {
            if (_cachedTree == null) return;

            if (ShowAxes || IsIkPreviewActive)
            {
                double axisVisualLen = EstimateVisualAxisLength(e.Viewport);
                foreach (var node in _cachedTree.Nodes)
                {
                    if (node.IsBase || !node.HasValidAxis) continue;
                    if (!KinematicTree.GetCurrentWorldAxis(node, out var origin, out var dir)) continue;

                    bool isSelected = (node.LayerId == SelectedLayerId);
                    Color col = isSelected ? Color.FromArgb(255, 220, 0) : Color.FromArgb(0, 210, 255);
                    double len = axisVisualLen;

                    Point3d p0 = origin - dir * (len * 0.45);
                    Point3d p1 = origin + dir * (len * 0.55);
                    e.Display.DrawArrow(new Line(p0, p1), col, 14, 0.0);

                    // Draw subtle rotation arc ring around the axis
                    var plane = new Plane(origin, dir);
                    var arc = new Arc(plane, len * 0.22, Math.PI * 1.4);
                    e.Display.DrawArc(arc, col, isSelected ? 2 : 1);

                    // Draw joint name & current angle label
                    string label = $"{node.Name} ({node.AngleDeg:F1}°)";
                    e.Display.Draw2dText(label, col, p1, false, 13);
                }
            }

            if (IsIkPreviewActive && IkTcpCurrent.IsValid)
            {
                e.Display.DrawPoint(IkTcpCurrent, PointStyle.RoundControlPoint, 6, Color.LimeGreen);

                if (IkShowOrientationTriad && IkTcpFrame.IsValid)
                {
                    double triadLen = EstimateVisualAxisLength(e.Viewport) * 0.6;
                    e.Display.DrawArrow(new Line(IkTcpFrame.Origin, IkTcpFrame.Origin + IkTcpFrame.XAxis * triadLen), Color.Red, 10, 0.0);
                    e.Display.DrawArrow(new Line(IkTcpFrame.Origin, IkTcpFrame.Origin + IkTcpFrame.YAxis * triadLen), Color.LimeGreen, 10, 0.0);
                    e.Display.DrawArrow(new Line(IkTcpFrame.Origin, IkTcpFrame.Origin + IkTcpFrame.ZAxis * triadLen), Color.DodgerBlue, 10, 0.0);
                }

                if (IkTcpTarget.IsValid)
                {
                    e.Display.DrawPoint(IkTcpTarget, PointStyle.X, 6, Color.OrangeRed);
                    e.Display.DrawDottedLine(IkTcpCurrent, IkTcpTarget, Color.Orange);
                    double err = IkTcpCurrent.DistanceTo(IkTcpTarget);
                    string info = IkShowOrientationTriad
                        ? $"6-DOF TCP 误差: {err:F2} | 姿态误差: {IkOrientationErrorDeg:F1}°"
                        : $"TCP 误差: {err:F2}";
                    e.Display.Draw2dText(info, Color.LimeGreen, IkTcpCurrent, false, 13);
                }
            }
        }

        private double EstimateVisualAxisLength(RhinoViewport vp)
        {
            if (_cachedTree != null && _cachedTree.Nodes.Count >= 2)
            {
                BoundingBox bb = BoundingBox.Empty;
                foreach (var n in _cachedTree.Nodes)
                {
                    if (n.HasValidAxis)
                        bb.Union(n.ZeroAxisOrigin);
                }
                if (bb.IsValid && bb.Diagonal.Length > 1e-3)
                    return Math.Max(bb.Diagonal.Length * 0.16, 1.0);
            }
            return 80.0;
        }
    }
}
