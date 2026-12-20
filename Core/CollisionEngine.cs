using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;

namespace RoboJoint.Core
{
    public class CollisionPairInfo
    {
        public string LayerAName { get; set; }
        public string LayerBName { get; set; }
        public Guid LayerAId { get; set; }
        public Guid LayerBId { get; set; }
        public int CurveCount { get; set; }
        public string PoseLabel { get; set; }
    }

    public class CollisionReport
    {
        public List<CollisionPairInfo> Collisions { get; } = new List<CollisionPairInfo>();
        public int TotalCurvesCreated { get; set; }
        public HashSet<Guid> CollidingLayerIds { get; } = new HashSet<Guid>();
    }

    /// <summary>
    /// Detects geometric intersections between joint layers (Brep, Extrusion, SubD, Mesh, Blocks)
    /// and generates owner-tagged intersection curves that stay rigidly glued to each colliding part
    /// and automatically return onto each part's 0-position surface upon Reset.
    /// </summary>
    public static class CollisionEngine
    {
        private class ColliderShape
        {
            public Guid SourceObjectId;
            public Brep Brep;
            public Mesh Mesh;
            public BoundingBox BBox;

            public Mesh GetOrBuildMesh()
            {
                if (Mesh != null) return Mesh;
                if (Brep == null) return null;
                var meshes = Mesh.CreateFromBrep(Brep, MeshingParameters.FastRenderMesh);
                if (meshes == null || meshes.Length == 0) return null;
                var joined = new Mesh();
                foreach (var m in meshes)
                {
                    if (m != null) joined.Append(m);
                }
                Mesh = joined.Vertices.Count > 0 ? joined : null;
                return Mesh;
            }
        }

        private class LayerColliderGroup
        {
            public Guid LayerId;
            public string LayerName;
            public JointNode Node; // null if static external obstacle layer
            public List<ColliderShape> Shapes = new List<ColliderShape>();
            public BoundingBox GroupBBox = BoundingBox.Empty;
        }

        private static readonly Color[] CollisionPalette = new[]
        {
            Color.FromArgb(239, 68, 68),   // Red
            Color.FromArgb(249, 115, 22),  // Orange
            Color.FromArgb(217, 70, 239),  // Fuchsia
            Color.FromArgb(234, 179, 8),   // Yellow
            Color.FromArgb(20, 184, 166),  // Teal
            Color.FromArgb(56, 189, 248)   // Sky
        };

        /// <summary>
        /// Checks collisions at the current applied pose in RhinoDoc and creates intersection curves
        /// attached to both colliding layers (so they ride back onto each part's 0-position on Reset).
        /// </summary>
        public static CollisionReport CheckCurrentPose(
            RhinoDoc doc,
            KinematicTree tree,
            bool ignoreAdjacentJoints = true,
            bool includeExternalLayers = false)
        {
            var report = new CollisionReport();
            if (doc == null || tree == null || tree.Nodes.Count == 0) return report;

            double tol = Math.Max(doc.ModelAbsoluteTolerance, 1e-4);
            var groups = BuildColliderGroups(doc, tree, includeExternalLayers);
            string poseSummary = FormatPoseSummary(tree);

            uint undoSerial = doc.BeginUndoRecord("RoboJoint Collision Check");
            try
            {
                for (int i = 0; i < groups.Count; i++)
                {
                    var gA = groups[i];
                    if (gA.Shapes.Count == 0) continue;

                    for (int j = i + 1; j < groups.Count; j++)
                    {
                        var gB = groups[j];
                        if (gB.Shapes.Count == 0) continue;

                        // Skip external vs external
                        if (gA.Node == null && gB.Node == null) continue;

                        // Optionally skip directly adjacent parent-child joints
                        if (ignoreAdjacentJoints && gA.Node != null && gB.Node != null &&
                            KinematicTree.AreDirectlyAdjacent(gA.Node, gB.Node))
                        {
                            continue;
                        }

                        // Broad-phase layer bounding box test
                        if (!BoxesOverlap(gA.GroupBBox, gB.GroupBBox, tol * 2.0))
                            continue;

                        var rawCurves = IntersectGroups(gA, gB, tol);
                        if (rawCurves.Count == 0) continue;

                        Curve[] joined = Curve.JoinCurves(rawCurves, tol * 2.0, false);
                        if (joined == null || joined.Length == 0)
                            joined = rawCurves.ToArray();

                        // Add curves attached to Layer A and Layer B at current world pose.
                        // Because each copy is tagged with its OwnerLayerId, PoseEngine will
                        // transform it cleanly onto that part's 0-position surface on Reset!
                        int created = AddDualCollisionCurves(
                            doc, joined,
                            gA.LayerId, gA.LayerName, Transform.Identity,
                            gB.LayerId, gB.LayerName, Transform.Identity,
                            poseSummary);

                        if (created > 0)
                        {
                            report.TotalCurvesCreated += created;
                            report.CollidingLayerIds.Add(gA.LayerId);
                            report.CollidingLayerIds.Add(gB.LayerId);
                            report.Collisions.Add(new CollisionPairInfo
                            {
                                LayerAName = gA.LayerName,
                                LayerBName = gB.LayerName,
                                LayerAId = gA.LayerId,
                                LayerBId = gB.LayerId,
                                CurveCount = joined.Length,
                                PoseLabel = poseSummary
                            });
                        }
                    }
                }
            }
            finally
            {
                doc.EndUndoRecord(undoSerial);
            }

            doc.Views.Redraw();
            return report;
        }

        /// <summary>
        /// Sweeps one joint across [startDeg, endDeg] with stepDeg in memory (no document jitter),
        /// detects collisions at each sample angle, and maps every intersection curve directly onto
        /// each colliding part's current pose (so Reset places all swept traces cleanly on 0-pose!).
        /// </summary>
        public static CollisionReport SweepJointAndDetect(
            RhinoDoc doc,
            KinematicTree tree,
            JointNode sweepNode,
            double startDeg,
            double endDeg,
            double stepDeg,
            bool ignoreAdjacentJoints = true,
            bool includeExternalLayers = false)
        {
            var report = new CollisionReport();
            if (doc == null || tree == null || sweepNode == null || sweepNode.IsBase || !sweepNode.HasValidAxis)
                return report;

            if (stepDeg <= 0.1) stepDeg = 10.0;
            if (startDeg > endDeg) { double tmp = startDeg; startDeg = endDeg; endDeg = tmp; }

            double tol = Math.Max(doc.ModelAbsoluteTolerance, 1e-4);

            // Capture current shapes in their CURRENT applied pose once
            var baseGroups = BuildColliderGroups(doc, tree, includeExternalLayers);

            // Cache current applied transforms and original sweep angle
            double originalAngle = sweepNode.AngleDeg;
            var appliedMap = new Dictionary<Guid, Transform>();
            var invAppliedMap = new Dictionary<Guid, Transform>();
            foreach (var node in tree.Nodes)
            {
                appliedMap[node.LayerId] = node.AppliedTransform;
                if (node.AppliedTransform.TryGetInverse(out var inv))
                    invAppliedMap[node.LayerId] = inv;
                else
                    invAppliedMap[node.LayerId] = Transform.Identity;
            }

            uint undoSerial = doc.BeginUndoRecord("RoboJoint Sweep Collision");
            try
            {
                int steps = Math.Max(1, (int)Math.Ceiling((endDeg - startDeg) / stepDeg));
                for (int s = 0; s <= steps; s++)
                {
                    double angle = (s == steps) ? endDeg : (startDeg + s * stepDeg);
                    if (angle > endDeg) angle = endDeg;

                    sweepNode.AngleDeg = angle;
                    tree.ComputeForwardKinematics();
                    string poseSummary = $"{sweepNode.Name}={angle:F1}°";

                    // Build transformed groups for this sample angle without mutating RhinoDoc
                    var sampleGroups = new List<LayerColliderGroup>(baseGroups.Count);
                    var sampleWorldXforms = new Dictionary<Guid, Transform>();

                    foreach (var bg in baseGroups)
                    {
                        Transform deltaFromCurrent = Transform.Identity;
                        if (bg.Node != null)
                        {
                            Transform testWorld = bg.Node.ComputedTransform;
                            sampleWorldXforms[bg.LayerId] = testWorld;
                            deltaFromCurrent = testWorld * invAppliedMap[bg.LayerId];
                        }
                        else
                        {
                            sampleWorldXforms[bg.LayerId] = Transform.Identity;
                        }

                        var sg = CloneAndTransformGroup(bg, deltaFromCurrent);
                        sampleGroups.Add(sg);
                    }

                    // Check pairwise intersections at this sample angle
                    for (int i = 0; i < sampleGroups.Count; i++)
                    {
                        var gA = sampleGroups[i];
                        if (gA.Shapes.Count == 0) continue;

                        for (int j = i + 1; j < sampleGroups.Count; j++)
                        {
                            var gB = sampleGroups[j];
                            if (gB.Shapes.Count == 0) continue;
                            if (gA.Node == null && gB.Node == null) continue;

                            if (ignoreAdjacentJoints && gA.Node != null && gB.Node != null &&
                                KinematicTree.AreDirectlyAdjacent(gA.Node, gB.Node))
                                continue;

                            if (!BoxesOverlap(gA.GroupBBox, gB.GroupBBox, tol * 2.0))
                                continue;

                            var rawCurves = IntersectGroups(gA, gB, tol);
                            if (rawCurves.Count == 0) continue;

                            Curve[] joined = Curve.JoinCurves(rawCurves, tol * 2.0, false);
                            if (joined == null || joined.Length == 0)
                                joined = rawCurves.ToArray();

                            // Map curve from sample world pose back to each part's CURRENT applied pose:
                            // M_toCurrent = M_applied * M_sample^{-1}
                            // (When currently at 0-pose, M_applied = I, so this maps directly onto 0-pose!)
                            Transform mapToCurrentA = ComputeSampleToApplied(
                                appliedMap, sampleWorldXforms, gA.LayerId);
                            Transform mapToCurrentB = ComputeSampleToApplied(
                                appliedMap, sampleWorldXforms, gB.LayerId);

                            int created = AddDualCollisionCurves(
                                doc, joined,
                                gA.LayerId, gA.LayerName, mapToCurrentA,
                                gB.LayerId, gB.LayerName, mapToCurrentB,
                                poseSummary);

                            if (created > 0)
                            {
                                report.TotalCurvesCreated += created;
                                report.CollidingLayerIds.Add(gA.LayerId);
                                report.CollidingLayerIds.Add(gB.LayerId);
                                report.Collisions.Add(new CollisionPairInfo
                                {
                                    LayerAName = gA.LayerName,
                                    LayerBName = gB.LayerName,
                                    LayerAId = gA.LayerId,
                                    LayerBId = gB.LayerId,
                                    CurveCount = joined.Length,
                                    PoseLabel = poseSummary
                                });
                            }
                        }
                    }
                }
            }
            finally
            {
                // Restore original tree state
                sweepNode.AngleDeg = originalAngle;
                tree.ComputeForwardKinematics();
                doc.EndUndoRecord(undoSerial);
            }

            doc.Views.Redraw();
            return report;
        }

        /// <summary>
        /// Generates exact Brep/Mesh intersection curves for a specific list of coupled (angleA, angleB)
        /// poses (with all other joints fixed at 0°) and maps every generated curve cleanly onto each
        /// colliding part's current applied pose (so Reset places them flush on the 0-pose surfaces!).
        /// </summary>
        public static CollisionReport GenerateExactCurvesForCoupledPoses(
            RhinoDoc doc,
            KinematicTree tree,
            JointNode jointA,
            JointNode jointB,
            IList<Tuple<double, double>> poses,
            bool ignoreAdjacentJoints,
            Guid onlyLayerX,
            Guid onlyLayerY,
            HashSet<string> skipObjectPairs = null)
        {
            var report = new CollisionReport();
            if (doc == null || tree == null || jointA == null || jointB == null || poses == null || poses.Count == 0)
                return report;

            double tol = Math.Max(doc.ModelAbsoluteTolerance, 1e-4);
            var baseGroups = BuildColliderGroups(doc, tree, includeExternalLayers: false);

            // Save original joint angles and applied transforms
            var savedAngles = new Dictionary<Guid, double>();
            var appliedMap = new Dictionary<Guid, Transform>();
            var invAppliedMap = new Dictionary<Guid, Transform>();
            foreach (var node in tree.Nodes)
            {
                savedAngles[node.LayerId] = node.AngleDeg;
                appliedMap[node.LayerId] = node.AppliedTransform;
                if (node.AppliedTransform.TryGetInverse(out var inv))
                    invAppliedMap[node.LayerId] = inv;
                else
                    invAppliedMap[node.LayerId] = Transform.Identity;
            }

            bool filterOnlyPair = (onlyLayerX != Guid.Empty && onlyLayerY != Guid.Empty);

            uint undoSerial = doc.BeginUndoRecord("RoboJoint Coupled Exact Curves");
            try
            {
                foreach (var pose in poses)
                {
                    // Set all other joints to 0°, only Joint A and Joint B to (angleA, angleB)
                    foreach (var node in tree.Nodes)
                        node.AngleDeg = 0.0;
                    jointA.AngleDeg = pose.Item1;
                    jointB.AngleDeg = pose.Item2;
                    tree.ComputeForwardKinematics();

                    string poseLabel = $"{jointA.Name}={pose.Item1:F1}°, {jointB.Name}={pose.Item2:F1}°";

                    var sampleGroups = new List<LayerColliderGroup>(baseGroups.Count);
                    var sampleWorldXforms = new Dictionary<Guid, Transform>();

                    foreach (var bg in baseGroups)
                    {
                        if (filterOnlyPair && bg.LayerId != onlyLayerX && bg.LayerId != onlyLayerY)
                            continue;

                        Transform deltaFromCurrent = Transform.Identity;
                        if (bg.Node != null)
                        {
                            Transform testWorld = bg.Node.ComputedTransform;
                            sampleWorldXforms[bg.LayerId] = testWorld;
                            deltaFromCurrent = testWorld * invAppliedMap[bg.LayerId];
                        }
                        else
                        {
                            sampleWorldXforms[bg.LayerId] = Transform.Identity;
                        }

                        sampleGroups.Add(CloneAndTransformGroup(bg, deltaFromCurrent));
                    }

                    for (int i = 0; i < sampleGroups.Count; i++)
                    {
                        var gA = sampleGroups[i];
                        if (gA.Shapes.Count == 0) continue;

                        for (int j = i + 1; j < sampleGroups.Count; j++)
                        {
                            var gB = sampleGroups[j];
                            if (gB.Shapes.Count == 0) continue;

                            if (!filterOnlyPair && ignoreAdjacentJoints && gA.Node != null && gB.Node != null &&
                                KinematicTree.AreDirectlyAdjacent(gA.Node, gB.Node))
                                continue;

                            if (!BoxesOverlap(gA.GroupBBox, gB.GroupBBox, tol * 2.0))
                                continue;

                            var rawCurves = IntersectGroups(gA, gB, tol, skipObjectPairs);
                            if (rawCurves.Count == 0) continue;

                            Curve[] joined = Curve.JoinCurves(rawCurves, tol * 2.0, false);
                            if (joined == null || joined.Length == 0)
                                joined = rawCurves.ToArray();

                            Transform mapToCurrentA = ComputeSampleToApplied(appliedMap, sampleWorldXforms, gA.LayerId);
                            Transform mapToCurrentB = ComputeSampleToApplied(appliedMap, sampleWorldXforms, gB.LayerId);

                            int created = AddDualCollisionCurves(
                                doc, joined,
                                gA.LayerId, gA.LayerName, mapToCurrentA,
                                gB.LayerId, gB.LayerName, mapToCurrentB,
                                poseLabel);

                            if (created > 0)
                            {
                                report.TotalCurvesCreated += created;
                                report.CollidingLayerIds.Add(gA.LayerId);
                                report.CollidingLayerIds.Add(gB.LayerId);
                                report.Collisions.Add(new CollisionPairInfo
                                {
                                    LayerAName = gA.LayerName,
                                    LayerBName = gB.LayerName,
                                    LayerAId = gA.LayerId,
                                    LayerBId = gB.LayerId,
                                    CurveCount = joined.Length,
                                    PoseLabel = poseLabel
                                });
                            }
                        }
                    }
                }
            }
            finally
            {
                foreach (var node in tree.Nodes)
                {
                    if (savedAngles.TryGetValue(node.LayerId, out double a))
                        node.AngleDeg = a;
                }
                tree.ComputeForwardKinematics();
                doc.EndUndoRecord(undoSerial);
            }

            doc.Views.Redraw();
            return report;
        }

        public static string MakePairKey(Guid a, Guid b)
        {
            return a.CompareTo(b) <= 0 ? $"{a:N}_{b:N}" : $"{b:N}_{a:N}";
        }

        /// <summary>
        /// Deletes all collision intersection curves created by RoboJoint.
        /// </summary>
        public static int ClearAllCollisionCurves(RhinoDoc doc)
        {
            if (doc == null) return 0;
            int deleted = 0;
            uint undoSerial = doc.BeginUndoRecord("RoboJoint Clear Collisions");
            try
            {
                var toDelete = new List<Guid>();
                foreach (var layer in doc.Layers)
                {
                    if (layer == null || layer.IsDeleted || !JointNode.IsCollisionLayer(layer))
                        continue;
                    var objs = doc.Objects.FindByLayer(layer);
                    if (objs == null) continue;
                    foreach (var obj in objs)
                    {
                        if (obj != null && !obj.IsDeleted &&
                            obj.Attributes.UserDictionary.GetBool(JointNode.KeyIsCollisionCurve, false))
                        {
                            toDelete.Add(obj.Id);
                        }
                    }
                }

                foreach (var id in toDelete)
                {
                    if (doc.Objects.Delete(id, true))
                        deleted++;
                }
            }
            finally
            {
                doc.EndUndoRecord(undoSerial);
            }

            doc.Views.Redraw();
            return deleted;
        }

        #region Internal Geometry & Layer Helpers

        private static Transform ComputeSampleToApplied(
            Dictionary<Guid, Transform> appliedMap,
            Dictionary<Guid, Transform> sampleWorldMap,
            Guid layerId)
        {
            Transform applied = appliedMap.TryGetValue(layerId, out var a) ? a : Transform.Identity;
            Transform sample = sampleWorldMap.TryGetValue(layerId, out var s) ? s : Transform.Identity;
            if (!sample.TryGetInverse(out var invSample))
                return Transform.Identity;
            return applied * invSample;
        }

        private static LayerColliderGroup CloneAndTransformGroup(LayerColliderGroup src, Transform xform)
        {
            bool isId = JointNode.IsTransformIdentity(xform, 1e-12);
            var dst = new LayerColliderGroup
            {
                LayerId = src.LayerId,
                LayerName = src.LayerName,
                Node = src.Node
            };

            foreach (var s in src.Shapes)
            {
                if (isId)
                {
                    dst.Shapes.Add(s);
                    dst.GroupBBox.Union(s.BBox);
                    continue;
                }

                Brep b = s.Brep != null ? s.Brep.DuplicateBrep() : null;
                Mesh m = s.Mesh != null ? s.Mesh.DuplicateMesh() : null;
                if (b != null) b.Transform(xform);
                if (m != null) m.Transform(xform);

                BoundingBox bb = BoundingBox.Empty;
                if (b != null) bb = b.GetBoundingBox(true);
                else if (m != null) bb = m.GetBoundingBox(true);

                if (bb.IsValid)
                {
                    dst.Shapes.Add(new ColliderShape { SourceObjectId = s.SourceObjectId, Brep = b, Mesh = m, BBox = bb });
                    dst.GroupBBox.Union(bb);
                }
            }
            return dst;
        }

        private static List<LayerColliderGroup> BuildColliderGroups(
            RhinoDoc doc,
            KinematicTree tree,
            bool includeExternalLayers)
        {
            var groups = new List<LayerColliderGroup>();
            var ownedLayerSet = new HashSet<Guid>();

            foreach (var node in tree.Nodes)
            {
                foreach (var lid in KinematicTree.GetOwnedLayerIds(node))
                    ownedLayerSet.Add(lid);

                var group = new LayerColliderGroup
                {
                    LayerId = node.LayerId,
                    LayerName = node.Name,
                    Node = node
                };

                var objs = KinematicTree.GetOwnedObjects(doc, node);
                foreach (var obj in objs)
                {
                    if (!IsEligibleColliderObject(doc, obj, node.AxisObjectId)) continue;
                    ExtractColliderShapes(obj.Geometry, Transform.Identity, group.Shapes, obj.Id);
                }

                foreach (var s in group.Shapes)
                    group.GroupBBox.Union(s.BBox);

                groups.Add(group);
            }

            if (includeExternalLayers)
            {
                foreach (var layer in doc.Layers)
                {
                    if (layer == null || layer.IsDeleted || !layer.IsVisible) continue;
                    if (JointNode.IsCollisionLayer(layer)) continue;
                    if (ownedLayerSet.Contains(layer.Id)) continue;

                    var objs = doc.Objects.FindByLayer(layer);
                    if (objs == null || objs.Length == 0) continue;

                    var group = new LayerColliderGroup
                    {
                        LayerId = layer.Id,
                        LayerName = layer.Name,
                        Node = null
                    };

                    foreach (var obj in objs)
                    {
                        if (!IsEligibleColliderObject(doc, obj, Guid.Empty)) continue;
                        ExtractColliderShapes(obj.Geometry, Transform.Identity, group.Shapes, obj.Id);
                    }

                    if (group.Shapes.Count > 0)
                    {
                        foreach (var s in group.Shapes)
                            group.GroupBBox.Union(s.BBox);
                        groups.Add(group);
                    }
                }
            }

            return groups;
        }

        private static bool IsEligibleColliderObject(RhinoDoc doc, RhinoObject obj, Guid axisObjId)
        {
            if (obj == null || obj.IsDeleted || !obj.Visible) return false;
            if (axisObjId != Guid.Empty && obj.Id == axisObjId) return false;
            if (obj.Attributes.UserDictionary.GetBool(JointNode.KeyIsCollisionCurve, false)) return false;
            if (obj.Attributes.UserDictionary.GetBool(JointNode.KeyIgnoreCollision, false)) return false;

            var layer = doc.Layers.FindIndex(obj.Attributes.LayerIndex);
            if (layer == null || layer.IsDeleted || !layer.IsVisible) return false;

            return obj.Geometry is Brep
                || obj.Geometry is Extrusion
                || obj.Geometry is SubD
                || obj.Geometry is Mesh
                || obj is InstanceObject;
        }

        private static void ExtractColliderShapes(GeometryBase geom, Transform xform, List<ColliderShape> output, Guid sourceObjId)
        {
            if (geom == null) return;
            bool applyXform = !JointNode.IsTransformIdentity(xform, 1e-12);

            if (geom is Brep brep)
            {
                Brep b = applyXform ? brep.DuplicateBrep() : brep;
                if (applyXform) b.Transform(xform);
                var bb = b.GetBoundingBox(true);
                if (bb.IsValid)
                    output.Add(new ColliderShape { SourceObjectId = sourceObjId, Brep = b, BBox = bb });
            }
            else if (geom is Extrusion ext)
            {
                Brep b = ext.ToBrep(true);
                if (b != null)
                {
                    if (applyXform) b.Transform(xform);
                    var bb = b.GetBoundingBox(true);
                    if (bb.IsValid)
                        output.Add(new ColliderShape { SourceObjectId = sourceObjId, Brep = b, BBox = bb });
                }
            }
            else if (geom is SubD subd)
            {
                Brep b = subd.ToBrep(new SubDToBrepOptions());
                if (b != null)
                {
                    if (applyXform) b.Transform(xform);
                    var bb = b.GetBoundingBox(true);
                    if (bb.IsValid)
                        output.Add(new ColliderShape { SourceObjectId = sourceObjId, Brep = b, BBox = bb });
                }
            }
            else if (geom is Mesh mesh)
            {
                Mesh m = applyXform ? mesh.DuplicateMesh() : mesh;
                if (applyXform) m.Transform(xform);
                var bb = m.GetBoundingBox(true);
                if (bb.IsValid)
                    output.Add(new ColliderShape { SourceObjectId = sourceObjId, Mesh = m, BBox = bb });
            }
            else if (geom is InstanceReferenceGeometry instRef)
            {
                var doc = RhinoDoc.ActiveDoc;
                if (doc == null) return;
                var idef = doc.InstanceDefinitions.FindId(instRef.ParentIdefId);
                if (idef == null || idef.IsDeleted) return;
                Transform combined = xform * instRef.Xform;
                foreach (var subObj in idef.GetObjects())
                {
                    if (subObj != null && !subObj.IsDeleted && subObj.Visible)
                        ExtractColliderShapes(subObj.Geometry, combined, output, sourceObjId);
                }
            }
        }

        private static List<Curve> IntersectGroups(LayerColliderGroup gA, LayerColliderGroup gB, double tol, HashSet<string> skipObjectPairs = null)
        {
            var curves = new List<Curve>();

            foreach (var sA in gA.Shapes)
            {
                foreach (var sB in gB.Shapes)
                {
                    if (skipObjectPairs != null && skipObjectPairs.Contains(MakePairKey(sA.SourceObjectId, sB.SourceObjectId)))
                        continue;

                    if (!BoxesOverlap(sA.BBox, sB.BBox, tol * 2.0))
                        continue;

                    if (sA.Brep != null && sB.Brep != null)
                    {
                        if (Intersection.BrepBrep(sA.Brep, sB.Brep, tol, out Curve[] ic, out Point3d[] _))
                        {
                            if (ic != null)
                            {
                                foreach (var c in ic)
                                {
                                    if (c != null && c.IsValid && c.GetLength() > tol)
                                        curves.Add(c);
                                }
                            }
                        }
                    }
                    else
                    {
                        Mesh mA = sA.GetOrBuildMesh();
                        Mesh mB = sB.GetOrBuildMesh();
                        if (mA != null && mB != null)
                        {
                            Polyline[] pls = Intersection.MeshMeshAccurate(mA, mB, tol);
                            if (pls != null && pls.Length > 0)
                            {
                                foreach (var pl in pls)
                                {
                                    if (pl != null && pl.IsValid && pl.Length > tol)
                                        curves.Add(new PolylineCurve(pl));
                                }
                            }
                            else if (Intersection.MeshMesh(
                                new[] { mA, mB }, tol,
                                out Polyline[] intersections, false,
                                out Polyline[] overlaps, false,
                                out Mesh _, null,
                                System.Threading.CancellationToken.None, null))
                            {
                                if (intersections != null)
                                {
                                    foreach (var pl in intersections)
                                    {
                                        if (pl != null && pl.IsValid && pl.Length > tol)
                                            curves.Add(new PolylineCurve(pl));
                                    }
                                }
                                if (overlaps != null)
                                {
                                    foreach (var pl in overlaps)
                                    {
                                        if (pl != null && pl.IsValid && pl.Length > tol)
                                            curves.Add(new PolylineCurve(pl));
                                    }
                                }
                            }
                        }
                    }
                }
            }

            return curves;
        }

        private static int AddDualCollisionCurves(
            RhinoDoc doc,
            Curve[] worldCurves,
            Guid layerAId, string layerAName, Transform mapForA,
            Guid layerBId, string layerBName, Transform mapForB,
            string poseSummary)
        {
            int count = 0;
            int colLayerIdxA = EnsureCollisionSubLayer(doc, layerAName, Math.Abs(layerAId.GetHashCode()));
            int colLayerIdxB = EnsureCollisionSubLayer(doc, layerBName, Math.Abs(layerBId.GetHashCode()) + 1);

            foreach (var c in worldCurves)
            {
                if (c == null || !c.IsValid) continue;

                // Copy 1: Owned by Layer A (moves with Layer A and lands on A's 0-pose surface on Reset)
                Curve cA = c.DuplicateCurve();
                if (!JointNode.IsTransformIdentity(mapForA, 1e-12))
                    cA.Transform(mapForA);

                var attrA = new ObjectAttributes
                {
                    LayerIndex = colLayerIdxA,
                    Name = $"Col_{layerAName}_vs_{layerBName}"
                };
                attrA.UserDictionary.Set(JointNode.KeyIsCollisionCurve, true);
                attrA.UserDictionary.Set(JointNode.KeyOwnerLayerId, layerAId);
                attrA.UserDictionary.Set(JointNode.KeyPoseInfo, poseSummary);

                if (doc.Objects.AddCurve(cA, attrA) != Guid.Empty)
                    count++;

                // Copy 2: Owned by Layer B (moves with Layer B and lands on B's 0-pose surface on Reset)
                Curve cB = c.DuplicateCurve();
                if (!JointNode.IsTransformIdentity(mapForB, 1e-12))
                    cB.Transform(mapForB);

                var attrB = new ObjectAttributes
                {
                    LayerIndex = colLayerIdxB,
                    Name = $"Col_{layerBName}_vs_{layerAName}"
                };
                attrB.UserDictionary.Set(JointNode.KeyIsCollisionCurve, true);
                attrB.UserDictionary.Set(JointNode.KeyOwnerLayerId, layerBId);
                attrB.UserDictionary.Set(JointNode.KeyPoseInfo, poseSummary);

                if (doc.Objects.AddCurve(cB, attrB) != Guid.Empty)
                    count++;
            }

            return count;
        }

        private static int EnsureCollisionSubLayer(RhinoDoc doc, string partLayerName, int colorSeed)
        {
            // Ensure root collision layer
            int rootIdx = doc.Layers.FindByFullPath(JointNode.CollisionRootLayerName, -1);
            Guid rootId;
            if (rootIdx < 0)
            {
                var rootLayer = new Layer
                {
                    Name = JointNode.CollisionRootLayerName,
                    Color = Color.FromArgb(220, 38, 38)
                };
                rootIdx = doc.Layers.Add(rootLayer);
            }
            rootId = doc.Layers[rootIdx].Id;

            string subName = "On_" + SanitizeLayerName(partLayerName);
            string fullPath = JointNode.CollisionRootLayerName + "::" + subName;
            int subIdx = doc.Layers.FindByFullPath(fullPath, -1);
            if (subIdx >= 0)
            {
                var existing = doc.Layers[subIdx];
                if (!existing.IsVisible) existing.IsVisible = true;
                return subIdx;
            }

            var subLayer = new Layer
            {
                Name = subName,
                ParentLayerId = rootId,
                Color = CollisionPalette[Math.Abs(colorSeed) % CollisionPalette.Length]
            };
            return doc.Layers.Add(subLayer);
        }

        private static string SanitizeLayerName(string name)
        {
            if (string.IsNullOrWhiteSpace(name)) return "Part";
            return name.Replace("::", "_").Replace(":", "_").Trim();
        }

        private static bool BoxesOverlap(BoundingBox a, BoundingBox b, double margin)
        {
            if (!a.IsValid || !b.IsValid) return false;
            return (a.Min.X - margin <= b.Max.X && a.Max.X + margin >= b.Min.X)
                && (a.Min.Y - margin <= b.Max.Y && a.Max.Y + margin >= b.Min.Y)
                && (a.Min.Z - margin <= b.Max.Z && a.Max.Z + margin >= b.Min.Z);
        }

        private static string FormatPoseSummary(KinematicTree tree)
        {
            var parts = new List<string>();
            foreach (var n in tree.Nodes)
            {
                if (!n.IsBase && Math.Abs(n.AngleDeg) > 0.05)
                    parts.Add($"{n.Name}={n.AngleDeg:F1}°");
            }
            return parts.Count > 0 ? string.Join(", ", parts) : "0°";
        }

        #endregion
    }
}
