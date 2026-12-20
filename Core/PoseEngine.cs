using System;
using System.Collections.Generic;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace RoboJoint.Core
{
    /// <summary>
    /// Applies Forward Kinematics poses to RhinoDoc objects (layer parts, axes, and owner-tagged
    /// collision intersection curves) and handles drift-free Reset back to 0-pose.
    /// </summary>
    public static class PoseEngine
    {
        /// <summary>
        /// Updates all joint layers' geometry and attached collision curves in RhinoDoc to match
        /// the current AngleDeg values in the KinematicTree.
        /// </summary>
        public static void ApplyPose(RhinoDoc doc, KinematicTree tree, bool recordUndo = false, bool redraw = true)
        {
            if (doc == null || tree == null || tree.Nodes.Count == 0) return;

            tree.ComputeForwardKinematics();

            bool prevUndo = doc.UndoRecordingEnabled;
            uint undoSerial = 0;

            try
            {
                if (recordUndo)
                {
                    undoSerial = doc.BeginUndoRecord("RoboJoint Pose");
                }
                else
                {
                    doc.UndoRecordingEnabled = false;
                }

                // Index all collision curves in the document by their OwnerLayerId in one fast pass
                var collisionCurvesByOwner = CollectCollisionCurvesByOwner(doc);
                var transformedIds = new HashSet<Guid>();

                foreach (var node in tree.Nodes)
                {
                    Transform target = node.ComputedTransform;
                    Transform applied = node.AppliedTransform;

                    if (!applied.TryGetInverse(out Transform invApplied))
                        invApplied = Transform.Identity;

                    Transform delta = target * invApplied;

                    if (!JointNode.IsTransformIdentity(delta, 1e-12))
                    {
                        // 1. Transform all objects on this joint's layer + its non-joint sublayers
                        var ownedObjs = KinematicTree.GetOwnedObjects(doc, node);
                        foreach (var obj in ownedObjs)
                        {
                            if (transformedIds.Add(obj.Id))
                            {
                                SafeTransformObject(doc, obj, delta);
                            }
                        }

                        // 2. Transform bound axis object if it lives on a non-joint external layer
                        if (node.AxisObjectId != Guid.Empty && !transformedIds.Contains(node.AxisObjectId))
                        {
                            var axisObj = doc.Objects.FindId(node.AxisObjectId);
                            if (axisObj != null && !axisObj.IsDeleted && transformedIds.Add(axisObj.Id))
                            {
                                SafeTransformObject(doc, axisObj, delta);
                            }
                        }

                        // 3. Transform all collision intersection curves owned by this joint so they
                        //    stay rigidly glued to this joint's part surfaces (and return to 0-pose on Reset!)
                        if (collisionCurvesByOwner.TryGetValue(node.LayerId, out var curves))
                        {
                            foreach (var curveObj in curves)
                            {
                                if (transformedIds.Add(curveObj.Id))
                                {
                                    SafeTransformObject(doc, curveObj, delta);
                                }
                            }
                        }
                    }

                    // Normalize exact Identity when angle and parent are at zero to prevent residual 1e-16 noise
                    if (JointNode.IsTransformIdentity(target, 1e-11))
                        target = Transform.Identity;

                    node.AppliedTransform = target;
                    node.SaveToLayer(doc);
                }
            }
            finally
            {
                if (recordUndo && undoSerial != 0)
                {
                    doc.EndUndoRecord(undoSerial);
                }
                else
                {
                    doc.UndoRecordingEnabled = prevUndo;
                }
            }

            if (redraw)
                doc.Views.Redraw();
        }

        /// <summary>
        /// Resets every joint angle to 0° and transforms all parts and their attached collision
        /// intersection curves cleanly back onto each part's 0-position surface.
        /// </summary>
        public static void ResetAllToZero(RhinoDoc doc, KinematicTree tree, bool redraw = true)
        {
            if (doc == null || tree == null) return;

            foreach (var node in tree.Nodes)
            {
                node.AngleDeg = 0.0;
            }

            ApplyPose(doc, tree, recordUndo: true, redraw: redraw);
        }

        /// <summary>
        /// Sets the current geometry positions as the new 0-pose (re-zeros angles and resets AppliedTransform to Identity).
        /// Useful if the user wants to define the current configuration as the home pose.
        /// </summary>
        public static void SetCurrentAsZeroPose(RhinoDoc doc, KinematicTree tree)
        {
            if (doc == null || tree == null) return;

            foreach (var node in tree.Nodes)
            {
                if (!node.IsBase && node.HasValidAxis)
                {
                    if (KinematicTree.GetCurrentWorldAxis(node, out var o, out var d))
                    {
                        node.ZeroAxisOrigin = o;
                        node.ZeroAxisDirection = d;
                    }
                }
                node.AngleDeg = 0.0;
                node.AppliedTransform = Transform.Identity;
                node.ComputedTransform = Transform.Identity;
                node.SaveToLayer(doc);
            }
            doc.Views.Redraw();
        }

        private static Dictionary<Guid, List<RhinoObject>> CollectCollisionCurvesByOwner(RhinoDoc doc)
        {
            var result = new Dictionary<Guid, List<RhinoObject>>();
            foreach (var layer in doc.Layers)
            {
                if (layer == null || layer.IsDeleted || !JointNode.IsCollisionLayer(layer))
                    continue;

                var objs = doc.Objects.FindByLayer(layer);
                if (objs == null) continue;

                foreach (var obj in objs)
                {
                    if (obj == null || obj.IsDeleted) continue;
                    var dict = obj.Attributes.UserDictionary;
                    if (!dict.GetBool(JointNode.KeyIsCollisionCurve, false)) continue;

                    Guid ownerId = dict.GetGuid(JointNode.KeyOwnerLayerId, Guid.Empty);
                    if (ownerId == Guid.Empty) continue;

                    if (!result.TryGetValue(ownerId, out var list))
                    {
                        list = new List<RhinoObject>();
                        result[ownerId] = list;
                    }
                    list.Add(obj);
                }
            }
            return result;
        }

        private static void SafeTransformObject(RhinoDoc doc, RhinoObject obj, Transform xform)
        {
            if (obj == null || obj.IsDeleted) return;

            bool wasObjLocked = obj.IsLocked;
            Layer layer = doc.Layers.FindIndex(obj.Attributes.LayerIndex);
            bool wasLayerLocked = layer != null && layer.IsLocked;

            try
            {
                if (wasLayerLocked)
                {
                    layer.IsLocked = false;
                }
                if (wasObjLocked)
                {
                    doc.Objects.Unlock(obj.Id, true);
                }

                doc.Objects.Transform(obj.Id, xform, true);
            }
            finally
            {
                if (wasObjLocked)
                {
                    doc.Objects.Lock(obj.Id, true);
                }
                if (wasLayerLocked)
                {
                    layer.IsLocked = true;
                }
            }
        }
    }
}
