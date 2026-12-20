using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace RoboJoint.Core
{
    /// <summary>
    /// Manages the kinematic tree of JointNodes derived from Rhino's Layer hierarchy,
    /// performs Forward Kinematics (FK), and provides layer/axis creation helpers.
    /// </summary>
    public class KinematicTree
    {
        public List<JointNode> Roots { get; } = new List<JointNode>();

        /// <summary>
        /// All joint nodes in topological DFS order (parents always appear before children).
        /// </summary>
        public List<JointNode> Nodes { get; } = new List<JointNode>();

        private readonly Dictionary<Guid, JointNode> _byLayerId = new Dictionary<Guid, JointNode>();

        private static readonly Color[] DefaultJointPalette = new[]
        {
            Color.FromArgb(100, 116, 139), // Base slate
            Color.FromArgb(59, 130, 246),  // J1 blue
            Color.FromArgb(16, 185, 129),  // J2 emerald
            Color.FromArgb(245, 158, 11),  // J3 amber
            Color.FromArgb(139, 92, 246),  // J4 violet
            Color.FromArgb(236, 72, 153),  // J5 pink
            Color.FromArgb(6, 182, 212),   // J6 cyan
            Color.FromArgb(239, 68, 68),   // J7 red
            Color.FromArgb(132, 204, 22),  // J8 lime
            Color.FromArgb(249, 115, 22),  // J9 orange
            Color.FromArgb(99, 102, 241),  // J10 indigo
            Color.FromArgb(20, 184, 166),  // J11 teal
            Color.FromArgb(217, 70, 239)   // J12 fuchsia
        };

        public JointNode FindByLayerId(Guid layerId)
        {
            return _byLayerId.TryGetValue(layerId, out var node) ? node : null;
        }

        public static KinematicTree BuildFromDocument(RhinoDoc doc)
        {
            var tree = new KinematicTree();
            if (doc == null) return tree;

            var jointMap = new Dictionary<Guid, JointNode>();
            var layerById = new Dictionary<Guid, Layer>();

            foreach (var layer in doc.Layers)
            {
                if (layer == null || layer.IsDeleted) continue;
                layerById[layer.Id] = layer;
                if (JointNode.IsCollisionLayer(layer)) continue;

                if (JointNode.IsJointLayer(layer))
                {
                    var node = JointNode.FromLayer(layer);
                    jointMap[layer.Id] = node;
                }
            }

            // Connect each joint to its nearest ancestor joint in the layer hierarchy
            foreach (var kv in jointMap)
            {
                var node = kv.Value;
                var layer = layerById[node.LayerId];
                JointNode parentJoint = FindNearestAncestorJoint(layer, layerById, jointMap);
                if (parentJoint != null)
                {
                    node.Parent = parentJoint;
                    parentJoint.Children.Add(node);
                }
                else
                {
                    tree.Roots.Add(node);
                }
            }

            // Assign non-joint sublayers to their nearest ancestor joint
            foreach (var kv in layerById)
            {
                var layer = kv.Value;
                if (JointNode.IsCollisionLayer(layer)) continue;
                if (jointMap.ContainsKey(layer.Id)) continue;

                JointNode ownerJoint = FindNearestAncestorJoint(layer, layerById, jointMap);
                if (ownerJoint != null)
                {
                    ownerJoint.OwnedSubLayerIds.Add(layer.Id);
                }
            }

            // Sort children deterministically by layer sort index / name and flatten in DFS order
            tree.Roots.Sort((a, b) => a.LayerIndex.CompareTo(b.LayerIndex));
            foreach (var root in tree.Roots)
            {
                PopulateDfs(root, 0, tree.Nodes, tree._byLayerId);
            }

            // Refresh zero-pose axis geometry from Rhino objects whenever at zero pose
            foreach (var node in tree.Nodes)
            {
                if (!node.IsBase)
                    TryRefreshZeroAxis(doc, node);
            }

            tree.ComputeForwardKinematics();
            return tree;
        }

        private static JointNode FindNearestAncestorJoint(
            Layer layer,
            Dictionary<Guid, Layer> layerById,
            Dictionary<Guid, JointNode> jointMap)
        {
            Guid parentId = layer.ParentLayerId;
            int guard = 0;
            while (parentId != Guid.Empty && guard++ < 256)
            {
                if (jointMap.TryGetValue(parentId, out var ancestorJoint))
                    return ancestorJoint;
                if (!layerById.TryGetValue(parentId, out var parentLayer))
                    break;
                parentId = parentLayer.ParentLayerId;
            }
            return null;
        }

        private static void PopulateDfs(
            JointNode node,
            int depth,
            List<JointNode> ordered,
            Dictionary<Guid, JointNode> map)
        {
            node.Depth = depth;
            ordered.Add(node);
            map[node.LayerId] = node;

            node.Children.Sort((a, b) => a.LayerIndex.CompareTo(b.LayerIndex));
            foreach (var child in node.Children)
            {
                PopulateDfs(child, depth + 1, ordered, map);
            }
        }

        /// <summary>
        /// If the joint is currently at 0-pose, re-reads its bound axis curve so user edits at 0-pose
        /// take effect automatically. Also auto-binds a curve named "axis" if no axis is set yet.
        /// </summary>
        private static void TryRefreshZeroAxis(RhinoDoc doc, JointNode node)
        {
            bool atZero = node.IsAtZeroPose && (node.Parent == null || node.Parent.IsAtZeroPose);
            if (!atZero) return;

            if (node.AxisObjectId == Guid.Empty)
            {
                // Auto-detect a curve explicitly named "axis" on this layer
                var layer = doc.Layers.FindId(node.LayerId);
                if (layer != null)
                {
                    var objs = doc.Objects.FindByLayer(layer);
                    if (objs != null)
                    {
                        foreach (var obj in objs)
                        {
                            if (obj is CurveObject co &&
                                !string.IsNullOrEmpty(co.Name) &&
                                co.Name.IndexOf("axis", StringComparison.OrdinalIgnoreCase) >= 0)
                            {
                                if (TryExtractAxisFromCurve(co.CurveGeometry, out var origin, out var dir))
                                {
                                    node.AxisObjectId = co.Id;
                                    node.ZeroAxisOrigin = origin;
                                    node.ZeroAxisDirection = dir;
                                    node.SaveToLayer(doc);
                                    return;
                                }
                            }
                        }
                    }
                }
                return;
            }

            var axisObj = doc.Objects.FindId(node.AxisObjectId);
            if (axisObj is CurveObject curveObj &&
                TryExtractAxisFromCurve(curveObj.CurveGeometry, out var o, out var d))
            {
                if (o.DistanceTo(node.ZeroAxisOrigin) > 1e-7 || (d - node.ZeroAxisDirection).Length > 1e-7)
                {
                    node.ZeroAxisOrigin = o;
                    node.ZeroAxisDirection = d;
                    node.SaveToLayer(doc);
                }
            }
        }

        public static bool TryExtractAxisFromCurve(Curve curve, out Point3d origin, out Vector3d direction)
        {
            origin = Point3d.Origin;
            direction = Vector3d.Unset;
            if (curve == null || !curve.IsValid) return false;

            Point3d p0 = curve.PointAtStart;
            Point3d p1 = curve.PointAtEnd;
            Vector3d v = p1 - p0;
            if (v.Length < 1e-6) return false;

            origin = 0.5 * (p0 + p1); // Midpoint of axis line for better numerical conditioning
            direction = v / v.Length;
            return true;
        }

        /// <summary>
        /// Computes Forward Kinematics cumulative transforms for every node using exact PoE recursion:
        /// M_i = M_parent * Rotation(theta_i, ZeroAxisDirection_i, ZeroAxisOrigin_i).
        /// </summary>
        public void ComputeForwardKinematics()
        {
            foreach (var node in Nodes)
            {
                Transform parentM = node.Parent != null ? node.Parent.ComputedTransform : Transform.Identity;
                if (node.IsBase || !node.HasValidAxis || Math.Abs(node.AngleDeg) < 1e-12)
                {
                    node.ComputedTransform = parentM;
                }
                else
                {
                    double rad = RhinoMath.ToRadians(node.AngleDeg);
                    Transform localRot = Transform.Rotation(rad, node.ZeroAxisDirection, node.ZeroAxisOrigin);
                    node.ComputedTransform = parentM * localRot;
                }
            }
        }

        /// <summary>
        /// Returns the joint's rotation axis in current world coordinates (under ComputedTransform).
        /// </summary>
        public static bool GetCurrentWorldAxis(JointNode node, out Point3d origin, out Vector3d direction)
        {
            origin = Point3d.Origin;
            direction = Vector3d.Unset;
            if (node == null || !node.HasValidAxis) return false;

            Transform parentM = node.Parent != null ? node.Parent.ComputedTransform : Transform.Identity;
            origin = parentM * node.ZeroAxisOrigin;
            direction = parentM * node.ZeroAxisDirection;
            if (!direction.Unitize()) return false;
            return true;
        }

        /// <summary>
        /// Returns the ordered kinematic chain from the root-most ancestor down to targetNode (inclusive).
        /// </summary>
        public static List<JointNode> GetChainToRoot(JointNode targetNode)
        {
            var chain = new List<JointNode>();
            var cur = targetNode;
            while (cur != null)
            {
                chain.Add(cur);
                cur = cur.Parent;
            }
            chain.Reverse();
            return chain;
        }

        /// <summary>
        /// Returns whether two joints are directly parent-child adjacent in the kinematic tree.
        /// </summary>
        public static bool AreDirectlyAdjacent(JointNode a, JointNode b)
        {
            if (a == null || b == null) return false;
            return a.Parent == b || b.Parent == a;
        }

        /// <summary>
        /// Checks whether any joint currently has a non-zero applied transform.
        /// </summary>
        public bool HasAnyNonZeroPose()
        {
            return Nodes.Any(n => !n.IsAtZeroPose || Math.Abs(n.AngleDeg) > 1e-6);
        }

        /// <summary>
        /// Collects all layer IDs owned by a node (the node's own layer + its non-joint sublayers).
        /// </summary>
        public static IEnumerable<Guid> GetOwnedLayerIds(JointNode node)
        {
            yield return node.LayerId;
            foreach (var subId in node.OwnedSubLayerIds)
                yield return subId;
        }

        /// <summary>
        /// Collects all RhinoObjects currently residing on a node's owned layers.
        /// </summary>
        public static List<RhinoObject> GetOwnedObjects(RhinoDoc doc, JointNode node)
        {
            var result = new List<RhinoObject>();
            var seen = new HashSet<Guid>();
            foreach (var lid in GetOwnedLayerIds(node))
            {
                var layer = doc.Layers.FindId(lid);
                if (layer == null || layer.IsDeleted) continue;
                var objs = doc.Objects.FindByLayer(layer);
                if (objs == null) continue;
                foreach (var obj in objs)
                {
                    if (obj != null && !obj.IsDeleted && seen.Add(obj.Id))
                        result.Add(obj);
                }
            }
            return result;
        }

        /// <summary>
        /// Estimates a sensible default TCP point in current world coordinates for the given end joint.
        /// </summary>
        public static Point3d EstimateCurrentTcp(RhinoDoc doc, JointNode endNode)
        {
            if (endNode == null) return Point3d.Origin;

            BoundingBox bb = BoundingBox.Empty;
            foreach (var obj in GetOwnedObjects(doc, endNode))
            {
                if (obj.Id == endNode.AxisObjectId) continue;
                if (obj.Attributes.UserDictionary.GetBool(JointNode.KeyIsCollisionCurve, false)) continue;
                if (obj.Geometry != null)
                    bb.Union(obj.Geometry.GetBoundingBox(true));
            }

            if (bb.IsValid)
                return bb.Center;

            if (GetCurrentWorldAxis(endNode, out var origin, out var _))
                return origin;

            return endNode.ComputedTransform * Point3d.Origin;
        }

        #region Layer & Axis Management Helpers

        public static Guid CreateJointLayer(RhinoDoc doc, Guid parentLayerId, bool isBase, string preferredName = null)
        {
            if (doc == null) return Guid.Empty;

            string baseName = preferredName;
            if (string.IsNullOrWhiteSpace(baseName))
            {
                baseName = isBase ? "Base" : SuggestNextJointName(doc, parentLayerId);
            }
            else
            {
                baseName = MakeUniqueLayerName(doc, parentLayerId, baseName);
            }

            int depth = 0;
            Guid cur = parentLayerId;
            while (cur != Guid.Empty && depth < 256)
            {
                var pl = doc.Layers.FindId(cur);
                if (pl == null) break;
                depth++;
                cur = pl.ParentLayerId;
            }

            var newLayer = new Layer
            {
                Name = baseName,
                ParentLayerId = parentLayerId,
                Color = isBase
                    ? DefaultJointPalette[0]
                    : DefaultJointPalette[(depth % (DefaultJointPalette.Length - 1)) + 1]
            };

            int idx = doc.Layers.Add(newLayer);
            if (idx < 0) return Guid.Empty;

            var created = doc.Layers[idx];
            var node = new JointNode
            {
                LayerId = created.Id,
                LayerIndex = created.Index,
                Name = created.Name,
                FullPath = created.FullPath,
                IsBase = isBase,
                AngleDeg = 0.0,
                MinAngleDeg = -180.0,
                MaxAngleDeg = 180.0,
                AppliedTransform = Transform.Identity,
                ComputedTransform = Transform.Identity
            };
            node.SaveToLayer(doc);

            doc.Layers.SetCurrentLayerIndex(idx, true);
            doc.Views.Redraw();
            return created.Id;
        }

        /// <summary>
        /// Batch-creates a serial robot arm layer chain: Base -> Joint_1 -> Joint_2 -> ... -> Joint_N.
        /// Supports 6-axis, 7-axis, and arbitrarily higher-DOF serial mechanisms.
        /// </summary>
        public static Guid CreateSerialChain(RhinoDoc doc, int dofCount, bool includeBase = true)
        {
            if (doc == null || dofCount < 1) return Guid.Empty;
            if (dofCount > 64) dofCount = 64;

            Guid parentId = Guid.Empty;
            if (includeBase)
            {
                parentId = CreateJointLayer(doc, Guid.Empty, isBase: true, preferredName: "Base");
            }

            Guid lastId = parentId;
            for (int i = 1; i <= dofCount; i++)
            {
                lastId = CreateJointLayer(doc, parentId, isBase: false, preferredName: $"Joint_{i}");
                if (lastId == Guid.Empty) break;
                parentId = lastId;
            }
            return lastId;
        }

        public static bool BindExistingLayerAsJoint(RhinoDoc doc, Guid layerId, bool isBase)
        {
            if (doc == null || layerId == Guid.Empty) return false;
            var layer = doc.Layers.FindId(layerId);
            if (layer == null || layer.IsDeleted || JointNode.IsCollisionLayer(layer)) return false;

            var node = JointNode.IsJointLayer(layer) ? JointNode.FromLayer(layer) : new JointNode
            {
                LayerId = layer.Id,
                LayerIndex = layer.Index,
                Name = layer.Name,
                FullPath = layer.FullPath,
                AppliedTransform = Transform.Identity,
                ComputedTransform = Transform.Identity
            };
            node.IsBase = isBase;
            node.SaveToLayer(doc);
            return true;
        }

        public static bool BindAxisFromCurveObject(RhinoDoc doc, JointNode node, Guid curveObjectId)
        {
            if (doc == null || node == null || curveObjectId == Guid.Empty) return false;
            var obj = doc.Objects.FindId(curveObjectId);
            if (!(obj is CurveObject curveObj)) return false;

            if (!TryExtractAxisFromCurve(curveObj.CurveGeometry, out var worldOrigin, out var worldDir))
                return false;

            // Convert world axis into zero-pose frame using parent's applied transform inverse
            Transform parentApplied = node.Parent != null ? node.Parent.AppliedTransform : Transform.Identity;
            if (!parentApplied.TryGetInverse(out Transform invParent))
                invParent = Transform.Identity;

            Point3d zeroOrigin = invParent * worldOrigin;
            Vector3d zeroDir = invParent * worldDir;
            if (!zeroDir.Unitize()) return false;

            node.IsBase = false;
            node.AxisObjectId = curveObjectId;
            node.ZeroAxisOrigin = zeroOrigin;
            node.ZeroAxisDirection = zeroDir;
            node.SaveToLayer(doc);
            return true;
        }

        public static Guid CreateAndBindAxisLine(RhinoDoc doc, JointNode node, Point3d p0, Point3d p1)
        {
            if (doc == null || node == null) return Guid.Empty;
            if (p0.DistanceTo(p1) < 1e-6) return Guid.Empty;

            var layer = doc.Layers.FindId(node.LayerId);
            if (layer == null || layer.IsDeleted) return Guid.Empty;

            var attr = new ObjectAttributes
            {
                LayerIndex = layer.Index,
                Name = $"Axis_{node.Name}",
                ObjectColor = Color.FromArgb(255, 200, 0),
                ColorSource = ObjectColorSource.ColorFromObject
            };

            Guid lineId = doc.Objects.AddLine(p0, p1, attr);
            if (lineId == Guid.Empty) return Guid.Empty;

            BindAxisFromCurveObject(doc, node, lineId);
            doc.Views.Redraw();
            return lineId;
        }

        private static string SuggestNextJointName(RhinoDoc doc, Guid parentLayerId)
        {
            int maxNum = 0;
            foreach (var layer in doc.Layers)
            {
                if (layer == null || layer.IsDeleted || !JointNode.IsJointLayer(layer)) continue;
                string name = layer.Name ?? string.Empty;
                if (name.StartsWith("Joint_", StringComparison.OrdinalIgnoreCase))
                {
                    if (int.TryParse(name.Substring(6), out int n) && n > maxNum)
                        maxNum = n;
                }
                else if (name.StartsWith("J", StringComparison.OrdinalIgnoreCase))
                {
                    if (int.TryParse(name.Substring(1), out int n) && n > maxNum)
                        maxNum = n;
                }
            }
            return MakeUniqueLayerName(doc, parentLayerId, $"Joint_{maxNum + 1}");
        }

        private static string MakeUniqueLayerName(RhinoDoc doc, Guid parentLayerId, string desired)
        {
            string candidate = desired;
            int suffix = 2;
            while (LayerNameExistsUnderParent(doc, parentLayerId, candidate))
            {
                candidate = $"{desired}_{suffix++}";
            }
            return candidate;
        }

        private static bool LayerNameExistsUnderParent(RhinoDoc doc, Guid parentLayerId, string name)
        {
            foreach (var layer in doc.Layers)
            {
                if (layer == null || layer.IsDeleted) continue;
                if (layer.ParentLayerId == parentLayerId &&
                    string.Equals(layer.Name, name, StringComparison.OrdinalIgnoreCase))
                    return true;
            }
            return false;
        }

        #endregion
    }
}
