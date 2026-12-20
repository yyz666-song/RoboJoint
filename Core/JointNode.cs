using System;
using System.Collections.Generic;
using Rhino;
using Rhino.Collections;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace RoboJoint.Core
{
    /// <summary>
    /// Represents one robotic joint (or fixed base) mapped 1:1 to a Rhino Layer.
    /// Metadata is persisted directly in the Layer's UserDictionary so it saves inside the .3dm file.
    /// </summary>
    public class JointNode
    {
        public const string KeyIsJoint = "RoboJoint_IsJoint";
        public const string KeyIsBase = "RoboJoint_IsBase";
        public const string KeyAxisObjectId = "RoboJoint_AxisObjectId";
        public const string KeyZeroOrigin = "RoboJoint_ZeroOrigin";
        public const string KeyZeroDir = "RoboJoint_ZeroDir";
        public const string KeyAngleDeg = "RoboJoint_AngleDeg";
        public const string KeyMinAngleDeg = "RoboJoint_MinAngleDeg";
        public const string KeyMaxAngleDeg = "RoboJoint_MaxAngleDeg";
        public const string KeyIsLocked = "RoboJoint_IsLocked";
        public const string KeyAppliedXform = "RoboJoint_AppliedXform";

        // URDF / MuJoCo Physics & Inertial Override Keys
        public const string KeyManualMassKg = "RoboJoint_ManualMassKg";
        public const string KeyDensityKgM3 = "RoboJoint_DensityKgM3";
        public const string KeyUseCustomCom = "RoboJoint_UseCustomCom";
        public const string KeyCustomComM = "RoboJoint_CustomComM";
        public const string KeyUseCustomInertia = "RoboJoint_UseCustomInertia";
        public const string KeyCustomIxx = "RoboJoint_CustomIxx";
        public const string KeyCustomIyy = "RoboJoint_CustomIyy";
        public const string KeyCustomIzz = "RoboJoint_CustomIzz";
        public const string KeyCustomIxy = "RoboJoint_CustomIxy";
        public const string KeyCustomIxz = "RoboJoint_CustomIxz";
        public const string KeyCustomIyz = "RoboJoint_CustomIyz";
        public const string KeyEffortLimit = "RoboJoint_EffortLimit";
        public const string KeyVelocityLimit = "RoboJoint_VelocityLimit";
        public const string KeyJointDamping = "RoboJoint_JointDamping";
        public const string KeyJointFriction = "RoboJoint_JointFriction";

        public const string KeyIsCollisionCurve = "RoboJoint_IsCollisionCurve";
        public const string KeyOwnerLayerId = "RoboJoint_OwnerLayerId";
        public const string KeyPoseInfo = "RoboJoint_PoseInfo";
        public const string KeyIgnoreCollision = "RoboJoint_IgnoreCollision";

        public const string CollisionRootLayerName = "RoboJoint_Collisions";

        public Guid LayerId { get; set; }
        public int LayerIndex { get; set; }
        public string Name { get; set; }
        public string FullPath { get; set; }
        public int Depth { get; set; }

        public bool IsBase { get; set; }
        public Guid AxisObjectId { get; set; }
        public Point3d ZeroAxisOrigin { get; set; }
        public Vector3d ZeroAxisDirection { get; set; }

        public double AngleDeg { get; set; }
        public double MinAngleDeg { get; set; } = -180.0;
        public double MaxAngleDeg { get; set; } = 180.0;
        public bool IsLocked { get; set; }

        // URDF / MuJoCo Physical Parameters (Manual Mass > Density Auto; Independent CoM & Inertia Overrides)
        /// <summary>Manual mass in kg. Values &lt;= 0 mean automatic calculation from density.</summary>
        public double ManualMassKg { get; set; } = 0.0;
        /// <summary>Material density in kg/m^3 used when ManualMassKg &lt;= 0 (default 2700 = Aluminum).</summary>
        public double DensityKgPerM3 { get; set; } = 2700.0;
        /// <summary>When true, overrides geometry-computed CoM with CustomComLocalM (meters, link local frame).</summary>
        public bool UseCustomCom { get; set; } = false;
        public Point3d CustomComLocalM { get; set; } = Point3d.Origin;
        /// <summary>When true, overrides geometry-computed inertia tensor with CustomI* (kg*m^2 about CoM).</summary>
        public bool UseCustomInertia { get; set; } = false;
        public double CustomIxx { get; set; } = 1e-4;
        public double CustomIyy { get; set; } = 1e-4;
        public double CustomIzz { get; set; } = 1e-4;
        public double CustomIxy { get; set; } = 0.0;
        public double CustomIxz { get; set; } = 0.0;
        public double CustomIyz { get; set; } = 0.0;

        // Joint Dynamics for URDF / MuJoCo
        public double EffortLimit { get; set; } = 100.0;
        public double VelocityLimit { get; set; } = 3.1416;
        public double JointDamping { get; set; } = 0.5;
        public double JointFriction { get; set; } = 0.1;

        public bool HasManualMass => ManualMassKg > 1e-9;

        /// <summary>
        /// Cumulative transform from 0-pose to the geometry's currently applied pose in RhinoDoc.
        /// </summary>
        public Transform AppliedTransform { get; set; } = Transform.Identity;

        /// <summary>
        /// Target cumulative transform computed by Forward Kinematics for current AngleDeg values.
        /// </summary>
        public Transform ComputedTransform { get; set; } = Transform.Identity;

        public JointNode Parent { get; set; }
        public List<JointNode> Children { get; } = new List<JointNode>();

        /// <summary>
        /// Non-joint sublayers underneath this joint whose objects move rigidly with this joint.
        /// </summary>
        public List<Guid> OwnedSubLayerIds { get; } = new List<Guid>();

        public bool HasValidAxis => !IsBase && ZeroAxisDirection.IsValid && ZeroAxisDirection.Length > 0.5;

        public bool IsAtZeroPose => IsTransformIdentity(AppliedTransform, 1e-9);

        public static bool IsJointLayer(Layer layer)
        {
            if (layer == null || layer.IsDeleted)
                return false;
            return layer.UserDictionary.GetBool(KeyIsJoint, false);
        }

        public static bool IsCollisionLayer(Layer layer)
        {
            if (layer == null || layer.IsDeleted)
                return false;
            string fp = layer.FullPath ?? layer.Name ?? string.Empty;
            return fp.Equals(CollisionRootLayerName, StringComparison.OrdinalIgnoreCase)
                || fp.StartsWith(CollisionRootLayerName + "::", StringComparison.OrdinalIgnoreCase);
        }

        public static JointNode FromLayer(Layer layer)
        {
            var dict = layer.UserDictionary;
            var node = new JointNode
            {
                LayerId = layer.Id,
                LayerIndex = layer.Index,
                Name = layer.Name,
                FullPath = layer.FullPath,
                IsBase = dict.GetBool(KeyIsBase, false),
                AxisObjectId = dict.GetGuid(KeyAxisObjectId, Guid.Empty),
                ZeroAxisOrigin = dict.GetPoint3d(KeyZeroOrigin, Point3d.Origin),
                ZeroAxisDirection = dict.GetVector3d(KeyZeroDir, Vector3d.Unset),
                AngleDeg = dict.GetDouble(KeyAngleDeg, 0.0),
                MinAngleDeg = dict.GetDouble(KeyMinAngleDeg, -180.0),
                MaxAngleDeg = dict.GetDouble(KeyMaxAngleDeg, 180.0),
                IsLocked = dict.GetBool(KeyIsLocked, false),
                AppliedTransform = ReadTransform(dict, KeyAppliedXform),

                ManualMassKg = dict.GetDouble(KeyManualMassKg, 0.0),
                DensityKgPerM3 = dict.GetDouble(KeyDensityKgM3, 2700.0),
                UseCustomCom = dict.GetBool(KeyUseCustomCom, false),
                CustomComLocalM = dict.GetPoint3d(KeyCustomComM, Point3d.Origin),
                UseCustomInertia = dict.GetBool(KeyUseCustomInertia, false),
                CustomIxx = dict.GetDouble(KeyCustomIxx, 1e-4),
                CustomIyy = dict.GetDouble(KeyCustomIyy, 1e-4),
                CustomIzz = dict.GetDouble(KeyCustomIzz, 1e-4),
                CustomIxy = dict.GetDouble(KeyCustomIxy, 0.0),
                CustomIxz = dict.GetDouble(KeyCustomIxz, 0.0),
                CustomIyz = dict.GetDouble(KeyCustomIyz, 0.0),
                EffortLimit = dict.GetDouble(KeyEffortLimit, 100.0),
                VelocityLimit = dict.GetDouble(KeyVelocityLimit, 3.1416),
                JointDamping = dict.GetDouble(KeyJointDamping, 0.5),
                JointFriction = dict.GetDouble(KeyJointFriction, 0.1)
            };

            if (node.ZeroAxisDirection.IsValid && node.ZeroAxisDirection.Length > 1e-9)
                node.ZeroAxisDirection = node.ZeroAxisDirection / node.ZeroAxisDirection.Length;
            else
                node.ZeroAxisDirection = Vector3d.Unset;

            node.ComputedTransform = node.AppliedTransform;
            return node;
        }

        public void SaveToLayer(RhinoDoc doc)
        {
            if (doc == null) return;
            var layer = doc.Layers.FindId(LayerId);
            if (layer == null || layer.IsDeleted) return;

            var dict = layer.UserDictionary;
            dict.Set(KeyIsJoint, true);
            dict.Set(KeyIsBase, IsBase);
            dict.Set(KeyAxisObjectId, AxisObjectId);
            dict.Set(KeyZeroOrigin, ZeroAxisOrigin);
            dict.Set(KeyZeroDir, ZeroAxisDirection.IsValid ? ZeroAxisDirection : Vector3d.Unset);
            dict.Set(KeyAngleDeg, AngleDeg);
            dict.Set(KeyMinAngleDeg, MinAngleDeg);
            dict.Set(KeyMaxAngleDeg, MaxAngleDeg);
            dict.Set(KeyIsLocked, IsLocked);
            dict.Set(KeyAppliedXform, AppliedTransform);

            dict.Set(KeyManualMassKg, ManualMassKg);
            dict.Set(KeyDensityKgM3, DensityKgPerM3);
            dict.Set(KeyUseCustomCom, UseCustomCom);
            dict.Set(KeyCustomComM, CustomComLocalM);
            dict.Set(KeyUseCustomInertia, UseCustomInertia);
            dict.Set(KeyCustomIxx, CustomIxx);
            dict.Set(KeyCustomIyy, CustomIyy);
            dict.Set(KeyCustomIzz, CustomIzz);
            dict.Set(KeyCustomIxy, CustomIxy);
            dict.Set(KeyCustomIxz, CustomIxz);
            dict.Set(KeyCustomIyz, CustomIyz);
            dict.Set(KeyEffortLimit, EffortLimit);
            dict.Set(KeyVelocityLimit, VelocityLimit);
            dict.Set(KeyJointDamping, JointDamping);
            dict.Set(KeyJointFriction, JointFriction);
        }

        public static void ClearJointMetadata(RhinoDoc doc, Guid layerId)
        {
            if (doc == null) return;
            var layer = doc.Layers.FindId(layerId);
            if (layer == null || layer.IsDeleted) return;

            var dict = layer.UserDictionary;
            dict.Remove(KeyIsJoint);
            dict.Remove(KeyIsBase);
            dict.Remove(KeyAxisObjectId);
            dict.Remove(KeyZeroOrigin);
            dict.Remove(KeyZeroDir);
            dict.Remove(KeyAngleDeg);
            dict.Remove(KeyMinAngleDeg);
            dict.Remove(KeyMaxAngleDeg);
            dict.Remove(KeyIsLocked);
            dict.Remove(KeyAppliedXform);
            dict.Remove(KeyManualMassKg);
            dict.Remove(KeyDensityKgM3);
            dict.Remove(KeyUseCustomCom);
            dict.Remove(KeyCustomComM);
            dict.Remove(KeyUseCustomInertia);
            dict.Remove(KeyCustomIxx);
            dict.Remove(KeyCustomIyy);
            dict.Remove(KeyCustomIzz);
            dict.Remove(KeyCustomIxy);
            dict.Remove(KeyCustomIxz);
            dict.Remove(KeyCustomIyz);
            dict.Remove(KeyEffortLimit);
            dict.Remove(KeyVelocityLimit);
            dict.Remove(KeyJointDamping);
            dict.Remove(KeyJointFriction);
        }

        public static Transform ReadTransform(ArchivableDictionary dict, string key)
        {
            if (dict != null && dict.TryGetValue(key, out object val) && val is Transform xform && xform.IsValid)
                return xform;
            return Transform.Identity;
        }

        public static bool IsTransformIdentity(Transform xform, double tol = 1e-11)
        {
            for (int r = 0; r < 4; r++)
            {
                for (int c = 0; c < 4; c++)
                {
                    double expected = (r == c) ? 1.0 : 0.0;
                    if (Math.Abs(xform[r, c] - expected) > tol)
                        return false;
                }
            }
            return true;
        }
    }
}
