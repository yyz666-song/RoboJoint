using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Xml;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace RoboJoint.Core
{
    public enum UrdfMeshQuality
    {
        Draft = 0,
        Standard = 1,
        High = 2
    }

    public class UrdfExportOptions
    {
        public string RobotName { get; set; } = "robojoint_arm";
        public string OutputDirectory { get; set; } = string.Empty;
        public double DefaultDensityKgPerM3 { get; set; } = 2700.0;
        public UrdfMeshQuality VisualQuality { get; set; } = UrdfMeshQuality.Standard;
        public bool SplitCollisionPerPart { get; set; } = true;
        public int CollisionTargetFaces { get; set; } = 1500;
        public bool IncludeMujocoCompilerTag { get; set; } = true;
        public bool UseRosPackagePaths { get; set; } = false;
    }

    public class ComputedLinkInertial
    {
        public double VolumeM3 { get; set; }
        public int ClosedSolidCount { get; set; }
        public int OpenGeometryCount { get; set; }
        public bool UsedBoundingBoxFallback { get; set; }

        public double AutoMassKg { get; set; }
        public double EffectiveMassKg { get; set; }
        public string MassSource { get; set; }

        public Point3d AutoComLocalM { get; set; }
        public Point3d EffectiveComLocalM { get; set; }

        public double AutoIxx { get; set; }
        public double AutoIyy { get; set; }
        public double AutoIzz { get; set; }
        public double AutoIxy { get; set; }
        public double AutoIxz { get; set; }
        public double AutoIyz { get; set; }

        public double Ixx { get; set; }
        public double Iyy { get; set; }
        public double Izz { get; set; }
        public double Ixy { get; set; }
        public double Ixz { get; set; }
        public double Iyz { get; set; }

        public bool IsPhysicallyValid { get; set; }
        public string ValidationNote { get; set; }
    }

    public class UrdfExportReport
    {
        public bool Success { get; set; }
        public string PackageDirectory { get; set; }
        public string UrdfFilePath { get; set; }
        public int LinkCount { get; set; }
        public int JointCount { get; set; }
        public int StlFileCount { get; set; }
        public double TotalMassKg { get; set; }
        public List<string> Warnings { get; } = new List<string>();
        public string ErrorMessage { get; set; }
    }

    /// <summary>
    /// Exports a RoboJoint KinematicTree directly into a MuJoCo-ready URDF package with binary STL meshes,
    /// automatic unit conversion (to meters/radians), world-to-local frame alignment, and hybrid inertial
    /// calculation (Manual Mass priority > Density auto-calculation, with independent CoM &amp; Inertia overrides).
    /// </summary>
    public static class UrdfExporter
    {
        private const int MujocoSafeMaxTriangles = 180000;
        private const double MinValidMassKg = 1e-4;
        private const double MinValidInertia = 1e-7;

        /// <summary>
        /// Computes full mass, CoM, and 3x3 inertia tensor (in Link local frame, meters / kg*m^2)
        /// for a single JointNode using 0-pose geometry. Used both by the Inertia Editor UI and URDF Export.
        /// </summary>
        public static ComputedLinkInertial ComputeLinkInertial(
            RhinoDoc doc,
            JointNode node,
            double fallbackDensityKgPerM3 = 2700.0)
        {
            var res = new ComputedLinkInertial
            {
                MassSource = "空连杆默认",
                EffectiveMassKg = 0.01,
                AutoMassKg = 0.01,
                AutoComLocalM = Point3d.Origin,
                EffectiveComLocalM = Point3d.Origin,
                AutoIxx = 1e-5, AutoIyy = 1e-5, AutoIzz = 1e-5,
                Ixx = 1e-5, Iyy = 1e-5, Izz = 1e-5,
                IsPhysicallyValid = true,
                ValidationNote = "物理合法"
            };

            if (doc == null || node == null) return res;

            double unitToM = GetUnitScaleToMeters(doc);
            Point3d linkOriginM = GetLinkOriginMeters(node, unitToM);
            Transform toLocalMeters = BuildToLocalMetersTransform(node, unitToM, linkOriginM);

            var solidGeoms = new List<GeometryBase>();
            var allGeoms = new List<GeometryBase>();
            ExtractZeroPoseLocalGeometries(doc, node, toLocalMeters, solidGeoms, allGeoms, out int closedCnt, out int openCnt);

            res.ClosedSolidCount = closedCnt;
            res.OpenGeometryCount = openCnt;

            double density = (node.DensityKgPerM3 > 1e-6)
                ? node.DensityKgPerM3
                : Math.Max(fallbackDensityKgPerM3, 1.0);

            bool computedExact = false;
            if (solidGeoms.Count > 0)
            {
                var vmp = VolumeMassProperties.Compute(solidGeoms, true, true, true, true);
                if (vmp != null && vmp.Volume > 1e-12)
                {
                    computedExact = true;
                    res.VolumeM3 = vmp.Volume;
                    res.AutoMassKg = Math.Max(vmp.Volume * density, MinValidMassKg);
                    res.AutoComLocalM = vmp.Centroid;

                    // VolumeMassProperties is computed in meters at unit density (rho = 1):
                    // Moments: (Ixx, Iyy, Izz)
                    // ProductMoments in openNURBS: X = int(xy dV), Y = int(yz dV), Z = int(zx dV)
                    // URDF inertia tensor off-diagonals carry a NEGATIVE sign: Ixy = -int(xy dm), etc.
                    Vector3d moi = vmp.CentroidCoordinatesMomentsOfInertia;
                    Vector3d pm = vmp.CentroidCoordinatesProductMoments;

                    double massScale = node.HasManualMass
                        ? (node.ManualMassKg / vmp.Volume)
                        : density;

                    res.AutoIxx = Math.Max(moi.X * massScale, MinValidInertia);
                    res.AutoIyy = Math.Max(moi.Y * massScale, MinValidInertia);
                    res.AutoIzz = Math.Max(moi.Z * massScale, MinValidInertia);
                    res.AutoIxy = -pm.X * massScale;
                    res.AutoIyz = -pm.Y * massScale;
                    res.AutoIxz = -pm.Z * massScale;
                }
            }

            if (!computedExact && allGeoms.Count > 0)
            {
                // Fallback for open surfaces / non-closed meshes: equivalent solid bounding box
                BoundingBox bb = BoundingBox.Empty;
                foreach (var g in allGeoms)
                    bb.Union(g.GetBoundingBox(true));

                if (bb.IsValid)
                {
                    res.UsedBoundingBoxFallback = true;
                    double dx = Math.Max(bb.Max.X - bb.Min.X, 0.005);
                    double dy = Math.Max(bb.Max.Y - bb.Min.Y, 0.005);
                    double dz = Math.Max(bb.Max.Z - bb.Min.Z, 0.005);
                    double boxVol = dx * dy * dz;
                    // Conservative 0.35 shell fill factor for open CAD shells
                    res.VolumeM3 = boxVol * 0.35;
                    res.AutoMassKg = Math.Max(res.VolumeM3 * density, MinValidMassKg);
                    res.AutoComLocalM = bb.Center;

                    double mUse = node.HasManualMass ? node.ManualMassKg : res.AutoMassKg;
                    res.AutoIxx = Math.Max((mUse / 12.0) * (dy * dy + dz * dz), MinValidInertia);
                    res.AutoIyy = Math.Max((mUse / 12.0) * (dx * dx + dz * dz), MinValidInertia);
                    res.AutoIzz = Math.Max((mUse / 12.0) * (dx * dx + dy * dy), MinValidInertia);
                    res.AutoIxy = 0.0;
                    res.AutoIxz = 0.0;
                    res.AutoIyz = 0.0;
                }
            }

            // Priority 1: Manual mass overrides density-derived mass
            if (node.HasManualMass)
            {
                res.EffectiveMassKg = Math.Max(node.ManualMassKg, MinValidMassKg);
                res.MassSource = computedExact
                    ? "手动质量 (惯量按闭合几何等比缩放)"
                    : (res.UsedBoundingBoxFallback ? "手动质量 (开放曲面，惯量按包围盒估算)" : "手动质量 (空连杆默认惯量)");
            }
            else if (computedExact)
            {
                res.EffectiveMassKg = res.AutoMassKg;
                res.MassSource = $"密度自动计算 ({density:F0} kg/m³)";
            }
            else if (res.UsedBoundingBoxFallback)
            {
                res.EffectiveMassKg = res.AutoMassKg;
                res.MassSource = $"包围盒兜底估算 (存在未封口曲面, {density:F0} kg/m³)";
            }
            else
            {
                res.EffectiveMassKg = 0.01;
                res.MassSource = "空连杆默认 (0.01 kg)";
            }

            // Priority 2: Independent CoM override
            res.EffectiveComLocalM = node.UseCustomCom ? node.CustomComLocalM : res.AutoComLocalM;

            // Priority 3: Independent Inertia Tensor override
            if (node.UseCustomInertia)
            {
                res.Ixx = node.CustomIxx;
                res.Iyy = node.CustomIyy;
                res.Izz = node.CustomIzz;
                res.Ixy = node.CustomIxy;
                res.Ixz = node.CustomIxz;
                res.Iyz = node.CustomIyz;
            }
            else
            {
                res.Ixx = res.AutoIxx;
                res.Iyy = res.AutoIyy;
                res.Izz = res.AutoIzz;
                res.Ixy = res.AutoIxy;
                res.Ixz = res.AutoIxz;
                res.Iyz = res.AutoIyz;
            }

            // Validate positive-definiteness & triangle inequality (required by MuJoCo!)
            res.IsPhysicallyValid = ValidateInertiaTensor(
                res.Ixx, res.Iyy, res.Izz, res.Ixy, res.Ixz, res.Iyz, out string note);
            res.ValidationNote = note;

            return res;
        }

        /// <summary>
        /// Exports the entire kinematic tree to a complete MuJoCo-ready URDF package folder.
        /// </summary>
        public static UrdfExportReport Export(RhinoDoc doc, KinematicTree tree, UrdfExportOptions options)
        {
            var report = new UrdfExportReport();
            if (doc == null || tree == null || tree.Nodes.Count == 0)
            {
                report.ErrorMessage = "当前文档中没有可导出的 Joint / Base 图层。";
                return report;
            }
            if (options == null || string.IsNullOrWhiteSpace(options.OutputDirectory))
            {
                report.ErrorMessage = "请指定有效的导出目录。";
                return report;
            }

            try
            {
                string robotName = SanitizeAsciiId(options.RobotName, "robojoint_arm");
                string packageDir = Path.Combine(options.OutputDirectory, robotName);
                string meshesDir = Path.Combine(packageDir, "meshes");
                Directory.CreateDirectory(packageDir);
                Directory.CreateDirectory(meshesDir);

                double unitToM = GetUnitScaleToMeters(doc);
                MeshingParameters visMp = GetVisualMeshingParams(options.VisualQuality);
                MeshingParameters colMp = MeshingParameters.FastRenderMesh;

                // Assign unique ASCII URDF link/joint names
                var linkNames = new Dictionary<Guid, string>();
                var jointNames = new Dictionary<Guid, string>();
                var usedLinkNames = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
                var usedJointNames = new HashSet<string>(StringComparer.OrdinalIgnoreCase);

                // Determine if we need a synthetic fixed root link (when top-level root is a revolute joint or there are multiple roots)
                bool needSyntheticRoot = tree.Roots.Count > 1 || !tree.Roots[0].IsBase;
                string syntheticRootName = "world_base_link";
                if (needSyntheticRoot) usedLinkNames.Add(syntheticRootName);

                int linkCounter = 1;
                foreach (var node in tree.Nodes)
                {
                    string baseCandidate = node.IsBase
                        ? SanitizeAsciiId(node.Name, "base_link")
                        : SanitizeAsciiId(node.Name, $"link_{linkCounter}");
                    if (node.IsBase && !baseCandidate.EndsWith("_link", StringComparison.OrdinalIgnoreCase))
                        baseCandidate += "_link";
                    else if (!node.IsBase && !baseCandidate.EndsWith("_link", StringComparison.OrdinalIgnoreCase))
                        baseCandidate += "_link";

                    string uniqueLink = MakeUniqueId(baseCandidate, usedLinkNames);
                    linkNames[node.LayerId] = uniqueLink;

                    if (!node.IsBase || node.Parent != null)
                    {
                        string jCandidate = SanitizeAsciiId(node.Name, $"joint_{linkCounter}");
                        if (!jCandidate.EndsWith("_joint", StringComparison.OrdinalIgnoreCase))
                            jCandidate += "_joint";
                        jointNames[node.LayerId] = MakeUniqueId(jCandidate, usedJointNames);
                    }
                    linkCounter++;
                }

                // Compute link origins in meters (World-aligned 0-pose frames -> zero RPY ambiguity!)
                var linkOriginsM = new Dictionary<Guid, Point3d>();
                foreach (var node in tree.Nodes)
                {
                    linkOriginsM[node.LayerId] = GetLinkOriginMeters(node, unitToM);
                }

                string urdfPath = Path.Combine(packageDir, $"{robotName}.urdf");
                var xmlSettings = new XmlWriterSettings
                {
                    Indent = true,
                    IndentChars = "  ",
                    Encoding = new UTF8Encoding(false)
                };

                using (var xw = XmlWriter.Create(urdfPath, xmlSettings))
                {
                    xw.WriteStartDocument();
                    xw.WriteComment($" Generated by RoboJoint v1.2.0 for MuJoCo | Units: meters, radians, kg | Source: {doc.Name ?? "Untitled.3dm"} ");
                    xw.WriteStartElement("robot");
                    xw.WriteAttributeString("name", robotName);

                    // MuJoCo compiler directive (enables direct drag-and-drop into MuJoCo simulate / MjModel.from_xml_path)
                    if (options.IncludeMujocoCompilerTag)
                    {
                        xw.WriteStartElement("mujoco");
                        xw.WriteStartElement("compiler");
                        xw.WriteAttributeString("meshdir", "meshes");
                        xw.WriteAttributeString("balanceinertia", "true");
                        xw.WriteAttributeString("discardvisual", "false");
                        xw.WriteAttributeString("strippath", "true");
                        xw.WriteEndElement(); // compiler
                        xw.WriteEndElement(); // mujoco
                    }

                    // Synthetic root link if needed
                    if (needSyntheticRoot)
                    {
                        xw.WriteComment(" Synthetic fixed root link because top-level joint is movable or multi-root ");
                        xw.WriteStartElement("link");
                        xw.WriteAttributeString("name", syntheticRootName);
                        WriteInertialXml(xw, 0.01, Point3d.Origin, 1e-5, 1e-5, 1e-5, 0, 0, 0);
                        xw.WriteEndElement();
                        report.LinkCount++;
                    }

                    // 1. Write all <link> elements and export binary STL files
                    foreach (var node in tree.Nodes)
                    {
                        string linkName = linkNames[node.LayerId];
                        Point3d linkOriginM = linkOriginsM[node.LayerId];
                        Transform toLocalMeters = BuildToLocalMetersTransform(node, unitToM, linkOriginM);

                        var inertial = ComputeLinkInertial(doc, node, options.DefaultDensityKgPerM3);
                        report.TotalMassKg += inertial.EffectiveMassKg;

                        if (inertial.OpenGeometryCount > 0 && !node.UseCustomInertia)
                        {
                            report.Warnings.Add($"[{node.Name}] 包含 {inertial.OpenGeometryCount} 个未封口曲面/开放网格（已按包围盒兜底估算或按手动质量缩放）。");
                        }
                        if (!inertial.IsPhysicallyValid)
                        {
                            report.Warnings.Add($"[{node.Name}] 惯性张量警告：{inertial.ValidationNote}（已由 MuJoCo balanceinertia 保护，建议检查手动修正值）。");
                        }

                        // Build Visual & Collision STL meshes in Link local frame (meters)
                        var partMeshesVis = BuildLocalPartMeshes(doc, node, toLocalMeters, visMp);
                        var partMeshesCol = BuildLocalPartMeshes(doc, node, toLocalMeters, colMp);

                        string visStlRel = null;
                        if (partMeshesVis.Count > 0)
                        {
                            var mergedVis = MergeMeshes(partMeshesVis);
                            if (mergedVis != null && mergedVis.Faces.Count > 0)
                            {
                                string visFileName = $"{linkName}_vis.stl";
                                int triCount = WriteBinaryStl(mergedVis, Path.Combine(meshesDir, visFileName), MujocoSafeMaxTriangles);
                                if (triCount > 0)
                                {
                                    visStlRel = FormatMeshFilename(visFileName, robotName, options.UseRosPackagePaths);
                                    report.StlFileCount++;
                                }
                            }
                        }

                        var colStlRels = new List<string>();
                        if (partMeshesCol.Count > 0)
                        {
                            if (options.SplitCollisionPerPart && partMeshesCol.Count > 1)
                            {
                                int partIdx = 0;
                                foreach (var pm in partMeshesCol)
                                {
                                    if (pm == null || pm.Faces.Count == 0) continue;
                                    string colFileName = $"{linkName}_col_{partIdx}.stl";
                                    int triCount = WriteBinaryStl(pm, Path.Combine(meshesDir, colFileName),
                                        options.CollisionTargetFaces > 0 ? options.CollisionTargetFaces : MujocoSafeMaxTriangles);
                                    if (triCount > 0)
                                    {
                                        colStlRels.Add(FormatMeshFilename(colFileName, robotName, options.UseRosPackagePaths));
                                        report.StlFileCount++;
                                        partIdx++;
                                    }
                                }
                            }
                            else
                            {
                                var mergedCol = MergeMeshes(partMeshesCol);
                                if (mergedCol != null && mergedCol.Faces.Count > 0)
                                {
                                    string colFileName = $"{linkName}_col.stl";
                                    int triCount = WriteBinaryStl(mergedCol, Path.Combine(meshesDir, colFileName),
                                        options.CollisionTargetFaces > 0 ? options.CollisionTargetFaces : MujocoSafeMaxTriangles);
                                    if (triCount > 0)
                                    {
                                        colStlRels.Add(FormatMeshFilename(colFileName, robotName, options.UseRosPackagePaths));
                                        report.StlFileCount++;
                                    }
                                }
                            }
                        }

                        // Write <link>
                        xw.WriteComment($" Rhino Layer: {node.FullPath} | Mass: {inertial.EffectiveMassKg:F4} kg ({inertial.MassSource}) ");
                        xw.WriteStartElement("link");
                        xw.WriteAttributeString("name", linkName);

                        WriteInertialXml(xw, inertial.EffectiveMassKg, inertial.EffectiveComLocalM,
                            inertial.Ixx, inertial.Iyy, inertial.Izz, inertial.Ixy, inertial.Ixz, inertial.Iyz);

                        if (!string.IsNullOrEmpty(visStlRel))
                        {
                            xw.WriteStartElement("visual");
                            xw.WriteStartElement("origin");
                            xw.WriteAttributeString("xyz", "0 0 0");
                            xw.WriteAttributeString("rpy", "0 0 0");
                            xw.WriteEndElement();
                            xw.WriteStartElement("geometry");
                            xw.WriteStartElement("mesh");
                            xw.WriteAttributeString("filename", visStlRel);
                            xw.WriteEndElement();
                            xw.WriteEndElement();
                            xw.WriteEndElement(); // visual
                        }

                        foreach (var colRel in colStlRels)
                        {
                            xw.WriteStartElement("collision");
                            xw.WriteStartElement("origin");
                            xw.WriteAttributeString("xyz", "0 0 0");
                            xw.WriteAttributeString("rpy", "0 0 0");
                            xw.WriteEndElement();
                            xw.WriteStartElement("geometry");
                            xw.WriteStartElement("mesh");
                            xw.WriteAttributeString("filename", colRel);
                            xw.WriteEndElement();
                            xw.WriteEndElement();
                            xw.WriteEndElement(); // collision
                        }

                        xw.WriteEndElement(); // link
                        report.LinkCount++;
                    }

                    // 2. Write all <joint> elements
                    foreach (var node in tree.Nodes)
                    {
                        string parentLinkName;
                        Point3d parentOriginM;

                        if (node.Parent != null)
                        {
                            parentLinkName = linkNames[node.Parent.LayerId];
                            parentOriginM = linkOriginsM[node.Parent.LayerId];
                        }
                        else if (needSyntheticRoot)
                        {
                            parentLinkName = syntheticRootName;
                            parentOriginM = Point3d.Origin;
                        }
                        else
                        {
                            // Single fixed Base root link needs no parent joint
                            continue;
                        }

                        string childLinkName = linkNames[node.LayerId];
                        string jointName = jointNames[node.LayerId];
                        Point3d childOriginM = linkOriginsM[node.LayerId];
                        Vector3d relOrigin = childOriginM - parentOriginM;

                        bool isRevolute = !node.IsBase && node.HasValidAxis;
                        if (!node.IsBase && !node.HasValidAxis)
                        {
                            report.Warnings.Add($"[{node.Name}] 未绑定旋转轴线，已作为 fixed 固定关节导出。");
                        }

                        string jointType = "fixed";
                        if (isRevolute)
                        {
                            bool isContinuous = (node.MinAngleDeg <= -360.0 && node.MaxAngleDeg >= 360.0);
                            jointType = isContinuous ? "continuous" : "revolute";
                        }

                        xw.WriteStartElement("joint");
                        xw.WriteAttributeString("name", jointName);
                        xw.WriteAttributeString("type", jointType);

                        xw.WriteStartElement("parent");
                        xw.WriteAttributeString("link", parentLinkName);
                        xw.WriteEndElement();

                        xw.WriteStartElement("child");
                        xw.WriteAttributeString("link", childLinkName);
                        xw.WriteEndElement();

                        xw.WriteStartElement("origin");
                        xw.WriteAttributeString("xyz", FormatVec3(relOrigin.X, relOrigin.Y, relOrigin.Z));
                        xw.WriteAttributeString("rpy", "0 0 0");
                        xw.WriteEndElement();

                        if (isRevolute)
                        {
                            Vector3d axis = node.ZeroAxisDirection;
                            axis.Unitize();
                            xw.WriteStartElement("axis");
                            xw.WriteAttributeString("xyz", FormatVec3(axis.X, axis.Y, axis.Z));
                            xw.WriteEndElement();

                            if (jointType == "revolute")
                            {
                                double lowerRad = RhinoMath.ToRadians(Math.Min(node.MinAngleDeg, node.MaxAngleDeg));
                                double upperRad = RhinoMath.ToRadians(Math.Max(node.MinAngleDeg, node.MaxAngleDeg));
                                xw.WriteStartElement("limit");
                                xw.WriteAttributeString("lower", Fmt(lowerRad));
                                xw.WriteAttributeString("upper", Fmt(upperRad));
                                xw.WriteAttributeString("effort", Fmt(Math.Max(node.EffortLimit, 0.1)));
                                xw.WriteAttributeString("velocity", Fmt(Math.Max(node.VelocityLimit, 0.01)));
                                xw.WriteEndElement();
                            }

                            xw.WriteStartElement("dynamics");
                            xw.WriteAttributeString("damping", Fmt(Math.Max(node.JointDamping, 0.0)));
                            xw.WriteAttributeString("friction", Fmt(Math.Max(node.JointFriction, 0.0)));
                            xw.WriteEndElement();
                        }

                        xw.WriteEndElement(); // joint
                        report.JointCount++;
                    }

                    xw.WriteEndElement(); // robot
                    xw.WriteEndDocument();
                }

                report.Success = true;
                report.PackageDirectory = packageDir;
                report.UrdfFilePath = urdfPath;
                return report;
            }
            catch (Exception ex)
            {
                report.Success = false;
                report.ErrorMessage = ex.Message;
                return report;
            }
        }

        /// <summary>
        /// Checks whether a symmetric 3x3 inertia tensor is physically valid (strictly positive eigenvalues
        /// and satisfies the triangle inequality I1 + I2 >= I3).
        /// </summary>
        public static bool ValidateInertiaTensor(
            double ixx, double iyy, double izz,
            double ixy, double ixz, double iyz,
            out string note)
        {
            if (double.IsNaN(ixx) || double.IsNaN(iyy) || double.IsNaN(izz) ||
                double.IsNaN(ixy) || double.IsNaN(ixz) || double.IsNaN(iyz))
            {
                note = "包含无效数值 (NaN)";
                return false;
            }

            if (ixx <= 0.0 || iyy <= 0.0 || izz <= 0.0)
            {
                note = "对角线主惯量 Ixx / Iyy / Izz 必须全部大于 0";
                return false;
            }

            double[] ev = ComputeSymmetric3x3Eigenvalues(ixx, iyy, izz, ixy, ixz, iyz);
            Array.Sort(ev); // ev[0] <= ev[1] <= ev[2]

            if (ev[0] <= 1e-12)
            {
                note = $"惯性矩阵非正定 (最小特征值 {ev[0]:E2} <= 0)";
                return false;
            }

            if (ev[0] + ev[1] < ev[2] * (1.0 - 1e-5))
            {
                note = $"不满足惯量三角不等式 ({ev[0]:E2} + {ev[1]:E2} < {ev[2]:E2})";
                return false;
            }

            note = $"✓ 物理合法 (主惯量: {ev[0]:G4}, {ev[1]:G4}, {ev[2]:G4})";
            return true;
        }

        #region Geometry, STL & Math Helpers

        public static double GetUnitScaleToMeters(RhinoDoc doc)
        {
            if (doc == null) return 0.001;
            double s = RhinoMath.UnitScale(doc.ModelUnitSystem, UnitSystem.Meters);
            return (s > 1e-12 && !double.IsNaN(s) && !double.IsInfinity(s)) ? s : 0.001;
        }

        public static Point3d GetLinkOriginMeters(JointNode node, double unitToM)
        {
            if (node == null || node.IsBase || !node.HasValidAxis)
                return Point3d.Origin;
            return node.ZeroAxisOrigin * unitToM;
        }

        private static Transform BuildToLocalMetersTransform(JointNode node, double unitToM, Point3d linkOriginM)
        {
            Transform invApplied = Transform.Identity;
            if (!node.AppliedTransform.TryGetInverse(out invApplied))
                invApplied = Transform.Identity;

            Transform scaleM = Transform.Scale(Point3d.Origin, unitToM);
            Transform translateToLocal = Transform.Translation(-linkOriginM.X, -linkOriginM.Y, -linkOriginM.Z);
            return translateToLocal * scaleM * invApplied;
        }

        private static void ExtractZeroPoseLocalGeometries(
            RhinoDoc doc,
            JointNode node,
            Transform toLocalMeters,
            List<GeometryBase> closedSolids,
            List<GeometryBase> allGeoms,
            out int closedCount,
            out int openCount)
        {
            closedCount = 0;
            openCount = 0;

            foreach (var obj in KinematicTree.GetOwnedObjects(doc, node))
            {
                if (!IsExportableObject(doc, obj, node.AxisObjectId)) continue;
                CollectGeometryRecursive(doc, obj.Geometry, toLocalMeters, closedSolids, allGeoms, ref closedCount, ref openCount);
            }
        }

        private static void CollectGeometryRecursive(
            RhinoDoc doc,
            GeometryBase geom,
            Transform xform,
            List<GeometryBase> closedSolids,
            List<GeometryBase> allGeoms,
            ref int closedCount,
            ref int openCount)
        {
            if (geom == null) return;

            if (geom is Brep brep)
            {
                var dup = brep.DuplicateBrep();
                dup.Transform(xform);
                allGeoms.Add(dup);
                if (dup.IsSolid) { closedSolids.Add(dup); closedCount++; }
                else { openCount++; }
            }
            else if (geom is Extrusion ext)
            {
                var b = ext.ToBrep(true);
                if (b != null)
                {
                    b.Transform(xform);
                    allGeoms.Add(b);
                    if (b.IsSolid) { closedSolids.Add(b); closedCount++; }
                    else { openCount++; }
                }
            }
            else if (geom is SubD subd)
            {
                var b = subd.ToBrep(new SubDToBrepOptions());
                if (b != null)
                {
                    b.Transform(xform);
                    allGeoms.Add(b);
                    if (b.IsSolid) { closedSolids.Add(b); closedCount++; }
                    else { openCount++; }
                }
            }
            else if (geom is Mesh mesh)
            {
                var dup = mesh.DuplicateMesh();
                dup.Transform(xform);
                allGeoms.Add(dup);
                if (dup.IsClosed) { closedSolids.Add(dup); closedCount++; }
                else { openCount++; }
            }
            else if (geom is InstanceReferenceGeometry instRef)
            {
                var idef = doc.InstanceDefinitions.FindId(instRef.ParentIdefId);
                if (idef == null || idef.IsDeleted) return;
                Transform combined = xform * instRef.Xform;
                foreach (var sub in idef.GetObjects())
                {
                    if (sub != null && !sub.IsDeleted && sub.Visible)
                        CollectGeometryRecursive(doc, sub.Geometry, combined, closedSolids, allGeoms, ref closedCount, ref openCount);
                }
            }
        }

        private static List<Mesh> BuildLocalPartMeshes(
            RhinoDoc doc,
            JointNode node,
            Transform toLocalMeters,
            MeshingParameters mp)
        {
            var result = new List<Mesh>();
            var dummyClosed = new List<GeometryBase>();
            var localGeoms = new List<GeometryBase>();
            ExtractZeroPoseLocalGeometries(doc, node, toLocalMeters, dummyClosed, localGeoms, out _, out _);

            foreach (var g in localGeoms)
            {
                if (g is Mesh m)
                {
                    var dup = m.DuplicateMesh();
                    if (dup.Faces.Count > 0) result.Add(dup);
                }
                else if (g is Brep b)
                {
                    var meshes = Mesh.CreateFromBrep(b, mp);
                    if (meshes != null && meshes.Length > 0)
                    {
                        var joined = MergeMeshes(meshes);
                        if (joined != null && joined.Faces.Count > 0)
                            result.Add(joined);
                    }
                }
            }
            return result;
        }

        private static Mesh MergeMeshes(IEnumerable<Mesh> meshes)
        {
            var joined = new Mesh();
            foreach (var m in meshes)
            {
                if (m != null && m.Vertices.Count > 0 && m.Faces.Count > 0)
                    joined.Append(m);
            }
            if (joined.Faces.Count == 0) return null;
            joined.Faces.ConvertQuadsToTriangles();
            joined.Compact();
            return joined;
        }

        private static int WriteBinaryStl(Mesh sourceMesh, string filePath, int maxTriangles)
        {
            if (sourceMesh == null || sourceMesh.Faces.Count == 0) return 0;

            var mesh = sourceMesh.DuplicateMesh();
            mesh.Faces.ConvertQuadsToTriangles();

            if (maxTriangles > 0 && mesh.Faces.Count > maxTriangles)
            {
                mesh.Reduce(maxTriangles, true, 5, true);
                mesh.Faces.ConvertQuadsToTriangles();
            }

            mesh.Normals.ComputeNormals();
            mesh.FaceNormals.ComputeFaceNormals();

            var validTris = new List<int>(mesh.Faces.Count);
            for (int i = 0; i < mesh.Faces.Count; i++)
            {
                var f = mesh.Faces[i];
                Point3d a = mesh.Vertices[f.A];
                Point3d b = mesh.Vertices[f.B];
                Point3d c = mesh.Vertices[f.C];
                if (!a.IsValid || !b.IsValid || !c.IsValid) continue;

                Vector3d cross = Vector3d.CrossProduct(b - a, c - a);
                if (cross.Length < 1e-14) continue;
                validTris.Add(i);
            }

            if (validTris.Count == 0) return 0;

            using (var fs = new FileStream(filePath, FileMode.Create, FileAccess.Write))
            using (var bw = new BinaryWriter(fs))
            {
                byte[] header = new byte[80];
                byte[] titleBytes = Encoding.ASCII.GetBytes("RoboJoint MuJoCo Binary STL (meters)");
                Array.Copy(titleBytes, header, Math.Min(titleBytes.Length, 80));
                bw.Write(header);
                bw.Write((uint)validTris.Count);

                foreach (int idx in validTris)
                {
                    var f = mesh.Faces[idx];
                    Point3d a = mesh.Vertices[f.A];
                    Point3d b = mesh.Vertices[f.B];
                    Point3d c = mesh.Vertices[f.C];

                    Vector3d n = Vector3d.CrossProduct(b - a, c - a);
                    n.Unitize();

                    bw.Write((float)n.X); bw.Write((float)n.Y); bw.Write((float)n.Z);
                    bw.Write((float)a.X); bw.Write((float)a.Y); bw.Write((float)a.Z);
                    bw.Write((float)b.X); bw.Write((float)b.Y); bw.Write((float)b.Z);
                    bw.Write((float)c.X); bw.Write((float)c.Y); bw.Write((float)c.Z);
                    bw.Write((ushort)0);
                }
            }

            return validTris.Count;
        }

        private static bool IsExportableObject(RhinoDoc doc, RhinoObject obj, Guid axisObjId)
        {
            if (obj == null || obj.IsDeleted || !obj.Visible) return false;
            if (axisObjId != Guid.Empty && obj.Id == axisObjId) return false;
            if (obj.Attributes.UserDictionary.GetBool(JointNode.KeyIsCollisionCurve, false)) return false;

            var layer = doc.Layers.FindIndex(obj.Attributes.LayerIndex);
            if (layer == null || layer.IsDeleted || !layer.IsVisible) return false;

            return obj.Geometry is Brep
                || obj.Geometry is Extrusion
                || obj.Geometry is SubD
                || obj.Geometry is Mesh
                || obj is InstanceObject;
        }

        private static MeshingParameters GetVisualMeshingParams(UrdfMeshQuality quality)
        {
            switch (quality)
            {
                case UrdfMeshQuality.Draft:
                    return MeshingParameters.FastRenderMesh;
                case UrdfMeshQuality.High:
                    return MeshingParameters.QualityRenderMesh;
                default:
                    return MeshingParameters.Default;
            }
        }

        private static void WriteInertialXml(
            XmlWriter xw,
            double massKg,
            Point3d comLocalM,
            double ixx, double iyy, double izz,
            double ixy, double ixz, double iyz)
        {
            xw.WriteStartElement("inertial");

            xw.WriteStartElement("origin");
            xw.WriteAttributeString("xyz", FormatVec3(comLocalM.X, comLocalM.Y, comLocalM.Z));
            xw.WriteAttributeString("rpy", "0 0 0");
            xw.WriteEndElement();

            xw.WriteStartElement("mass");
            xw.WriteAttributeString("value", Fmt(Math.Max(massKg, MinValidMassKg)));
            xw.WriteEndElement();

            xw.WriteStartElement("inertia");
            xw.WriteAttributeString("ixx", FmtSci(ixx));
            xw.WriteAttributeString("ixy", FmtSci(ixy));
            xw.WriteAttributeString("ixz", FmtSci(ixz));
            xw.WriteAttributeString("iyy", FmtSci(iyy));
            xw.WriteAttributeString("iyz", FmtSci(iyz));
            xw.WriteAttributeString("izz", FmtSci(izz));
            xw.WriteEndElement();

            xw.WriteEndElement(); // inertial
        }

        private static string FormatMeshFilename(string fileName, string robotName, bool useRosPackage)
        {
            return useRosPackage
                ? $"package://{robotName}/meshes/{fileName}"
                : $"meshes/{fileName}";
        }

        private static string SanitizeAsciiId(string raw, string fallback)
        {
            if (string.IsNullOrWhiteSpace(raw)) return fallback;
            var sb = new StringBuilder();
            foreach (char ch in raw.Trim())
            {
                if ((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9'))
                    sb.Append(char.ToLowerInvariant(ch));
                else if (ch == '_' || ch == '-' || ch == ' ')
                    sb.Append('_');
            }

            string cleaned = sb.ToString().Trim('_');
            while (cleaned.Contains("__")) cleaned = cleaned.Replace("__", "_");

            if (string.IsNullOrEmpty(cleaned))
                return fallback;
            if (char.IsDigit(cleaned[0]))
                cleaned = "j_" + cleaned;
            return cleaned;
        }

        private static string MakeUniqueId(string candidate, HashSet<string> used)
        {
            if (used.Add(candidate)) return candidate;
            int idx = 2;
            while (!used.Add($"{candidate}_{idx}")) idx++;
            return $"{candidate}_{idx}";
        }

        private static string Fmt(double v)
        {
            if (Math.Abs(v) < 1e-12) v = 0.0;
            return v.ToString("0.######", CultureInfo.InvariantCulture);
        }

        private static string FmtSci(double v)
        {
            if (Math.Abs(v) < 1e-14) v = 0.0;
            return v.ToString("G8", CultureInfo.InvariantCulture);
        }

        private static string FormatVec3(double x, double y, double z)
        {
            return $"{Fmt(x)} {Fmt(y)} {Fmt(z)}";
        }

        /// <summary>
        /// Jacobi eigenvalue solver for a 3x3 real symmetric matrix (used to verify positive-definiteness).
        /// </summary>
        private static double[] ComputeSymmetric3x3Eigenvalues(
            double a00, double a11, double a22,
            double a01, double a02, double a12)
        {
            double[,] m = new double[3, 3]
            {
                { a00, a01, a02 },
                { a01, a11, a12 },
                { a02, a12, a22 }
            };

            for (int iter = 0; iter < 30; iter++)
            {
                int p = 0, q = 1;
                double maxOff = Math.Abs(m[0, 1]);
                if (Math.Abs(m[0, 2]) > maxOff) { p = 0; q = 2; maxOff = Math.Abs(m[0, 2]); }
                if (Math.Abs(m[1, 2]) > maxOff) { p = 1; q = 2; maxOff = Math.Abs(m[1, 2]); }
                if (maxOff < 1e-15) break;

                double diff = m[q, q] - m[p, p];
                double phi = 0.5 * Math.Atan2(2.0 * m[p, q], diff);
                double c = Math.Cos(phi);
                double s = Math.Sin(phi);

                double mpp = c * c * m[p, p] - 2.0 * s * c * m[p, q] + s * s * m[q, q];
                double mqq = s * s * m[p, p] + 2.0 * s * c * m[p, q] + c * c * m[q, q];
                m[p, p] = mpp;
                m[q, q] = mqq;
                m[p, q] = m[q, p] = 0.0;

                int r = 3 - p - q;
                double mrp = c * m[r, p] - s * m[r, q];
                double mrq = s * m[r, p] + c * m[r, q];
                m[r, p] = m[p, r] = mrp;
                m[r, q] = m[q, r] = mrq;
            }

            return new[] { m[0, 0], m[1, 1], m[2, 2] };
        }

        #endregion
    }
}
