using System;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using Eto.Drawing;
using Eto.Forms;
using Rhino;
using RoboJoint.Core;

namespace RoboJoint.UI
{
    /// <summary>
    /// Eto.Forms modal dialog for configuring and executing MuJoCo-ready URDF + Binary STL export.
    /// </summary>
    public class UrdfExportDialog : Dialog<UrdfExportReport>
    {
        private readonly RhinoDoc _doc;
        private readonly KinematicTree _tree;

        private TextBox _txtRobotName;
        private TextBox _txtOutputDir;
        private TextBox _txtDefaultDensity;
        private DropDown _cmbVisualQuality;
        private CheckBox _chkSplitCollision;
        private NumericStepper _numColFaces;
        private CheckBox _chkMujocoTag;
        private CheckBox _chkRosPaths;
        private Label _lblSummary;

        public UrdfExportDialog(RhinoDoc doc, KinematicTree tree)
        {
            _doc = doc;
            _tree = tree;

            Title = "导出 MuJoCo URDF (Binary STL)";
            MinimumSize = new Size(460, 390);
            Padding = new Padding(12);
            Resizable = true;

            BuildUi();
        }

        private void BuildUi()
        {
            string defaultName = "robojoint_arm";
            if (!string.IsNullOrWhiteSpace(_doc?.Name))
            {
                string stem = Path.GetFileNameWithoutExtension(_doc.Name);
                if (!string.IsNullOrWhiteSpace(stem)) defaultName = stem;
            }

            string defaultDir = !string.IsNullOrWhiteSpace(_doc?.Path)
                ? Path.GetDirectoryName(_doc.Path)
                : Environment.GetFolderPath(Environment.SpecialFolder.DesktopDirectory);

            _txtRobotName = new TextBox { Text = defaultName };
            _txtOutputDir = new TextBox { Text = defaultDir };

            var btnBrowse = new Button { Text = "浏览...", Width = 64 };
            btnBrowse.Click += (s, e) =>
            {
                using (var dlg = new SelectFolderDialog { Directory = _txtOutputDir.Text, Title = "选择 URDF 导出根目录" })
                {
                    if (dlg.ShowDialog(this) == DialogResult.Ok && !string.IsNullOrWhiteSpace(dlg.Directory))
                        _txtOutputDir.Text = dlg.Directory;
                }
            };

            _txtDefaultDensity = new TextBox
            {
                Text = "2700",
                Width = 90,
                ToolTip = "当某连杆未填手动质量且未单独指定密度时使用（2700 = 铝合金）"
            };

            _cmbVisualQuality = new DropDown
            {
                Items = { "轻量 (Draft)", "标准 (Standard)", "高精度 (High)" },
                SelectedIndex = 1
            };

            _chkSplitCollision = new CheckBox
            {
                Text = "按独立零件拆分碰撞 STL（MuJoCo 凸包贴合推荐）",
                Checked = true,
                ToolTip = "MuJoCo 会对每个 collision STL 计算凸包；拆分为单零件后凹形连杆碰撞更精确"
            };

            _numColFaces = new NumericStepper
            {
                MinValue = 0,
                MaxValue = 50000,
                Value = 1500,
                Increment = 500,
                DecimalPlaces = 0,
                Width = 84,
                ToolTip = "超过该面数自动简化碰撞网格；设为 0 表示不简化"
            };

            _chkMujocoTag = new CheckBox
            {
                Text = "写入 <mujoco> 编译器配置（meshdir + balanceinertia，可直接拖入 MuJoCo）",
                Checked = true
            };

            _chkRosPaths = new CheckBox
            {
                Text = "使用 ROS package:// 路径（默认使用 MuJoCo 友好相对路径 meshes/...）",
                Checked = false
            };

            int dofCount = _tree.Nodes.Count(n => !n.IsBase);
            int manualMassCount = _tree.Nodes.Count(n => n.HasManualMass);
            int customComCount = _tree.Nodes.Count(n => n.UseCustomCom);
            int customIneCount = _tree.Nodes.Count(n => n.UseCustomInertia);

            _lblSummary = new Label
            {
                Text = $"待导出：{_tree.Nodes.Count} 个连杆图层（含 {dofCount} 个旋转关节） | 当前单位：{_doc?.ModelUnitSystem} → 自动转米 (m)\n" +
                       $"已单独配置：手动质量 {manualMassCount} 个，质心修正 {customComCount} 个，惯性修正 {customIneCount} 个（其余自动按密度计算）。",
                Wrap = WrapMode.Word,
                TextColor = Colors.DimGray
            };

            var basicGrid = new TableLayout
            {
                Spacing = new Size(6, 6),
                Rows =
                {
                    new TableRow(
                        new Label { Text = "机器人名称:" },
                        new TableCell(_txtRobotName, true)),
                    new TableRow(
                        new Label { Text = "导出目录:" },
                        new TableCell(new StackLayout
                        {
                            Orientation = Orientation.Horizontal,
                            Spacing = 4,
                            Items = { new StackLayoutItem(_txtOutputDir, true), btnBrowse }
                        }, true)),
                    new TableRow(
                        new Label { Text = "默认密度 (kg/m³):" },
                        new TableCell(new StackLayout
                        {
                            Orientation = Orientation.Horizontal,
                            VerticalContentAlignment = VerticalAlignment.Center,
                            Spacing = 8,
                            Items =
                            {
                                _txtDefaultDensity,
                                new Label { Text = "外观 STL 精度:" },
                                new StackLayoutItem(_cmbVisualQuality, true)
                            }
                        }, true))
                }
            };

            var colRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                VerticalContentAlignment = VerticalAlignment.Center,
                Spacing = 6,
                Items =
                {
                    new Label { Text = "碰撞 STL 简化目标面数 (0=不简化):" },
                    _numColFaces
                }
            };

            var mujocoGroup = new GroupBox
            {
                Text = "MuJoCo 导出选项（Binary STL）",
                Padding = new Padding(8),
                Content = new StackLayout
                {
                    Orientation = Orientation.Vertical,
                    HorizontalContentAlignment = HorizontalAlignment.Stretch,
                    Spacing = 6,
                    Items =
                    {
                        _chkSplitCollision,
                        colRow,
                        _chkMujocoTag,
                        _chkRosPaths
                    }
                }
            };

            var btnExport = new Button { Text = "开始导出 URDF", Font = new Font(SystemFont.Bold, 9.5f) };
            btnExport.Click += (s, e) => OnExportClicked();

            var btnCancel = new Button { Text = "取消" };
            btnCancel.Click += (s, e) => Close(null);

            DefaultButton = btnExport;
            AbortButton = btnCancel;

            var btnRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 8,
                Items =
                {
                    new StackLayoutItem(null, true),
                    btnExport,
                    btnCancel
                }
            };

            Content = new StackLayout
            {
                Orientation = Orientation.Vertical,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Spacing = 10,
                Items =
                {
                    basicGrid,
                    mujocoGroup,
                    _lblSummary,
                    btnRow
                }
            };
        }

        private void OnExportClicked()
        {
            double defaultDensity = 2700.0;
            if (double.TryParse(_txtDefaultDensity.Text?.Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out double d) && d > 0)
                defaultDensity = d;

            var opts = new UrdfExportOptions
            {
                RobotName = _txtRobotName.Text,
                OutputDirectory = _txtOutputDir.Text,
                DefaultDensityKgPerM3 = defaultDensity,
                VisualQuality = (UrdfMeshQuality)Math.Max(0, Math.Min(2, _cmbVisualQuality.SelectedIndex)),
                SplitCollisionPerPart = _chkSplitCollision.Checked == true,
                CollisionTargetFaces = (int)Math.Round(_numColFaces.Value),
                IncludeMujocoCompilerTag = _chkMujocoTag.Checked == true,
                UseRosPackagePaths = _chkRosPaths.Checked == true
            };

            var report = UrdfExporter.Export(_doc, _tree, opts);
            if (!report.Success)
            {
                MessageBox.Show(this, $"导出失败：{report.ErrorMessage}", "RoboJoint URDF 导出", MessageBoxType.Error);
                return;
            }

            string warnBlock = report.Warnings.Count > 0
                ? "\n\n注意提示：\n- " + string.Join("\n- ", report.Warnings.Take(8))
                : "";

            var openChoice = MessageBox.Show(
                this,
                $"URDF 导出成功！\n\n" +
                $"文件：{report.UrdfFilePath}\n" +
                $"连杆数：{report.LinkCount} | 关节数：{report.JointCount} | STL 文件：{report.StlFileCount}\n" +
                $"整机估算总质量：{report.TotalMassKg:F4} kg" +
                warnBlock +
                "\n\n是否立即打开导出目录？",
                "RoboJoint — MuJoCo URDF 导出完成",
                MessageBoxButtons.YesNo,
                MessageBoxType.Information);

            if (openChoice == DialogResult.Yes && Directory.Exists(report.PackageDirectory))
            {
                try
                {
                    Process.Start("explorer.exe", report.PackageDirectory);
                }
                catch
                {
                    // Ignore explorer launch errors
                }
            }

            Close(report);
        }
    }
}
