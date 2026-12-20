using System;
using System.Globalization;
using Eto.Drawing;
using Eto.Forms;
using Rhino;
using Rhino.Geometry;
using RoboJoint.Core;

namespace RoboJoint.UI
{
    /// <summary>
    /// Per-link physical parameter editor:
    /// Manual Mass priority > Density auto-calculation fallback, plus independent CoM &amp; Inertia Tensor overrides.
    /// </summary>
    public class LinkInertiaDialog : Dialog<bool>
    {
        private readonly RhinoDoc _doc;
        private readonly JointNode _node;

        private TextBox _txtManualMass;
        private TextBox _txtDensity;
        private Label _lblAutoSummary;

        private CheckBox _chkCustomCom;
        private TextBox _txtComX, _txtComY, _txtComZ;

        private CheckBox _chkCustomInertia;
        private TextBox _txtIxx, _txtIyy, _txtIzz, _txtIxy, _txtIxz, _txtIyz;
        private Label _lblValidation;

        private TextBox _txtEffort, _txtVelocity, _txtDamping, _txtFriction;

        private ComputedLinkInertial _lastComputed;

        public LinkInertiaDialog(RhinoDoc doc, JointNode node)
        {
            _doc = doc;
            _node = node;

            Title = $"物理与惯性参数设置 — {node.Name}";
            MinimumSize = new Size(470, 540);
            Padding = new Padding(12);
            Resizable = true;

            BuildUi();
            RecalculatePreview();
        }

        private void BuildUi()
        {
            // 1. Mass & Density section (Manual priority > Density auto)
            _txtManualMass = new TextBox
            {
                Text = _node.HasManualMass ? Fmt(_node.ManualMassKg) : "0",
                Width = 100,
                ToolTip = "填 > 0 优先采用手动质量（惯量按几何体积等比缩放）；填 0 则按密度自动计算"
            };
            _txtDensity = new TextBox
            {
                Text = Fmt(_node.DensityKgPerM3 > 0 ? _node.DensityKgPerM3 : 2700.0),
                Width = 100,
                ToolTip = "当手动质量为 0 时，按闭合几何体积 × 密度自动计算质量与惯量"
            };

            var presetRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 4,
                Items =
                {
                    new Label { Text = "常用密度:", TextColor = Colors.Gray },
                    MakeDensityBtn("铝 2700", 2700),
                    MakeDensityBtn("钢 7850", 7850),
                    MakeDensityBtn("碳纤 1600", 1600),
                    MakeDensityBtn("ABS 1050", 1050),
                    MakeDensityBtn("钛 4500", 4500)
                }
            };

            var btnCalc = new Button { Text = "重新从几何计算", ToolTip = "基于 0 位闭合几何实时重算体积、质量、质心和惯量" };
            btnCalc.Click += (s, e) => RecalculatePreview();

            var btnFillOverrides = new Button { Text = "将自动值填入下方修正框", ToolTip = "把几何自动计算出的质心和惯性张量填入下方文本框，方便微调" };
            btnFillOverrides.Click += (s, e) => FillAutoValuesIntoOverrides();

            _lblAutoSummary = new Label
            {
                Text = "计算中...",
                Wrap = WrapMode.Word,
                TextColor = Colors.DimGray
            };

            var massGroup = new GroupBox
            {
                Text = "1. 质量设置（手动质量优先，为 0 时按密度自动计算）",
                Padding = new Padding(8),
                Content = new StackLayout
                {
                    Orientation = Orientation.Vertical,
                    HorizontalContentAlignment = HorizontalAlignment.Stretch,
                    Spacing = 6,
                    Items =
                    {
                        new StackLayout
                        {
                            Orientation = Orientation.Horizontal,
                            VerticalContentAlignment = VerticalAlignment.Center,
                            Spacing = 6,
                            Items =
                            {
                                new Label { Text = "手动质量 (kg):" },
                                _txtManualMass,
                                new Label { Text = "(0=自动)   材料密度 (kg/m³):" },
                                _txtDensity
                            }
                        },
                        presetRow,
                        new StackLayout
                        {
                            Orientation = Orientation.Horizontal,
                            Spacing = 6,
                            Items = { btnCalc, btnFillOverrides }
                        },
                        _lblAutoSummary
                    }
                }
            };

            // 2. Independent CoM Override
            _chkCustomCom = new CheckBox
            {
                Text = "独立修正质心 CoM（单位：米 m，相对本关节旋转轴心 / 世界朝向）",
                Checked = _node.UseCustomCom
            };
            _txtComX = MakeNumBox(_node.CustomComLocalM.X);
            _txtComY = MakeNumBox(_node.CustomComLocalM.Y);
            _txtComZ = MakeNumBox(_node.CustomComLocalM.Z);

            _chkCustomCom.CheckedChanged += (s, e) => UpdateOverrideEnabled();

            var comGroup = new GroupBox
            {
                Text = "2. 质心位置独立修正 (CoM)",
                Padding = new Padding(8),
                Content = new StackLayout
                {
                    Orientation = Orientation.Vertical,
                    HorizontalContentAlignment = HorizontalAlignment.Stretch,
                    Spacing = 6,
                    Items =
                    {
                        _chkCustomCom,
                        new StackLayout
                        {
                            Orientation = Orientation.Horizontal,
                            VerticalContentAlignment = VerticalAlignment.Center,
                            Spacing = 6,
                            Items =
                            {
                                new Label { Text = "X:" }, _txtComX,
                                new Label { Text = "Y:" }, _txtComY,
                                new Label { Text = "Z:" }, _txtComZ
                            }
                        }
                    }
                }
            };

            // 3. Independent Inertia Tensor Override
            _chkCustomInertia = new CheckBox
            {
                Text = "独立修正 3×3 惯性张量（单位：kg·m²，相对质心，URDF 符号规范）",
                Checked = _node.UseCustomInertia
            };
            _txtIxx = MakeNumBox(_node.CustomIxx);
            _txtIyy = MakeNumBox(_node.CustomIyy);
            _txtIzz = MakeNumBox(_node.CustomIzz);
            _txtIxy = MakeNumBox(_node.CustomIxy);
            _txtIxz = MakeNumBox(_node.CustomIxz);
            _txtIyz = MakeNumBox(_node.CustomIyz);

            _chkCustomInertia.CheckedChanged += (s, e) => { UpdateOverrideEnabled(); ValidateManualInertia(); };
            foreach (var tb in new[] { _txtIxx, _txtIyy, _txtIzz, _txtIxy, _txtIxz, _txtIyz })
                tb.TextChanged += (s, e) => ValidateManualInertia();

            _lblValidation = new Label { Text = "", Wrap = WrapMode.Word };

            var inertiaGrid = new TableLayout
            {
                Spacing = new Size(6, 4),
                Rows =
                {
                    new TableRow(
                        new Label { Text = "Ixx:" }, _txtIxx,
                        new Label { Text = "Iyy:" }, _txtIyy,
                        new Label { Text = "Izz:" }, _txtIzz),
                    new TableRow(
                        new Label { Text = "Ixy:" }, _txtIxy,
                        new Label { Text = "Ixz:" }, _txtIxz,
                        new Label { Text = "Iyz:" }, _txtIyz)
                }
            };

            var inertiaGroup = new GroupBox
            {
                Text = "3. 惯性张量独立修正 (Inertia Tensor)",
                Padding = new Padding(8),
                Content = new StackLayout
                {
                    Orientation = Orientation.Vertical,
                    HorizontalContentAlignment = HorizontalAlignment.Stretch,
                    Spacing = 6,
                    Items =
                    {
                        _chkCustomInertia,
                        inertiaGrid,
                        _lblValidation
                    }
                }
            };

            // 4. Joint Dynamics (only for revolute joints)
            _txtEffort = MakeNumBox(_node.EffortLimit);
            _txtVelocity = MakeNumBox(_node.VelocityLimit);
            _txtDamping = MakeNumBox(_node.JointDamping);
            _txtFriction = MakeNumBox(_node.JointFriction);

            var dynGroup = new GroupBox
            {
                Text = "4. 关节动力学参数 (URDF Limit & Dynamics)",
                Padding = new Padding(8),
                Visible = !_node.IsBase,
                Content = new TableLayout
                {
                    Spacing = new Size(6, 4),
                    Rows =
                    {
                        new TableRow(
                            new Label { Text = "最大力矩 (N·m):" }, _txtEffort,
                            new Label { Text = "最大角速度 (rad/s):" }, _txtVelocity),
                        new TableRow(
                            new Label { Text = "阻尼 Damping:" }, _txtDamping,
                            new Label { Text = "摩擦 Friction:" }, _txtFriction)
                    }
                }
            };

            // 5. OK / Cancel buttons
            var btnOk = new Button { Text = "保存并关闭" };
            btnOk.Click += (s, e) => OnSaveAndClose();

            var btnCancel = new Button { Text = "取消" };
            btnCancel.Click += (s, e) => Close(false);

            DefaultButton = btnOk;
            AbortButton = btnCancel;

            var btnRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 8,
                Items =
                {
                    new StackLayoutItem(null, true),
                    btnOk,
                    btnCancel
                }
            };

            var mainStack = new StackLayout
            {
                Orientation = Orientation.Vertical,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Spacing = 8,
                Items =
                {
                    massGroup,
                    comGroup,
                    inertiaGroup,
                    dynGroup,
                    btnRow
                }
            };

            Content = new Scrollable { Content = mainStack, Border = BorderType.None, ExpandContentWidth = true };
            UpdateOverrideEnabled();
        }

        private Button MakeDensityBtn(string label, double rho)
        {
            var btn = new Button { Text = label, Width = 64 };
            btn.Click += (s, e) =>
            {
                _txtDensity.Text = Fmt(rho);
                RecalculatePreview();
            };
            return btn;
        }

        private static TextBox MakeNumBox(double val)
        {
            return new TextBox { Text = Fmt(val), Width = 92 };
        }

        private void UpdateOverrideEnabled()
        {
            bool comOn = _chkCustomCom.Checked == true;
            _txtComX.Enabled = comOn;
            _txtComY.Enabled = comOn;
            _txtComZ.Enabled = comOn;

            bool ineOn = _chkCustomInertia.Checked == true;
            _txtIxx.Enabled = ineOn;
            _txtIyy.Enabled = ineOn;
            _txtIzz.Enabled = ineOn;
            _txtIxy.Enabled = ineOn;
            _txtIxz.Enabled = ineOn;
            _txtIyz.Enabled = ineOn;
        }

        private void RecalculatePreview()
        {
            // Temporarily preview using current text inputs without mutating persisted node yet
            double manualMass = ParseDouble(_txtManualMass.Text, 0.0);
            double density = ParseDouble(_txtDensity.Text, 2700.0);

            double oldMass = _node.ManualMassKg;
            double oldDensity = _node.DensityKgPerM3;
            bool oldCom = _node.UseCustomCom;
            bool oldIne = _node.UseCustomInertia;
            try
            {
                _node.ManualMassKg = manualMass;
                _node.DensityKgPerM3 = density;
                _node.UseCustomCom = false;
                _node.UseCustomInertia = false;
                _lastComputed = UrdfExporter.ComputeLinkInertial(_doc, _node, density);
            }
            finally
            {
                _node.ManualMassKg = oldMass;
                _node.DensityKgPerM3 = oldDensity;
                _node.UseCustomCom = oldCom;
                _node.UseCustomInertia = oldIne;
            }

            double volCm3 = _lastComputed.VolumeM3 * 1e6;
            string openWarn = _lastComputed.OpenGeometryCount > 0
                ? $"  ⚠ 发现 {_lastComputed.OpenGeometryCount} 个未封口曲面"
                : "";

            _lblAutoSummary.Text =
                $"几何统计：闭合实体 {_lastComputed.ClosedSolidCount} 个，体积 {volCm3:F2} cm³{openWarn}\n" +
                $"生效质量：{_lastComputed.EffectiveMassKg:F4} kg  [{_lastComputed.MassSource}]\n" +
                $"自动质心 (m)：({_lastComputed.AutoComLocalM.X:F4}, {_lastComputed.AutoComLocalM.Y:F4}, {_lastComputed.AutoComLocalM.Z:F4})\n" +
                $"自动惯量 (kg·m²)：Ixx={_lastComputed.AutoIxx:G4}, Iyy={_lastComputed.AutoIyy:G4}, Izz={_lastComputed.AutoIzz:G4} | " +
                $"Ixy={_lastComputed.AutoIxy:G3}, Ixz={_lastComputed.AutoIxz:G3}, Iyz={_lastComputed.AutoIyz:G3}";

            ValidateManualInertia();
        }

        private void FillAutoValuesIntoOverrides()
        {
            RecalculatePreview();
            if (_lastComputed == null) return;

            _txtComX.Text = Fmt(_lastComputed.AutoComLocalM.X);
            _txtComY.Text = Fmt(_lastComputed.AutoComLocalM.Y);
            _txtComZ.Text = Fmt(_lastComputed.AutoComLocalM.Z);

            _txtIxx.Text = Fmt(_lastComputed.AutoIxx);
            _txtIyy.Text = Fmt(_lastComputed.AutoIyy);
            _txtIzz.Text = Fmt(_lastComputed.AutoIzz);
            _txtIxy.Text = Fmt(_lastComputed.AutoIxy);
            _txtIxz.Text = Fmt(_lastComputed.AutoIxz);
            _txtIyz.Text = Fmt(_lastComputed.AutoIyz);

            ValidateManualInertia();
        }

        private void ValidateManualInertia()
        {
            if (_chkCustomInertia.Checked != true)
            {
                if (_lastComputed != null)
                {
                    _lblValidation.Text = "当前采用自动惯量：" + _lastComputed.ValidationNote;
                    _lblValidation.TextColor = _lastComputed.IsPhysicallyValid ? Color.FromArgb(16, 150, 90) : Color.FromArgb(217, 119, 6);
                }
                return;
            }

            bool ok = UrdfExporter.ValidateInertiaTensor(
                ParseDouble(_txtIxx.Text, double.NaN),
                ParseDouble(_txtIyy.Text, double.NaN),
                ParseDouble(_txtIzz.Text, double.NaN),
                ParseDouble(_txtIxy.Text, double.NaN),
                ParseDouble(_txtIxz.Text, double.NaN),
                ParseDouble(_txtIyz.Text, double.NaN),
                out string note);

            _lblValidation.Text = note;
            _lblValidation.TextColor = ok ? Color.FromArgb(16, 150, 90) : Color.FromArgb(220, 38, 38);
        }

        private void OnSaveAndClose()
        {
            _node.ManualMassKg = Math.Max(0.0, ParseDouble(_txtManualMass.Text, 0.0));
            double rho = ParseDouble(_txtDensity.Text, 2700.0);
            _node.DensityKgPerM3 = rho > 0 ? rho : 2700.0;

            _node.UseCustomCom = _chkCustomCom.Checked == true;
            _node.CustomComLocalM = new Point3d(
                ParseDouble(_txtComX.Text, 0.0),
                ParseDouble(_txtComY.Text, 0.0),
                ParseDouble(_txtComZ.Text, 0.0));

            _node.UseCustomInertia = _chkCustomInertia.Checked == true;
            _node.CustomIxx = ParseDouble(_txtIxx.Text, 1e-4);
            _node.CustomIyy = ParseDouble(_txtIyy.Text, 1e-4);
            _node.CustomIzz = ParseDouble(_txtIzz.Text, 1e-4);
            _node.CustomIxy = ParseDouble(_txtIxy.Text, 0.0);
            _node.CustomIxz = ParseDouble(_txtIxz.Text, 0.0);
            _node.CustomIyz = ParseDouble(_txtIyz.Text, 0.0);

            _node.EffortLimit = Math.Max(0.1, ParseDouble(_txtEffort.Text, 100.0));
            _node.VelocityLimit = Math.Max(0.01, ParseDouble(_txtVelocity.Text, 3.1416));
            _node.JointDamping = Math.Max(0.0, ParseDouble(_txtDamping.Text, 0.5));
            _node.JointFriction = Math.Max(0.0, ParseDouble(_txtFriction.Text, 0.1));

            _node.SaveToLayer(_doc);
            Close(true);
        }

        private static double ParseDouble(string s, double fallback)
        {
            if (string.IsNullOrWhiteSpace(s)) return fallback;
            if (double.TryParse(s.Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out double v))
                return v;
            return fallback;
        }

        private static string Fmt(double v)
        {
            if (Math.Abs(v) < 1e-14) return "0";
            return v.ToString("G7", CultureInfo.InvariantCulture);
        }
    }
}
