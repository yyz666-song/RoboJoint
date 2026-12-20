using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.InteropServices;
using Eto.Drawing;
using Eto.Forms;
using Rhino;
using Rhino.UI;
using RoboJoint.Core;

namespace RoboJoint.UI
{
    /// <summary>
    /// Native Eto.Forms dockable panel for RoboJoint (works in Rhino 7, 8, and 9).
    /// </summary>
    [Guid("7F3A8B21-6C4E-4D19-9E5A-2B1C8F0D4A31")]
    public class RoboJointPanel : Panel, IPanel
    {
        public static Guid PanelId => typeof(RoboJointPanel).GUID;

        private readonly uint _docSerialNumber;
        private KinematicTree _tree = new KinematicTree();
        private Guid _selectedLayerId = Guid.Empty;
        private bool _suppressEvents;

        // UI elements
        private StackLayout _jointsContainer;
        private Label _statusLabel;
        private Label _selectedInfoLabel;
        private CheckBox _chkShowAxes;
        private CheckBox _chkKeepOrientation;
        private CheckBox _chkIgnoreAdjacent;
        private CheckBox _chkIncludeExternal;
        private NumericStepper _numQuickDof;
        private NumericStepper _numSweepStart;
        private NumericStepper _numSweepEnd;
        private NumericStepper _numSweepStep;

        private readonly Dictionary<Guid, JointRowControls> _rowMap = new Dictionary<Guid, JointRowControls>();

        private class JointRowControls
        {
            public Panel Card;
            public Slider AngleSlider;
            public NumericStepper AngleStepper;
            public CheckBox LockBox;
            public Label AxisStatusLabel;
        }

        public RoboJointPanel(uint documentSerialNumber)
        {
            _docSerialNumber = documentSerialNumber;
            Padding = new Padding(8);

            BuildLayout();
            RefreshFromDocument();

            RoboJointPlugin.Instance?.RegisterPanelInstance(this);
        }

        private RhinoDoc Doc => RhinoDoc.FromRuntimeSerialNumber(_docSerialNumber) ?? RhinoDoc.ActiveDoc;

        private void BuildLayout()
        {
            // 1. Header & Layer-Joint Creation Toolbar
            var titleLabel = new Label
            {
                Text = "RoboJoint 多轴机械臂运动与 URDF 插件 v1.2",
                Font = new Font(SystemFont.Bold, 11)
            };

            var btnAddBase = new Button { Text = "+ 基座(Base)", ToolTip = "新建固定基座图层（不旋转，参与碰撞检测）" };
            btnAddBase.Click += (s, e) => OnAddLayer(isBase: true);

            var btnAddJoint = new Button { Text = "+ 添加 Joint", ToolTip = "在当前选中的关节下新建子图层作为新旋转关节（支持任意高自由度）" };
            btnAddJoint.Click += (s, e) => OnAddLayer(isBase: false);

            _numQuickDof = new NumericStepper
            {
                MinValue = 1,
                MaxValue = 32,
                Value = 7,
                Increment = 1,
                DecimalPlaces = 0,
                Width = 48,
                ToolTip = "一键创建的串联旋转关节数量（支持 6轴 / 7轴 / 8轴 / 10轴及以上）"
            };
            var btnQuickChain = new Button
            {
                Text = "一键建链",
                ToolTip = "一键创建 Base -> Joint_1 -> ... -> Joint_N 完整层级图层链"
            };
            btnQuickChain.Click += (s, e) => OnQuickCreateChain();

            var btnBindCurrent = new Button { Text = "绑定当前图层", ToolTip = "将 Rhino 图层面板中当前激活的图层设为 Joint" };
            btnBindCurrent.Click += (s, e) => OnBindCurrentLayer();

            var btnRefresh = new Button { Text = "刷新", ToolTip = "从 Rhino 图层树重新同步关节与轴线" };
            btnRefresh.Click += (s, e) => RefreshFromDocument();

            _chkShowAxes = new CheckBox { Text = "显示旋转轴", Checked = true };
            _chkShowAxes.CheckedChanged += (s, e) =>
            {
                var conduit = RoboJointPlugin.Instance?.Conduit;
                if (conduit != null)
                {
                    conduit.ShowAxes = _chkShowAxes.Checked == true;
                    conduit.Enabled = conduit.ShowAxes || conduit.IsIkPreviewActive;
                    Doc?.Views.Redraw();
                }
            };

            _selectedInfoLabel = new Label
            {
                Text = "提示：支持 6轴 / 7轴及更高自由度机械臂，点 [一键建链] 或 [+ 添加 Joint] 开始。",
                TextColor = Colors.Gray,
                Wrap = WrapMode.Word
            };

            var toolbarRow1 = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                VerticalContentAlignment = VerticalAlignment.Center,
                Spacing = 4,
                Items =
                {
                    new StackLayoutItem(btnAddBase, true),
                    new StackLayoutItem(btnAddJoint, true),
                    new Label { Text = "轴数:" },
                    _numQuickDof,
                    btnQuickChain
                }
            };

            var toolbarRow2 = new TableLayout
            {
                Spacing = new Size(4, 4),
                Rows =
                {
                    new TableRow(
                        new TableCell(btnBindCurrent, true),
                        new TableCell(btnRefresh, false),
                        new TableCell(_chkShowAxes, false))
                }
            };

            // 2. Scrollable Joint List
            _jointsContainer = new StackLayout
            {
                Orientation = Orientation.Vertical,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Spacing = 6,
                Padding = new Padding(2)
            };

            var scrollJoints = new Scrollable
            {
                Content = _jointsContainer,
                Border = BorderType.Line,
                ExpandContentWidth = true
            };

            // 3. IK & Collision & Sweep & Reset Control Section
            var btnIkDrag = new Button
            {
                Text = "末端拖拽牵引 (IK Drag)",
                ToolTip = "在视口拖拽末端关节（或当前选中关节），前级关节自动牵引跟随；7轴及以上自动启用零空间防限位优化"
            };
            btnIkDrag.Click += (s, e) => OnStartIkDrag();

            _chkKeepOrientation = new CheckBox
            {
                Text = "IK 锁末端姿态 (6-DOF / 7轴+零空间优化)",
                Checked = false,
                ToolTip = "开启后拖拽末端时保持夹爪/法兰朝向不变（6轴及以上生效，7轴及以上自动启用冗余零空间肘部平滑）"
            };

            var btnCheckCollision = new Button
            {
                Text = "检测碰撞并生成相交线",
                ToolTip = "计算各关节图层间的精确相交线；归零时交线自动回到各自零件 0 位表面"
            };
            btnCheckCollision.Click += (s, e) => OnCheckCollision();

            _chkIgnoreAdjacent = new CheckBox
            {
                Text = "忽略相邻父子关节",
                Checked = true,
                ToolTip = "忽略直接父子关节在转轴铰链处的正常配合接触"
            };

            _chkIncludeExternal = new CheckBox
            {
                Text = "含外部障碍图层",
                Checked = false,
                ToolTip = "同时检测机械臂与场景中其他非关节可见图层的碰撞"
            };

            // Sweep Controls
            _numSweepStart = new NumericStepper { MinValue = -360, MaxValue = 360, Value = -90, Increment = 15, DecimalPlaces = 0, Width = 58 };
            _numSweepEnd = new NumericStepper { MinValue = -360, MaxValue = 360, Value = 90, Increment = 15, DecimalPlaces = 0, Width = 58 };
            _numSweepStep = new NumericStepper { MinValue = 1, MaxValue = 90, Value = 15, Increment = 5, DecimalPlaces = 0, Width = 52 };

            var btnSweep = new Button
            {
                Text = "单轴扫掠出交线",
                ToolTip = "对当前选中的关节按起止角度与步长自动扫掠检测碰撞，并将交线直接映射到零件表面"
            };
            btnSweep.Click += (s, e) => OnSweepSelectedJoint();

            var sweepRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                VerticalContentAlignment = VerticalAlignment.Center,
                Spacing = 4,
                Items =
                {
                    new Label { Text = "范围:" },
                    _numSweepStart,
                    new Label { Text = "~" },
                    _numSweepEnd,
                    new Label { Text = "步长:" },
                    _numSweepStep,
                    new StackLayoutItem(btnSweep, true)
                }
            };

            // Reset & Utilities
            var btnResetAll = new Button
            {
                Text = "全部归零 Reset (交线随零件回0位)",
                Font = new Font(SystemFont.Bold, 9.5f),
                ToolTip = "将所有关节恢复到 0°，同时保留所有碰撞相交线并自动贴回各自零件的 0 位表面"
            };
            btnResetAll.Click += (s, e) => OnResetAll();

            var btnClearCurves = new Button
            {
                Text = "清空相交线",
                ToolTip = "删除 RoboJoint_Collisions 图层下的所有碰撞相交线"
            };
            btnClearCurves.Click += (s, e) => OnClearCollisionCurves();

            var btnSetNewZero = new Button
            {
                Text = "当前姿态设为0位",
                ToolTip = "将当前机械臂姿态重新标定为 0° 零位"
            };
            btnSetNewZero.Click += (s, e) => OnSetCurrentAsZero();

            var btnExportUrdf = new Button
            {
                Text = "导出 MuJoCo URDF (STL)",
                Font = new Font(SystemFont.Bold, 9.5f),
                ToolTip = "导出标准 MuJoCo URDF 与二进制 STL 网格（支持手动质量优先、密度自动计算、质心与惯性独立修正）"
            };
            btnExportUrdf.Click += (s, e) => OnExportUrdf();

            var utilRow = new TableLayout
            {
                Spacing = new Size(4, 4),
                Rows =
                {
                    new TableRow(
                        new TableCell(btnClearCurves, true),
                        new TableCell(btnSetNewZero, true))
                }
            };

            _statusLabel = new Label
            {
                Text = "就绪",
                Wrap = WrapMode.Word,
                TextColor = Colors.DimGray
            };

            var actionGroup = new GroupBox
            {
                Text = "运动牵引 / 碰撞交线 / 归零",
                Padding = new Padding(6),
                Content = new StackLayout
                {
                    Orientation = Orientation.Vertical,
                    HorizontalContentAlignment = HorizontalAlignment.Stretch,
                    Spacing = 5,
                    Items =
                    {
                        btnIkDrag,
                        _chkKeepOrientation,
                        btnCheckCollision,
                        new StackLayout
                        {
                            Orientation = Orientation.Horizontal,
                            Spacing = 10,
                            Items = { _chkIgnoreAdjacent, _chkIncludeExternal }
                        },
                        sweepRow,
                        btnResetAll,
                        btnExportUrdf,
                        utilRow,
                        _statusLabel
                    }
                }
            };

            // Root Vertical Layout
            Content = new TableLayout
            {
                Spacing = new Size(4, 6),
                Rows =
                {
                    new TableRow(titleLabel),
                    new TableRow(toolbarRow1),
                    new TableRow(toolbarRow2),
                    new TableRow(_selectedInfoLabel),
                    new TableRow(new TableCell(scrollJoints, true)) { ScaleHeight = true },
                    new TableRow(actionGroup)
                }
            };
        }

        public void RefreshFromDocument()
        {
            var doc = Doc;
            if (doc == null) return;

            _suppressEvents = true;
            try
            {
                _tree = KinematicTree.BuildFromDocument(doc);

                // Keep selection valid
                if (_selectedLayerId != Guid.Empty && _tree.FindByLayerId(_selectedLayerId) == null)
                    _selectedLayerId = Guid.Empty;
                if (_selectedLayerId == Guid.Empty && _tree.Nodes.Count > 0)
                    _selectedLayerId = _tree.Nodes[_tree.Nodes.Count - 1].LayerId;

                var conduit = RoboJointPlugin.Instance?.Conduit;
                if (conduit != null)
                {
                    conduit.UpdateTree(_tree);
                    conduit.SelectedLayerId = _selectedLayerId;
                    conduit.ShowAxes = _chkShowAxes.Checked == true;
                    conduit.Enabled = conduit.ShowAxes || conduit.IsIkPreviewActive;
                }

                RebuildJointCards();
                UpdateSelectedInfo();
            }
            finally
            {
                _suppressEvents = false;
            }
        }

        /// <summary>
        /// Lightweight sync of numeric/slider values after IK drag or command execution.
        /// </summary>
        public void SyncValuesFromTree()
        {
            var doc = Doc;
            if (doc == null) return;

            _suppressEvents = true;
            try
            {
                _tree = KinematicTree.BuildFromDocument(doc);
                foreach (var node in _tree.Nodes)
                {
                    if (_rowMap.TryGetValue(node.LayerId, out var row))
                    {
                        if (row.AngleStepper != null)
                            row.AngleStepper.Value = ClampDouble(node.AngleDeg, row.AngleStepper.MinValue, row.AngleStepper.MaxValue);
                        if (row.AngleSlider != null)
                            row.AngleSlider.Value = ClampInt((int)Math.Round(node.AngleDeg * 10.0), row.AngleSlider.MinValue, row.AngleSlider.MaxValue);
                    }
                }

                var conduit = RoboJointPlugin.Instance?.Conduit;
                if (conduit != null)
                    conduit.UpdateTree(_tree);
            }
            finally
            {
                _suppressEvents = false;
            }
        }

        private void RebuildJointCards()
        {
            _jointsContainer.Items.Clear();
            _rowMap.Clear();

            if (_tree.Nodes.Count == 0)
            {
                _jointsContainer.Items.Add(new Label
                {
                    Text = "当前文档尚无 Joint 图层。\n\n使用步骤：\n1. 点击 [+ 基座] 或 [+ 添加 Joint] 新建关节图层\n   （或选中已有图层后点击 [绑定当前图层]）\n2. 把每个连杆零件放进对应图层\n3. 点击每个关节上的 [设轴] 绑定旋转中心线\n4. 拖动角度滑块或点 [末端拖拽 (IK)] 模拟运动\n5. 点击 [检测碰撞并生成相交线] 查看干涉\n6. 点击 [全部归零 Reset]，交线自动贴回各零件 0 位表面！",
                    TextColor = Colors.DimGray,
                    Wrap = WrapMode.Word
                });
                return;
            }

            foreach (var node in _tree.Nodes)
            {
                var card = CreateJointCard(node);
                _jointsContainer.Items.Add(card);
            }
        }

        private Panel CreateJointCard(JointNode node)
        {
            bool isSelected = (node.LayerId == _selectedLayerId);
            // Cap visual indentation so 7-axis, 10-axis, and higher-DOF chains stay readable in narrow sidebars
            int visualDepth = Math.Min(node.Depth, 5);
            string indent = node.Depth > 0
                ? (new string(' ', visualDepth) + (node.Depth > 5 ? $"[L{node.Depth}]└ " : "└ "))
                : "";

            var nameLabel = new Label
            {
                Text = indent + node.Name + (node.IsBase ? " [基座]" : ""),
                Font = new Font(SystemFont.Bold, 9.5f)
            };

            var axisLabel = new Label
            {
                Text = node.IsBase
                    ? "固定"
                    : (node.HasValidAxis ? "✓ 轴已设" : "⚠ 未设轴"),
                TextColor = node.IsBase
                    ? Colors.Gray
                    : (node.HasValidAxis ? Color.FromArgb(16, 150, 90) : Color.FromArgb(217, 119, 6))
            };

            var btnSelect = new Button
            {
                Text = isSelected ? "● 选中" : "选为当前",
                Width = 62,
                ToolTip = "选中此关节作为添加子关节、IK 末端或扫掠目标"
            };
            btnSelect.Click += (s, e) => SelectJoint(node.LayerId);

            var btnSetAxis = new Button
            {
                Text = "设轴",
                Width = 42,
                Visible = !node.IsBase,
                ToolTip = "拾取现有直线或两点绘制此关节的旋转中心轴线"
            };
            btnSetAxis.Click += (s, e) => OnSetAxisForJoint(node.LayerId);

            string massBtnText = node.HasManualMass
                ? $"{node.ManualMassKg:0.##}kg"
                : ((node.UseCustomCom || node.UseCustomInertia) ? "惯性*" : "质量");
            var btnInertia = new Button
            {
                Text = massBtnText,
                Width = 48,
                ToolTip = "设置该连杆的手动质量（优先）、材料密度（辅助）以及质心与惯性张量独立修正（用于 MuJoCo URDF 导出）"
            };
            btnInertia.Click += (s, e) => OnEditLinkInertia(node.LayerId);

            var btnUnbind = new Button
            {
                Text = "×",
                Width = 24,
                ToolTip = "取消该图层的 Joint 标记（不删除图层和模型）"
            };
            btnUnbind.Click += (s, e) => OnUnbindJoint(node.LayerId);

            var topRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                VerticalContentAlignment = VerticalAlignment.Center,
                Spacing = 4,
                Items =
                {
                    new StackLayoutItem(nameLabel, true),
                    axisLabel,
                    btnSetAxis,
                    btnInertia,
                    btnSelect,
                    btnUnbind
                }
            };

            var cardLayout = new StackLayout
            {
                Orientation = Orientation.Vertical,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Spacing = 4,
                Items = { topRow }
            };

            var rowCtrls = new JointRowControls
            {
                AxisStatusLabel = axisLabel
            };

            if (!node.IsBase)
            {
                int minSlider = (int)Math.Round(node.MinAngleDeg * 10.0);
                int maxSlider = (int)Math.Round(node.MaxAngleDeg * 10.0);
                if (minSlider >= maxSlider) { minSlider = -1800; maxSlider = 1800; }

                var slider = new Slider
                {
                    MinValue = minSlider,
                    MaxValue = maxSlider,
                    Value = ClampInt((int)Math.Round(node.AngleDeg * 10.0), minSlider, maxSlider),
                    Enabled = node.HasValidAxis
                };

                var stepper = new NumericStepper
                {
                    MinValue = node.MinAngleDeg,
                    MaxValue = node.MaxAngleDeg,
                    Value = ClampDouble(node.AngleDeg, node.MinAngleDeg, node.MaxAngleDeg),
                    DecimalPlaces = 1,
                    Increment = 5.0,
                    Width = 68,
                    Enabled = node.HasValidAxis
                };

                var btnZero = new Button
                {
                    Text = "0°",
                    Width = 30,
                    Enabled = node.HasValidAxis,
                    ToolTip = "仅将此关节归零"
                };

                var chkLock = new CheckBox
                {
                    Text = "锁",
                    Checked = node.IsLocked,
                    ToolTip = "IK 末端拖拽时锁定此关节不动"
                };

                slider.ValueChanged += (s, e) =>
                {
                    if (_suppressEvents) return;
                    double deg = slider.Value / 10.0;
                    _suppressEvents = true;
                    stepper.Value = ClampDouble(deg, stepper.MinValue, stepper.MaxValue);
                    _suppressEvents = false;
                    ApplySingleJointAngle(node.LayerId, deg, recordUndo: false);
                };

                stepper.ValueChanged += (s, e) =>
                {
                    if (_suppressEvents) return;
                    double deg = stepper.Value;
                    _suppressEvents = true;
                    slider.Value = ClampInt((int)Math.Round(deg * 10.0), slider.MinValue, slider.MaxValue);
                    _suppressEvents = false;
                    ApplySingleJointAngle(node.LayerId, deg, recordUndo: true);
                };

                btnZero.Click += (s, e) =>
                {
                    _suppressEvents = true;
                    stepper.Value = 0.0;
                    slider.Value = ClampInt(0, slider.MinValue, slider.MaxValue);
                    _suppressEvents = false;
                    ApplySingleJointAngle(node.LayerId, 0.0, recordUndo: true);
                };

                chkLock.CheckedChanged += (s, e) =>
                {
                    if (_suppressEvents) return;
                    var target = _tree.FindByLayerId(node.LayerId);
                    if (target != null)
                    {
                        target.IsLocked = chkLock.Checked == true;
                        target.SaveToLayer(Doc);
                    }
                };

                var controlRow = new StackLayout
                {
                    Orientation = Orientation.Horizontal,
                    VerticalContentAlignment = VerticalAlignment.Center,
                    Spacing = 4,
                    Items =
                    {
                        new StackLayoutItem(slider, true),
                        stepper,
                        new Label { Text = "°" },
                        btnZero,
                        chkLock
                    }
                };

                // Compact Min / Max limits row
                var numMin = new NumericStepper { MinValue = -360, MaxValue = 360, Value = node.MinAngleDeg, Increment = 15, DecimalPlaces = 0, Width = 54 };
                var numMax = new NumericStepper { MinValue = -360, MaxValue = 360, Value = node.MaxAngleDeg, Increment = 15, DecimalPlaces = 0, Width = 54 };

                EventHandler<EventArgs> onLimitChanged = (s, e) =>
                {
                    if (_suppressEvents) return;
                    if (numMin.Value >= numMax.Value) return;
                    var target = _tree.FindByLayerId(node.LayerId);
                    if (target == null) return;
                    target.MinAngleDeg = numMin.Value;
                    target.MaxAngleDeg = numMax.Value;
                    target.SaveToLayer(Doc);

                    _suppressEvents = true;
                    slider.MinValue = (int)Math.Round(target.MinAngleDeg * 10.0);
                    slider.MaxValue = (int)Math.Round(target.MaxAngleDeg * 10.0);
                    stepper.MinValue = target.MinAngleDeg;
                    stepper.MaxValue = target.MaxAngleDeg;
                    _suppressEvents = false;
                };
                numMin.ValueChanged += onLimitChanged;
                numMax.ValueChanged += onLimitChanged;

                var limitRow = new StackLayout
                {
                    Orientation = Orientation.Horizontal,
                    VerticalContentAlignment = VerticalAlignment.Center,
                    Spacing = 4,
                    Items =
                    {
                        new Label { Text = "限位:", TextColor = Colors.Gray },
                        numMin,
                        new Label { Text = "~", TextColor = Colors.Gray },
                        numMax,
                        new Label { Text = "°", TextColor = Colors.Gray }
                    }
                };

                cardLayout.Items.Add(controlRow);
                cardLayout.Items.Add(limitRow);

                rowCtrls.AngleSlider = slider;
                rowCtrls.AngleStepper = stepper;
                rowCtrls.LockBox = chkLock;
            }

            var card = new Panel
            {
                Padding = new Padding(6),
                BackgroundColor = isSelected
                    ? Color.FromArgb(45, 59, 130, 246)
                    : Color.FromArgb(16, 128, 128, 128),
                Content = cardLayout
            };

            rowCtrls.Card = card;
            _rowMap[node.LayerId] = rowCtrls;
            return card;
        }

        private void SelectJoint(Guid layerId)
        {
            _selectedLayerId = layerId;
            var doc = Doc;
            if (doc != null)
            {
                var layer = doc.Layers.FindId(layerId);
                if (layer != null && !layer.IsDeleted)
                    doc.Layers.SetCurrentLayerIndex(layer.Index, true);
            }
            RefreshFromDocument();
            Doc?.Views.Redraw();
        }

        private void UpdateSelectedInfo()
        {
            int dofCount = _tree.Nodes.Count(n => !n.IsBase);
            int readyAxes = _tree.Nodes.Count(n => !n.IsBase && n.HasValidAxis);
            var sel = _tree.FindByLayerId(_selectedLayerId);
            if (sel != null)
            {
                _selectedInfoLabel.Text = $"共 {dofCount} 轴 (已设轴 {readyAxes})  |  选中: {sel.Name}";
            }
            else if (_tree.Nodes.Count == 0)
            {
                _selectedInfoLabel.Text = "提示：支持 6轴 / 7轴及更高自由度，点 [一键建链] 或 [+ 添加 Joint] 开始。";
            }
            else
            {
                _selectedInfoLabel.Text = $"共 {dofCount} 轴 (已设轴 {readyAxes})  |  点 [选为当前] 可指定父级/IK末端/扫掠轴。";
            }
        }

        private void ApplySingleJointAngle(Guid layerId, double angleDeg, bool recordUndo)
        {
            var doc = Doc;
            if (doc == null) return;

            var node = _tree.FindByLayerId(layerId);
            if (node == null || node.IsBase || !node.HasValidAxis) return;

            node.AngleDeg = ClampDouble(angleDeg, node.MinAngleDeg, node.MaxAngleDeg);
            PoseEngine.ApplyPose(doc, _tree, recordUndo: recordUndo, redraw: true);

            var conduit = RoboJointPlugin.Instance?.Conduit;
            if (conduit != null)
                conduit.UpdateTree(_tree);
        }

        private void OnQuickCreateChain()
        {
            var doc = Doc;
            if (doc == null) return;

            int dof = Math.Max(1, Math.Min(32, (int)Math.Round(_numQuickDof.Value)));
            Guid leafId = KinematicTree.CreateSerialChain(doc, dof, includeBase: true);
            if (leafId != Guid.Empty)
            {
                _selectedLayerId = leafId;
                RefreshFromDocument();
                SetStatus($"已一键创建 Base + {dof} 轴串联关节图层链（请将各连杆零件放入对应图层并点击 [设轴]）。");
            }
        }

        private void OnAddLayer(bool isBase)
        {
            var doc = Doc;
            if (doc == null) return;

            Guid parentId = Guid.Empty;
            if (!isBase)
            {
                var sel = _tree.FindByLayerId(_selectedLayerId);
                if (sel != null)
                {
                    parentId = sel.LayerId;
                }
                else if (_tree.Nodes.Count > 0)
                {
                    // Default to appending under the last joint in the chain
                    parentId = _tree.Nodes[_tree.Nodes.Count - 1].LayerId;
                }
            }

            Guid newId = KinematicTree.CreateJointLayer(doc, parentId, isBase);
            if (newId != Guid.Empty)
            {
                _selectedLayerId = newId;
                RefreshFromDocument();
                var created = _tree.FindByLayerId(newId);
                SetStatus(isBase
                    ? $"已创建基座图层 [{created?.Name}]，请将底座零件放入该图层。"
                    : $"已创建关节图层 [{created?.Name}]，放入零件后请点击 [设轴] 绑定旋转轴线。");
            }
        }

        private void OnBindCurrentLayer()
        {
            var doc = Doc;
            if (doc == null) return;

            var curLayer = doc.Layers.CurrentLayer;
            if (curLayer == null || curLayer.IsDeleted || JointNode.IsCollisionLayer(curLayer))
            {
                SetStatus("无法绑定当前图层（不能绑定碰撞交线图层）。");
                return;
            }

            bool isFirstRoot = _tree.Nodes.Count == 0 && curLayer.ParentLayerId == Guid.Empty;
            // Default to revolute joint (user can bind Base via +基座 or change later)
            if (KinematicTree.BindExistingLayerAsJoint(doc, curLayer.Id, isBase: false))
            {
                _selectedLayerId = curLayer.Id;
                RefreshFromDocument();
                SetStatus($"已将图层 [{curLayer.Name}] 绑定为 Joint" + (isFirstRoot ? "（请点击 [设轴] 指定旋转中心线）。" : "。"));
            }
        }

        private void OnUnbindJoint(Guid layerId)
        {
            var doc = Doc;
            if (doc == null) return;

            var node = _tree.FindByLayerId(layerId);
            if (node != null && !node.IsAtZeroPose)
            {
                SetStatus("请先点击 [全部归零 Reset] 再移除关节标记，以免模型停在偏转位置。");
                return;
            }

            JointNode.ClearJointMetadata(doc, layerId);
            if (_selectedLayerId == layerId) _selectedLayerId = Guid.Empty;
            RefreshFromDocument();
            SetStatus("已取消该图层的 Joint 标记（图层与几何体已保留）。");
        }

        private void OnSetAxisForJoint(Guid layerId)
        {
            _selectedLayerId = layerId;
            if (RoboJointPlugin.Instance != null)
            {
                RoboJointPlugin.Instance.PendingTargetLayerId = layerId;
            }
            RhinoApp.RunScript("_RoboJointSetAxis", false);
        }

        private void OnStartIkDrag()
        {
            var target = ResolveIkTargetNode();
            if (target == null)
            {
                SetStatus("请先创建至少一个已绑定旋转轴的 Joint。");
                return;
            }

            if (RoboJointPlugin.Instance != null)
            {
                RoboJointPlugin.Instance.PendingTargetLayerId = target.LayerId;
                RoboJointPlugin.Instance.PendingIkKeepOrientation = _chkKeepOrientation.Checked == true;
            }
            RhinoApp.RunScript("_RoboJointIK", false);
        }

        private JointNode ResolveIkTargetNode()
        {
            var sel = _tree.FindByLayerId(_selectedLayerId);
            if (sel != null && !sel.IsBase) return sel;

            // Fallback: pick deepest movable joint
            return _tree.Nodes
                .Where(n => !n.IsBase && n.HasValidAxis)
                .OrderByDescending(n => n.Depth)
                .FirstOrDefault();
        }

        private void OnCheckCollision()
        {
            var doc = Doc;
            if (doc == null) return;

            RefreshFromDocument();
            bool ignoreAdj = _chkIgnoreAdjacent.Checked == true;
            bool includeExt = _chkIncludeExternal.Checked == true;

            SetStatus("正在计算精确碰撞相交线...");
            var report = CollisionEngine.CheckCurrentPose(doc, _tree, ignoreAdj, includeExt);

            if (report.Collisions.Count == 0)
            {
                SetStatus("当前姿态未检测到碰撞。");
            }
            else
            {
                string pairs = string.Join("; ", report.Collisions.Select(c => $"{c.LayerAName}↔{c.LayerBName}({c.CurveCount}条)"));
                SetStatus($"检测到 {report.Collisions.Count} 组碰撞，已生成 {report.TotalCurvesCreated} 条交线（已绑定至各自零件，归零后自动贴回0位表面）：{pairs}");
            }
        }

        private void OnSweepSelectedJoint()
        {
            var doc = Doc;
            if (doc == null) return;

            RefreshFromDocument();
            var target = _tree.FindByLayerId(_selectedLayerId);
            if (target == null || target.IsBase || !target.HasValidAxis)
            {
                SetStatus("请先选中一个已设置旋转轴的 Joint 再执行单轴扫掠检测。");
                return;
            }

            double startDeg = _numSweepStart.Value;
            double endDeg = _numSweepEnd.Value;
            double stepDeg = _numSweepStep.Value;
            bool ignoreAdj = _chkIgnoreAdjacent.Checked == true;
            bool includeExt = _chkIncludeExternal.Checked == true;

            SetStatus($"正在扫掠 [{target.Name}] ({startDeg:F0}° ~ {endDeg:F0}°, 步长 {stepDeg:F0}°)... ");
            var report = CollisionEngine.SweepJointAndDetect(
                doc, _tree, target, startDeg, endDeg, stepDeg, ignoreAdj, includeExt);

            if (report.Collisions.Count == 0)
            {
                SetStatus($"扫掠 [{target.Name}] ({startDeg:F0}°~{endDeg:F0}°) 完成：未发现碰撞。");
            }
            else
            {
                SetStatus($"扫掠 [{target.Name}] 完成：发现 {report.Collisions.Count} 次干涉，共生成 {report.TotalCurvesCreated} 条交线并直接贴合到对应零件表面。");
            }
        }

        private void OnResetAll()
        {
            var doc = Doc;
            if (doc == null) return;

            RefreshFromDocument();
            PoseEngine.ResetAllToZero(doc, _tree, redraw: true);
            RefreshFromDocument();
            SetStatus("已全部归零至 0° 位；所有碰撞相交线已随各自碰撞零件精准回到 0 位表面，可直接修模。");
        }

        private void OnClearCollisionCurves()
        {
            var doc = Doc;
            if (doc == null) return;

            int n = CollisionEngine.ClearAllCollisionCurves(doc);
            SetStatus($"已清空 {n} 条碰撞相交线。");
        }

        private void OnSetCurrentAsZero()
        {
            var doc = Doc;
            if (doc == null) return;

            RefreshFromDocument();
            PoseEngine.SetCurrentAsZeroPose(doc, _tree);
            RefreshFromDocument();
            SetStatus("已将当前机械臂姿态标定为新的 0° 零位。");
        }

        private void OnEditLinkInertia(Guid layerId)
        {
            var doc = Doc;
            if (doc == null) return;

            RefreshFromDocument();
            var node = _tree.FindByLayerId(layerId);
            if (node == null) return;

            using (var dlg = new LinkInertiaDialog(doc, node))
            {
                if (dlg.ShowModal(RhinoEtoApp.MainWindow))
                {
                    RefreshFromDocument();
                    string mode = node.HasManualMass
                        ? $"手动质量 {node.ManualMassKg:F3} kg"
                        : $"自动密度 {node.DensityKgPerM3:F0} kg/m³";
                    SetStatus($"已更新 [{node.Name}] 物理参数：{mode}" +
                              (node.UseCustomCom ? " + 质心修正" : "") +
                              (node.UseCustomInertia ? " + 惯性修正" : ""));
                }
            }
        }

        private void OnExportUrdf()
        {
            var doc = Doc;
            if (doc == null) return;

            RefreshFromDocument();
            if (_tree.Nodes.Count == 0)
            {
                SetStatus("当前没有可导出的 Joint / Base 图层，请先建立关节图层链。");
                return;
            }

            using (var dlg = new UrdfExportDialog(doc, _tree))
            {
                var report = dlg.ShowModal(RhinoEtoApp.MainWindow);
                if (report != null && report.Success)
                {
                    SetStatus($"URDF 导出成功：{report.UrdfFilePath}（{report.LinkCount}连杆 / {report.JointCount}关节 / 总重 {report.TotalMassKg:F3} kg）");
                }
            }
        }

        public void SetStatus(string message)
        {
            _statusLabel.Text = message ?? string.Empty;
        }

        private static double ClampDouble(double v, double min, double max)
        {
            if (v < min) return min;
            if (v > max) return max;
            return v;
        }

        private static int ClampInt(int v, int min, int max)
        {
            if (v < min) return min;
            if (v > max) return max;
            return v;
        }

        #region IPanel implementation

        public void PanelShown(uint documentSerialNumber, ShowPanelReason reason)
        {
            RefreshFromDocument();
        }

        public void PanelHidden(uint documentSerialNumber, ShowPanelReason reason)
        {
        }

        public void PanelClosing(uint documentSerialNumber, bool onCloseDocument)
        {
        }

        #endregion
    }
}
