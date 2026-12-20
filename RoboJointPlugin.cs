using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using Rhino;
using Rhino.PlugIns;
using Rhino.UI;
using RoboJoint.Interaction;
using RoboJoint.UI;

namespace RoboJoint
{
    /// <summary>
    /// Rhino PlugIn entry point for RoboJoint.
    /// </summary>
    public class RoboJointPlugin : PlugIn
    {
        public static RoboJointPlugin Instance { get; private set; }

        public AxisPreviewConduit Conduit { get; private set; }

        /// <summary>
        /// Passed from panel buttons to Rhino commands (_RoboJointSetAxis / _RoboJointIK).
        /// </summary>
        public Guid PendingTargetLayerId { get; set; } = Guid.Empty;

        /// <summary>
        /// Whether _RoboJointIK should keep the end-effector's 3D orientation locked (6-DOF Pose IK).
        /// </summary>
        public bool PendingIkKeepOrientation { get; set; } = false;

        private readonly List<WeakReference<RoboJointPanel>> _panels = new List<WeakReference<RoboJointPanel>>();

        public RoboJointPlugin()
        {
            Instance = this;
        }

        public override PlugInLoadTime LoadTime => PlugInLoadTime.AtStartup;

        protected override LoadReturnCode OnLoad(ref string errorMessage)
        {
            Conduit = new AxisPreviewConduit { ShowAxes = true, Enabled = true };

            System.Drawing.Icon panelIcon = CreateProgrammaticIcon();
            Panels.RegisterPanel(this, typeof(RoboJointPanel), "RoboJoint", panelIcon);

            RhinoDoc.ActiveDocumentChanged += OnDocumentChanged;
            RhinoDoc.EndOpenDocument += OnEndOpenDocument;

            RhinoApp.WriteLine("[RoboJoint] 插件已加载。输入命令 RoboJointPanel 打开控制面板。");
            return LoadReturnCode.Success;
        }

        protected override void OnShutdown()
        {
            RhinoDoc.ActiveDocumentChanged -= OnDocumentChanged;
            RhinoDoc.EndOpenDocument -= OnEndOpenDocument;

            if (Conduit != null)
            {
                Conduit.EndIkPreview();
                Conduit.Enabled = false;
            }
            base.OnShutdown();
        }

        public void RegisterPanelInstance(RoboJointPanel panel)
        {
            if (panel == null) return;
            _panels.RemoveAll(wr => !wr.TryGetTarget(out _));
            _panels.Add(new WeakReference<RoboJointPanel>(panel));
        }

        public void RefreshAllPanels()
        {
            foreach (var wr in _panels.ToArray())
            {
                if (wr.TryGetTarget(out var panel))
                {
                    RhinoApp.InvokeOnUiThread((Action)(() => panel.RefreshFromDocument()));
                }
            }
        }

        public void SyncAllPanels(string statusMessage = null)
        {
            foreach (var wr in _panels.ToArray())
            {
                if (wr.TryGetTarget(out var panel))
                {
                    RhinoApp.InvokeOnUiThread((Action)(() =>
                    {
                        panel.SyncValuesFromTree();
                        if (!string.IsNullOrEmpty(statusMessage))
                            panel.SetStatus(statusMessage);
                    }));
                }
            }
        }

        private void OnDocumentChanged(object sender, DocumentEventArgs e)
        {
            RefreshAllPanels();
        }

        private void OnEndOpenDocument(object sender, DocumentOpenEventArgs e)
        {
            RefreshAllPanels();
        }

        private static System.Drawing.Icon CreateProgrammaticIcon()
        {
            try
            {
                using (var bmp = new Bitmap(32, 32))
                using (var g = Graphics.FromImage(bmp))
                {
                    g.SmoothingMode = SmoothingMode.AntiAlias;
                    g.Clear(Color.Transparent);

                    // Robot arm silhouette icon
                    using (var penArm = new Pen(Color.FromArgb(59, 130, 246), 4.0f) { StartCap = LineCap.Round, EndCap = LineCap.Round })
                    using (var brushBase = new SolidBrush(Color.FromArgb(71, 85, 105)))
                    using (var brushJoint = new SolidBrush(Color.FromArgb(245, 158, 11)))
                    {
                        g.FillRectangle(brushBase, 6, 24, 20, 5);
                        g.DrawLine(penArm, 16, 24, 10, 14);
                        g.DrawLine(penArm, 10, 14, 22, 7);

                        g.FillEllipse(brushJoint, 12, 20, 8, 8);
                        g.FillEllipse(brushJoint, 6, 10, 8, 8);
                        g.FillEllipse(brushJoint, 19, 4, 7, 7);
                    }

                    IntPtr hIcon = bmp.GetHicon();
                    return System.Drawing.Icon.FromHandle(hIcon);
                }
            }
            catch
            {
                return SystemIcons.Application;
            }
        }
    }
}
