using System.Reflection;
using System.Runtime.InteropServices;
using Rhino.PlugIns;

[assembly: PlugInDescription(DescriptionType.Address, "China")]
[assembly: PlugInDescription(DescriptionType.Country, "CN")]
[assembly: PlugInDescription(DescriptionType.Email, "robojoint-plugin@local.dev")]
[assembly: PlugInDescription(DescriptionType.Phone, "")]
[assembly: PlugInDescription(DescriptionType.Fax, "")]
[assembly: PlugInDescription(DescriptionType.Organization, "RoboJoint")]
[assembly: PlugInDescription(DescriptionType.UpdateUrl, "")]
[assembly: PlugInDescription(DescriptionType.WebSite, "https://www.rhino3d.com")]

[assembly: AssemblyTitle("RoboJoint")]
[assembly: AssemblyDescription("Layer-based N-DOF Robotic Arm (6/7/8+ Axis) FK/IK, Collision Intersection & MuJoCo URDF/STL Export Plugin for Rhino 7 / 8 / 9")]
[assembly: AssemblyConfiguration("")]
[assembly: AssemblyCompany("RoboJoint")]
[assembly: AssemblyProduct("RoboJoint")]
[assembly: AssemblyCopyright("Copyright © 2026")]
[assembly: AssemblyTrademark("")]
[assembly: AssemblyCulture("")]

[assembly: ComVisible(false)]

// Plug-in ID (must remain stable across builds)
[assembly: Guid("9C4E12A8-3D7B-4B52-A6F1-8E0C54D91B27")]

[assembly: AssemblyVersion("1.2.0.0")]
[assembly: AssemblyFileVersion("1.2.0.0")]
