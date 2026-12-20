using System;
using System.Collections.Generic;
using Rhino;
using Rhino.Geometry;

namespace RoboJoint.Core
{
    public class IkResult
    {
        public double[] SolvedAnglesDeg { get; set; }
        public Point3d AchievedTcp { get; set; }
        public Plane AchievedFrame { get; set; }
        public double FinalError { get; set; }
        public double FinalOrientationErrorDeg { get; set; }
        public bool Converged { get; set; }
        public int Iterations { get; set; }
    }

    /// <summary>
    /// General-purpose Damped Least Squares (DLS) Jacobian Inverse Kinematics solver with
    /// Null-Space Posture Regularization & Joint-Limit Avoidance.
    /// Supports arbitrary N-DOF serial chains (including 6-axis, 7-axis redundant, and 8+ DOF
    /// hyper-redundant arms) for both 3-DOF Position IK and 6-DOF Position+Orientation Pose IK.
    /// </summary>
    public static class IkSolver
    {
        /// <summary>
        /// Solves 3-DOF position IK with null-space posture & joint-limit optimization
        /// for any N-DOF revolute chain (3-DOF, 6-DOF, 7-DOF, 10-DOF, ...).
        /// </summary>
        public static IkResult SolvePosition(
            IList<JointNode> chain,
            Point3d tcpZeroPose,
            Point3d targetWorld,
            double[] initialAnglesDeg = null,
            int maxIterations = 60,
            double positionTolerance = 1e-3,
            bool enableNullSpace = true)
        {
            if (chain == null || chain.Count == 0)
            {
                return new IkResult
                {
                    SolvedAnglesDeg = new double[0],
                    AchievedTcp = tcpZeroPose,
                    AchievedFrame = new Plane(tcpZeroPose, Vector3d.XAxis, Vector3d.YAxis),
                    FinalError = tcpZeroPose.DistanceTo(targetWorld),
                    FinalOrientationErrorDeg = 0.0,
                    Converged = false,
                    Iterations = 0
                };
            }

            int n = chain.Count;
            double[] anglesDeg = new double[n];
            var activeIndices = new List<int>();

            for (int i = 0; i < n; i++)
            {
                var node = chain[i];
                double a = (initialAnglesDeg != null && i < initialAnglesDeg.Length)
                    ? initialAnglesDeg[i]
                    : node.AngleDeg;
                anglesDeg[i] = Clamp(a, node.MinAngleDeg, node.MaxAngleDeg);

                if (!node.IsBase && !node.IsLocked && node.HasValidAxis)
                    activeIndices.Add(i);
            }

            double scale = EstimateChainScale(chain, tcpZeroPose);
            double lambda = 0.04 * scale;
            double lambdaSq = lambda * lambda;
            double effectiveTol = Math.Max(positionTolerance, scale * 1e-5);

            Transform[] parentTransforms = new Transform[n];
            Transform endTransform;
            Point3d currentTcp = EvaluateChainFk(chain, anglesDeg, tcpZeroPose, parentTransforms, out endTransform);
            double currentErr = currentTcp.DistanceTo(targetWorld);

            if (activeIndices.Count == 0 || currentErr <= effectiveTol)
            {
                return new IkResult
                {
                    SolvedAnglesDeg = anglesDeg,
                    AchievedTcp = currentTcp,
                    AchievedFrame = TransformPlane(Plane.WorldXY, endTransform, currentTcp),
                    FinalError = currentErr,
                    FinalOrientationErrorDeg = 0.0,
                    Converged = currentErr <= effectiveTol,
                    Iterations = 0
                };
            }

            int k = activeIndices.Count;
            double[,] J = new double[3, k];
            double[,] A = new double[3, 3];
            double[] rhs = new double[3];
            double[] y = new double[3];
            double[] dThetaRad = new double[k];
            double[] trialAnglesDeg = new double[n];

            // Null-space regularization buffers (active whenever redundant: k > 3)
            bool useNullSpace = enableNullSpace && k > 3;
            double[] dThetaTask = new double[k];
            double[] q0Dot = useNullSpace ? new double[k] : null;
            double[] Jq0 = useNullSpace ? new double[3] : null;
            double[] zNull = useNullSpace ? new double[3] : null;
            double[,] Anull = useNullSpace ? new double[3, 3] : null;
            double nullLambdaSq = (1e-3 * scale) * (1e-3 * scale);

            int iter = 0;
            for (; iter < maxIterations; iter++)
            {
                Vector3d errVec = targetWorld - currentTcp;
                double errNorm = errVec.Length;
                if (errNorm <= effectiveTol)
                {
                    return new IkResult
                    {
                        SolvedAnglesDeg = anglesDeg,
                        AchievedTcp = currentTcp,
                        AchievedFrame = TransformPlane(Plane.WorldXY, endTransform, currentTcp),
                        FinalError = errNorm,
                        FinalOrientationErrorDeg = 0.0,
                        Converged = true,
                        Iterations = iter
                    };
                }

                double maxTargetStep = Math.Max(scale * 0.35, 1e-3);
                Vector3d clampedErr = errNorm > maxTargetStep
                    ? errVec * (maxTargetStep / errNorm)
                    : errVec;

                // Build 3 x k linear Jacobian
                for (int c = 0; c < k; c++)
                {
                    int idx = activeIndices[c];
                    var node = chain[idx];
                    Transform pM = parentTransforms[idx];

                    Point3d axisOrigin = pM * node.ZeroAxisOrigin;
                    Vector3d axisDir = pM * node.ZeroAxisDirection;
                    axisDir.Unitize();

                    Vector3d col = Vector3d.CrossProduct(axisDir, currentTcp - axisOrigin);
                    J[0, c] = col.X;
                    J[1, c] = col.Y;
                    J[2, c] = col.Z;
                }

                // Adaptive Levenberg-Marquardt damping: strong far away / near singularity, tight near target for fast quadratic convergence
                double iterLambda = Clamp(0.05 * errNorm, 0.002 * scale, 0.06 * scale);
                double iterLambdaSq = iterLambda * iterLambda;
                BuildJJtPlusDamping(J, 3, k, iterLambdaSq, A);

                rhs[0] = clampedErr.X;
                rhs[1] = clampedErr.Y;
                rhs[2] = clampedErr.Z;

                if (!SolveLinearSystem(A, rhs, y, 3))
                    break;

                // Primary task velocity: dThetaTask = J^T * y
                for (int c = 0; c < k; c++)
                {
                    dThetaTask[c] = J[0, c] * y[0] + J[1, c] * y[1] + J[2, c] * y[2];
                    dThetaRad[c] = dThetaTask[c];
                }

                // Redundant null-space projection with tight projector damping so task leakage is negligible
                bool addedNull = false;
                if (useNullSpace && errNorm > effectiveTol * 5.0)
                {
                    ComputeNullSpaceGradient(chain, activeIndices, anglesDeg, q0Dot, gain: 0.05);
                    BuildJJtPlusDamping(J, 3, k, nullLambdaSq, Anull);
                    MultiplyJv(J, 3, k, q0Dot, Jq0);
                    if (SolveLinearSystem(Anull, Jq0, zNull, 3))
                    {
                        for (int c = 0; c < k; c++)
                        {
                            double proj = J[0, c] * zNull[0] + J[1, c] * zNull[1] + J[2, c] * zNull[2];
                            dThetaRad[c] += (q0Dot[c] - proj);
                        }
                        addedNull = true;
                    }
                }

                // Try combined (task + null-space) step first; if null-space stalls fine convergence, fall back to pure task step
                bool accepted = TryLineSearchPosition(
                    chain, activeIndices, anglesDeg, trialAnglesDeg, dThetaRad,
                    tcpZeroPose, targetWorld, currentErr, parentTransforms,
                    out currentTcp, out endTransform, out currentErr);

                if (!accepted && addedNull)
                {
                    accepted = TryLineSearchPosition(
                        chain, activeIndices, anglesDeg, trialAnglesDeg, dThetaTask,
                        tcpZeroPose, targetWorld, currentErr, parentTransforms,
                        out currentTcp, out endTransform, out currentErr);
                }

                if (!accepted)
                {
                    currentTcp = EvaluateChainFk(chain, anglesDeg, tcpZeroPose, parentTransforms, out endTransform);
                    break;
                }
            }

            return new IkResult
            {
                SolvedAnglesDeg = anglesDeg,
                AchievedTcp = currentTcp,
                AchievedFrame = TransformPlane(Plane.WorldXY, endTransform, currentTcp),
                FinalError = currentErr,
                FinalOrientationErrorDeg = 0.0,
                Converged = currentErr <= effectiveTol,
                Iterations = iter
            };
        }

        /// <summary>
        /// Solves full 6-DOF Pose IK (3D Position + 3D Orientation) with Null-Space Redundancy
        /// Optimization for 6-axis, 7-axis, and higher-DOF robot arms (k >= 6; for k >= 7, the extra
        /// DOFs smoothly optimize posture and avoid joint limits while keeping TCP pose exact!).
        /// </summary>
        public static IkResult SolvePose6D(
            IList<JointNode> chain,
            Plane tcpFrameZeroPose,
            Plane targetFrameWorld,
            double[] initialAnglesDeg = null,
            int maxIterations = 70,
            double positionTolerance = 1e-3,
            double orientationToleranceDeg = 0.25,
            bool enableNullSpace = true)
        {
            if (chain == null || chain.Count == 0)
            {
                return new IkResult
                {
                    SolvedAnglesDeg = new double[0],
                    AchievedTcp = tcpFrameZeroPose.Origin,
                    AchievedFrame = tcpFrameZeroPose,
                    FinalError = tcpFrameZeroPose.Origin.DistanceTo(targetFrameWorld.Origin),
                    FinalOrientationErrorDeg = ComputeOrientationErrorDeg(tcpFrameZeroPose, targetFrameWorld),
                    Converged = false,
                    Iterations = 0
                };
            }

            int n = chain.Count;
            double[] anglesDeg = new double[n];
            var activeIndices = new List<int>();

            for (int i = 0; i < n; i++)
            {
                var node = chain[i];
                double a = (initialAnglesDeg != null && i < initialAnglesDeg.Length)
                    ? initialAnglesDeg[i]
                    : node.AngleDeg;
                anglesDeg[i] = Clamp(a, node.MinAngleDeg, node.MaxAngleDeg);

                if (!node.IsBase && !node.IsLocked && node.HasValidAxis)
                    activeIndices.Add(i);
            }

            // If fewer than 6 active joints, fall back gracefully to 3-DOF position IK
            if (activeIndices.Count < 6)
            {
                return SolvePosition(chain, tcpFrameZeroPose.Origin, targetFrameWorld.Origin,
                    anglesDeg, maxIterations, positionTolerance, enableNullSpace);
            }

            double scale = EstimateChainScale(chain, tcpFrameZeroPose.Origin);
            // Weight orientation rows by characteristic arm scale (~0.5 * scale) so mm & radians balance cleanly
            double oriWeight = Math.Max(scale * 0.45, 1.0);
            double lambda = 0.045 * scale;
            double lambdaSq = lambda * lambda;

            double effectivePosTol = Math.Max(positionTolerance, scale * 1e-5);
            double effectiveOriTolRad = RhinoMath.ToRadians(Math.Max(orientationToleranceDeg, 0.05));

            Transform[] parentTransforms = new Transform[n];
            Transform endTransform;
            Point3d currentTcp = EvaluateChainFk(chain, anglesDeg, tcpFrameZeroPose.Origin, parentTransforms, out endTransform);
            Plane currentFrame = TransformFrame(tcpFrameZeroPose, endTransform);

            Vector3d posErr = targetFrameWorld.Origin - currentTcp;
            Vector3d oriErr = ComputeOrientationErrorAxisAngle(currentFrame, targetFrameWorld);
            double currentCost = ComputePoseCost(posErr, oriErr, oriWeight);

            int k = activeIndices.Count;
            double[,] J = new double[6, k];
            double[,] A = new double[6, 6];
            double[] rhs = new double[6];
            double[] y = new double[6];
            double[] dThetaRad = new double[k];
            double[] trialAnglesDeg = new double[n];

            // Null-space redundancy optimization activates automatically for 7-axis and higher-DOF arms (k > 6)!
            bool useNullSpace = enableNullSpace && k > 6;
            double[] dThetaTask = new double[k];
            double[] q0Dot = useNullSpace ? new double[k] : null;
            double[] Jq0 = useNullSpace ? new double[6] : null;
            double[] zNull = useNullSpace ? new double[6] : null;
            double[,] Anull = useNullSpace ? new double[6, 6] : null;
            double nullLambdaSq = (1e-3 * scale) * (1e-3 * scale);

            int iter = 0;
            for (; iter < maxIterations; iter++)
            {
                if (posErr.Length <= effectivePosTol && oriErr.Length <= effectiveOriTolRad)
                {
                    return new IkResult
                    {
                        SolvedAnglesDeg = anglesDeg,
                        AchievedTcp = currentTcp,
                        AchievedFrame = currentFrame,
                        FinalError = posErr.Length,
                        FinalOrientationErrorDeg = RhinoMath.ToDegrees(oriErr.Length),
                        Converged = true,
                        Iterations = iter
                    };
                }

                // Clamp per-iteration task step for smooth tracking
                double maxPosStep = Math.Max(scale * 0.30, 1e-3);
                Vector3d clampedPos = posErr.Length > maxPosStep
                    ? posErr * (maxPosStep / posErr.Length)
                    : posErr;

                const double maxOriStep = 0.35; // ~20 deg
                Vector3d clampedOri = oriErr.Length > maxOriStep
                    ? oriErr * (maxOriStep / oriErr.Length)
                    : oriErr;

                // Build 6 x k geometric Jacobian [J_v ; oriWeight * J_w]
                for (int c = 0; c < k; c++)
                {
                    int idx = activeIndices[c];
                    var node = chain[idx];
                    Transform pM = parentTransforms[idx];

                    Point3d axisOrigin = pM * node.ZeroAxisOrigin;
                    Vector3d axisDir = pM * node.ZeroAxisDirection;
                    axisDir.Unitize();

                    Vector3d lin = Vector3d.CrossProduct(axisDir, currentTcp - axisOrigin);
                    J[0, c] = lin.X;
                    J[1, c] = lin.Y;
                    J[2, c] = lin.Z;
                    J[3, c] = axisDir.X * oriWeight;
                    J[4, c] = axisDir.Y * oriWeight;
                    J[5, c] = axisDir.Z * oriWeight;
                }

                // Adaptive Levenberg-Marquardt damping for fast quadratic convergence on 7-DOF, 10-DOF, and higher-DOF chains
                double iterLambda = Clamp(0.05 * currentCost, 0.002 * scale, 0.06 * scale);
                double iterLambdaSq = iterLambda * iterLambda;
                BuildJJtPlusDamping(J, 6, k, iterLambdaSq, A);

                rhs[0] = clampedPos.X;
                rhs[1] = clampedPos.Y;
                rhs[2] = clampedPos.Z;
                rhs[3] = clampedOri.X * oriWeight;
                rhs[4] = clampedOri.Y * oriWeight;
                rhs[5] = clampedOri.Z * oriWeight;

                if (!SolveLinearSystem(A, rhs, y, 6))
                    break;

                // Primary 6-DOF task velocity: dThetaTask = J^T * y
                for (int c = 0; c < k; c++)
                {
                    double sum = 0.0;
                    for (int r = 0; r < 6; r++) sum += J[r, c] * y[r];
                    dThetaTask[c] = sum;
                    dThetaRad[c] = sum;
                }

                // 7-DOF+ Null-space redundancy optimization with tight projector damping
                bool addedNull = false;
                if (useNullSpace && (posErr.Length > effectivePosTol * 5.0 || oriErr.Length > effectiveOriTolRad * 5.0))
                {
                    ComputeNullSpaceGradient(chain, activeIndices, anglesDeg, q0Dot, gain: 0.06);
                    BuildJJtPlusDamping(J, 6, k, nullLambdaSq, Anull);
                    MultiplyJv(J, 6, k, q0Dot, Jq0);
                    if (SolveLinearSystem(Anull, Jq0, zNull, 6))
                    {
                        for (int c = 0; c < k; c++)
                        {
                            double proj = 0.0;
                            for (int r = 0; r < 6; r++) proj += J[r, c] * zNull[r];
                            dThetaRad[c] += (q0Dot[c] - proj);
                        }
                        addedNull = true;
                    }
                }

                bool accepted = TryLineSearchPose6D(
                    chain, activeIndices, anglesDeg, trialAnglesDeg, dThetaRad,
                    tcpFrameZeroPose, targetFrameWorld, oriWeight, currentCost, parentTransforms,
                    out currentTcp, out endTransform, out currentFrame, out posErr, out oriErr, out currentCost);

                if (!accepted && addedNull)
                {
                    accepted = TryLineSearchPose6D(
                        chain, activeIndices, anglesDeg, trialAnglesDeg, dThetaTask,
                        tcpFrameZeroPose, targetFrameWorld, oriWeight, currentCost, parentTransforms,
                        out currentTcp, out endTransform, out currentFrame, out posErr, out oriErr, out currentCost);
                }

                if (!accepted)
                {
                    currentTcp = EvaluateChainFk(chain, anglesDeg, tcpFrameZeroPose.Origin, parentTransforms, out endTransform);
                    currentFrame = TransformFrame(tcpFrameZeroPose, endTransform);
                    posErr = targetFrameWorld.Origin - currentTcp;
                    oriErr = ComputeOrientationErrorAxisAngle(currentFrame, targetFrameWorld);
                    break;
                }
            }

            return new IkResult
            {
                SolvedAnglesDeg = anglesDeg,
                AchievedTcp = currentTcp,
                AchievedFrame = currentFrame,
                FinalError = posErr.Length,
                FinalOrientationErrorDeg = RhinoMath.ToDegrees(oriErr.Length),
                Converged = (posErr.Length <= effectivePosTol && oriErr.Length <= effectiveOriTolRad),
                Iterations = iter
            };
        }

        #region Redundant Null-Space & Math Helpers

        private static bool TryLineSearchPosition(
            IList<JointNode> chain,
            IList<int> activeIndices,
            double[] anglesDeg,
            double[] trialAnglesDeg,
            double[] stepRad,
            Point3d tcpZeroPose,
            Point3d targetWorld,
            double currentErr,
            Transform[] parentTransforms,
            out Point3d outTcp,
            out Transform outEndTransform,
            out double outErr)
        {
            int n = chain.Count;
            int k = activeIndices.Count;
            double maxDelta = 0.0;
            for (int c = 0; c < k; c++)
            {
                double absDt = Math.Abs(stepRad[c]);
                if (absDt > maxDelta) maxDelta = absDt;
            }
            const double maxStepRad = 0.2618; // ~15 deg
            double alpha = (maxDelta > maxStepRad) ? (maxStepRad / maxDelta) : 1.0;

            for (int ls = 0; ls < 5; ls++)
            {
                Array.Copy(anglesDeg, trialAnglesDeg, n);
                for (int c = 0; c < k; c++)
                {
                    int idx = activeIndices[c];
                    var node = chain[idx];
                    double nextDeg = anglesDeg[idx] + RhinoMath.ToDegrees(stepRad[c] * alpha);
                    trialAnglesDeg[idx] = Clamp(nextDeg, node.MinAngleDeg, node.MaxAngleDeg);
                }

                Transform trialEndM;
                Point3d trialTcp = EvaluateChainFk(chain, trialAnglesDeg, tcpZeroPose, parentTransforms, out trialEndM);
                double trialErr = trialTcp.DistanceTo(targetWorld);

                if (trialErr < currentErr - 1e-9)
                {
                    Array.Copy(trialAnglesDeg, anglesDeg, n);
                    outTcp = trialTcp;
                    outEndTransform = trialEndM;
                    outErr = trialErr;
                    return true;
                }
                alpha *= 0.5;
            }

            outTcp = Point3d.Unset;
            outEndTransform = Transform.Identity;
            outErr = currentErr;
            return false;
        }

        private static bool TryLineSearchPose6D(
            IList<JointNode> chain,
            IList<int> activeIndices,
            double[] anglesDeg,
            double[] trialAnglesDeg,
            double[] stepRad,
            Plane tcpFrameZeroPose,
            Plane targetFrameWorld,
            double oriWeight,
            double currentCost,
            Transform[] parentTransforms,
            out Point3d outTcp,
            out Transform outEndTransform,
            out Plane outFrame,
            out Vector3d outPosErr,
            out Vector3d outOriErr,
            out double outCost)
        {
            int n = chain.Count;
            int k = activeIndices.Count;
            double maxDelta = 0.0;
            for (int c = 0; c < k; c++)
            {
                double absDt = Math.Abs(stepRad[c]);
                if (absDt > maxDelta) maxDelta = absDt;
            }
            const double maxStepRad = 0.24; // ~13.7 deg
            double alpha = (maxDelta > maxStepRad) ? (maxStepRad / maxDelta) : 1.0;

            for (int ls = 0; ls < 5; ls++)
            {
                Array.Copy(anglesDeg, trialAnglesDeg, n);
                for (int c = 0; c < k; c++)
                {
                    int idx = activeIndices[c];
                    var node = chain[idx];
                    double nextDeg = anglesDeg[idx] + RhinoMath.ToDegrees(stepRad[c] * alpha);
                    trialAnglesDeg[idx] = Clamp(nextDeg, node.MinAngleDeg, node.MaxAngleDeg);
                }

                Transform trialEndM;
                Point3d trialTcp = EvaluateChainFk(chain, trialAnglesDeg, tcpFrameZeroPose.Origin, parentTransforms, out trialEndM);
                Plane trialFrame = TransformFrame(tcpFrameZeroPose, trialEndM);
                Vector3d trialPosErr = targetFrameWorld.Origin - trialTcp;
                Vector3d trialOriErr = ComputeOrientationErrorAxisAngle(trialFrame, targetFrameWorld);
                double trialCost = ComputePoseCost(trialPosErr, trialOriErr, oriWeight);

                if (trialCost < currentCost - 1e-9)
                {
                    Array.Copy(trialAnglesDeg, anglesDeg, n);
                    outTcp = trialTcp;
                    outEndTransform = trialEndM;
                    outFrame = trialFrame;
                    outPosErr = trialPosErr;
                    outOriErr = trialOriErr;
                    outCost = trialCost;
                    return true;
                }
                alpha *= 0.5;
            }

            outTcp = Point3d.Unset;
            outEndTransform = Transform.Identity;
            outFrame = Plane.Unset;
            outPosErr = Vector3d.Zero;
            outOriErr = Vector3d.Zero;
            outCost = currentCost;
            return false;
        }

        /// <summary>
        /// Computes secondary posture gradient q0Dot (radians) for redundant (7-DOF+) joints:
        /// gently biases joints toward comfortable neutral angles and strongly repels from min/max limits.
        /// </summary>
        private static void ComputeNullSpaceGradient(
            IList<JointNode> chain,
            IList<int> activeIndices,
            double[] anglesDeg,
            double[] q0DotOut,
            double gain)
        {
            for (int c = 0; c < activeIndices.Count; c++)
            {
                int idx = activeIndices[c];
                var node = chain[idx];
                double min = Math.Min(node.MinAngleDeg, node.MaxAngleDeg);
                double max = Math.Max(node.MinAngleDeg, node.MaxAngleDeg);
                double span = Math.Max(max - min, 1.0);
                double cur = anglesDeg[idx];

                // Prefer 0 deg if inside limits, otherwise midpoint of [min, max]
                double restDeg = (min <= 0.0 && max >= 0.0) ? 0.0 : 0.5 * (min + max);

                // Gentle attraction toward neutral pose
                double pullRad = RhinoMath.ToRadians(restDeg - cur) * gain;

                // Joint-limit avoidance repulsion within 12% margin of either limit
                double margin = span * 0.12;
                double distToMin = cur - min;
                double distToMax = max - cur;
                if (distToMin < margin)
                {
                    double t = 1.0 - (Math.Max(distToMin, 0.0) / margin);
                    pullRad += 0.15 * t * t;
                }
                else if (distToMax < margin)
                {
                    double t = 1.0 - (Math.Max(distToMax, 0.0) / margin);
                    pullRad -= 0.15 * t * t;
                }

                q0DotOut[c] = Clamp(pullRad, -0.15, 0.15);
            }
        }

        private static double ComputePoseCost(Vector3d posErr, Vector3d oriErr, double oriWeight)
        {
            double p2 = posErr.SquareLength;
            double o2 = oriErr.SquareLength * oriWeight * oriWeight;
            return Math.Sqrt(p2 + o2);
        }

        /// <summary>
        /// Computes exact 3D axis-angle rotation error vector omega such that exp([omega]x) * R_cur = R_target.
        /// Handles angles up to 180° smoothly.
        /// </summary>
        private static Vector3d ComputeOrientationErrorAxisAngle(Plane currentFrame, Plane targetFrame)
        {
            // Relative rotation R_rel = R_target * R_cur^T
            // Columns of R_cur are (cx, cy, cz); columns of R_target are (tx, ty, tz)
            Vector3d cx = currentFrame.XAxis, cy = currentFrame.YAxis, cz = currentFrame.ZAxis;
            Vector3d tx = targetFrame.XAxis, ty = targetFrame.YAxis, tz = targetFrame.ZAxis;

            // R_rel[i, j] = tx[i]*cx[j] + ty[i]*cy[j] + tz[i]*cz[j]
            double r00 = tx.X * cx.X + ty.X * cy.X + tz.X * cz.X;
            double r11 = tx.Y * cx.Y + ty.Y * cy.Y + tz.Y * cz.Y;
            double r22 = tx.Z * cx.Z + ty.Z * cy.Z + tz.Z * cz.Z;

            double r21 = tx.Z * cx.Y + ty.Z * cy.Y + tz.Z * cz.Y;
            double r12 = tx.Y * cx.Z + ty.Y * cy.Z + tz.Y * cz.Z;
            double r02 = tx.X * cx.Z + ty.X * cy.Z + tz.X * cz.Z;
            double r20 = tx.Z * cx.X + ty.Z * cy.X + tz.Z * cz.X;
            double r10 = tx.Y * cx.X + ty.Y * cy.X + tz.Y * cz.X;
            double r01 = tx.X * cx.Y + ty.X * cy.Y + tz.X * cz.Y;

            // Skew-symmetric part: v = 0.5 * (R - R^T)^vee = sin(theta) * axis
            Vector3d skew = new Vector3d(
                0.5 * (r21 - r12),
                0.5 * (r02 - r20),
                0.5 * (r10 - r01));

            double sinTheta = skew.Length;
            double cosTheta = Clamp(0.5 * (r00 + r11 + r22 - 1.0), -1.0, 1.0);
            double theta = Math.Atan2(sinTheta, cosTheta);

            if (sinTheta > 1e-8)
            {
                return skew * (theta / sinTheta);
            }
            if (theta < 1e-6)
            {
                return Vector3d.Zero;
            }

            // Near 180 deg: extract axis from largest diagonal entry of (R + I)
            Vector3d axis;
            if (r00 >= r11 && r00 >= r22)
            {
                double x = Math.Sqrt(Math.Max(0.0, 0.5 * (r00 + 1.0)));
                axis = new Vector3d(x, (r01 + r10) / (4.0 * Math.Max(x, 1e-9)), (r02 + r20) / (4.0 * Math.Max(x, 1e-9)));
            }
            else if (r11 >= r22)
            {
                double y = Math.Sqrt(Math.Max(0.0, 0.5 * (r11 + 1.0)));
                axis = new Vector3d((r01 + r10) / (4.0 * Math.Max(y, 1e-9)), y, (r12 + r21) / (4.0 * Math.Max(y, 1e-9)));
            }
            else
            {
                double z = Math.Sqrt(Math.Max(0.0, 0.5 * (r22 + 1.0)));
                axis = new Vector3d((r02 + r20) / (4.0 * Math.Max(z, 1e-9)), (r12 + r21) / (4.0 * Math.Max(z, 1e-9)), z);
            }
            if (!axis.Unitize()) axis = Vector3d.ZAxis;
            return axis * theta;
        }

        private static double ComputeOrientationErrorDeg(Plane a, Plane b)
        {
            return RhinoMath.ToDegrees(ComputeOrientationErrorAxisAngle(a, b).Length);
        }

        private static Plane TransformFrame(Plane zeroFrame, Transform xform)
        {
            Point3d origin = xform * zeroFrame.Origin;
            Vector3d xAxis = xform * zeroFrame.XAxis;
            Vector3d yAxis = xform * zeroFrame.YAxis;
            xAxis.Unitize();
            yAxis.Unitize();
            return new Plane(origin, xAxis, yAxis);
        }

        private static Plane TransformPlane(Plane basePlane, Transform xform, Point3d origin)
        {
            Vector3d xAxis = xform * basePlane.XAxis;
            Vector3d yAxis = xform * basePlane.YAxis;
            xAxis.Unitize();
            yAxis.Unitize();
            return new Plane(origin, xAxis, yAxis);
        }

        private static Point3d EvaluateChainFk(
            IList<JointNode> chain,
            double[] anglesDeg,
            Point3d tcpZeroPose,
            Transform[] outParentTransforms,
            out Transform outEndTransform)
        {
            Transform cum = Transform.Identity;
            for (int i = 0; i < chain.Count; i++)
            {
                outParentTransforms[i] = cum;
                var node = chain[i];
                if (!node.IsBase && node.HasValidAxis && Math.Abs(anglesDeg[i]) > 1e-12)
                {
                    double rad = RhinoMath.ToRadians(anglesDeg[i]);
                    Transform localRot = Transform.Rotation(rad, node.ZeroAxisDirection, node.ZeroAxisOrigin);
                    cum = cum * localRot;
                }
            }
            outEndTransform = cum;
            return cum * tcpZeroPose;
        }

        private static double EstimateChainScale(IList<JointNode> chain, Point3d tcpZeroPose)
        {
            double total = 0.0;
            Point3d prev = Point3d.Unset;
            for (int i = 0; i < chain.Count; i++)
            {
                if (!chain[i].HasValidAxis) continue;
                Point3d o = chain[i].ZeroAxisOrigin;
                if (prev.IsValid)
                    total += prev.DistanceTo(o);
                prev = o;
            }
            if (prev.IsValid)
                total += prev.DistanceTo(tcpZeroPose);

            return total > 1e-3 ? total : 100.0;
        }

        private static void BuildJJtPlusDamping(double[,] J, int rows, int cols, double lambdaSq, double[,] A)
        {
            for (int r = 0; r < rows; r++)
            {
                for (int c = r; c < rows; c++)
                {
                    double sum = (r == c) ? lambdaSq : 0.0;
                    for (int j = 0; j < cols; j++)
                        sum += J[r, j] * J[c, j];
                    A[r, c] = sum;
                    A[c, r] = sum;
                }
            }
        }

        private static void MultiplyJv(double[,] J, int rows, int cols, double[] v, double[] result)
        {
            for (int r = 0; r < rows; r++)
            {
                double sum = 0.0;
                for (int j = 0; j < cols; j++)
                    sum += J[r, j] * v[j];
                result[r] = sum;
            }
        }

        /// <summary>
        /// Solves an m x m linear system A * x = b using Gaussian elimination with partial pivoting.
        /// Works for both m=3 (Position IK) and m=6 (6-DOF Pose IK).
        /// </summary>
        private static bool SolveLinearSystem(double[,] A, double[] b, double[] x, int m)
        {
            double[,] aug = new double[m, m + 1];
            for (int r = 0; r < m; r++)
            {
                for (int c = 0; c < m; c++) aug[r, c] = A[r, c];
                aug[r, m] = b[r];
            }

            for (int col = 0; col < m; col++)
            {
                int pivot = col;
                double maxAbs = Math.Abs(aug[col, col]);
                for (int row = col + 1; row < m; row++)
                {
                    double v = Math.Abs(aug[row, col]);
                    if (v > maxAbs) { maxAbs = v; pivot = row; }
                }
                if (maxAbs < 1e-18) return false;

                if (pivot != col)
                {
                    for (int k = col; k <= m; k++)
                    {
                        double tmp = aug[col, k];
                        aug[col, k] = aug[pivot, k];
                        aug[pivot, k] = tmp;
                    }
                }

                double invPivot = 1.0 / aug[col, col];
                for (int row = col + 1; row < m; row++)
                {
                    double factor = aug[row, col] * invPivot;
                    for (int k = col + 1; k <= m; k++)
                        aug[row, k] -= factor * aug[col, k];
                }
            }

            for (int row = m - 1; row >= 0; row--)
            {
                double sum = aug[row, m];
                for (int k = row + 1; k < m; k++)
                    sum -= aug[row, k] * x[k];
                double val = sum / aug[row, row];
                if (double.IsNaN(val) || double.IsInfinity(val)) return false;
                x[row] = val;
            }

            return true;
        }

        private static double Clamp(double val, double min, double max)
        {
            if (min > max) { double t = min; min = max; max = t; }
            if (val < min) return min;
            if (val > max) return max;
            return val;
        }

        #endregion
    }
}
