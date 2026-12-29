using System;
using UnityEngine;

/// <summary>
/// Local six-axis IK. Poses are expressed in Link_0's Unity frame, in metres.
/// Trial poses never touch the scene. Only a converged step is returned to the caller.
/// </summary>
internal sealed class Zu7IkSolver
{
    private const int N = Zu7JointMapping.JointCount;
    private const float RotationWeight = 0.18f; // metres per radian in the least-squares cost
    private const double Damping = 0.004;
    private const float PositionTolerance = 0.00002f;
    private const float RotationTolerance = 0.0001f;
    private const int MaxIterations = 24;

    private struct Link
    {
        public Vector3 parentPoint, childPoint;
        public Quaternion parentFrame, inverseChildFrame;
        public float lower, upper;
    }

    // Local point in Link_6 (metres). Its axes stay parallel to the flange.
    private Vector3 controlOffset;
    private readonly Link[] links = new Link[N];
    private readonly Vector3[] origins = new Vector3[N], axes = new Vector3[N], linear = new Vector3[N];
    private readonly float[] start = new float[N], q = new float[N];
    private readonly double[,] factor = new double[N, N];
    private readonly double[] step = new double[N];

    // Unity's revolute joint rotates around local X of the anchor, not local X of the mesh.
    private Pose Forward()
    {
        Vector3 p = Vector3.zero;
        Quaternion r = Quaternion.identity;
        for (int i = 0; i < N; i++)
        {
            Link link = links[i];
            origins[i] = p + r * link.parentPoint;
            Quaternion frame = r * link.parentFrame;
            axes[i] = frame * Vector3.right;
            r = (frame * Quaternion.AngleAxis(q[i] * Mathf.Rad2Deg, Vector3.right)
                * link.inverseChildFrame).normalized;
            p = origins[i] - r * link.childPoint;
        }
        // Use the same point for every IK iterate and its linear Jacobian.
        return new Pose(p + r * controlOffset, r);
    }

    // Shortest rotation vector, also accurate for sub-degree differences.
    internal static Vector3 RotationError(Quaternion target, Quaternion current)
    {
        Quaternion d = target * Quaternion.Inverse(current);
        Vector3 v = new Vector3(d.x, d.y, d.z);
        if (d.w < 0) v = -v;
        float length = v.magnitude;
        return v * (length < 1e-6f ? 2f : 2f * Mathf.Atan2(length, Mathf.Abs(d.w)) / length);
    }

    // Solve (JᵀJ + λ²I) Δq = Jᵀe by Cholesky factorization. The diagonal term
    // bounds the update near singular configurations. No matrix inverse or per-step allocation.
    private bool ComputeStep(Vector3 tip, Vector3 translation, Vector3 rotation)
    {
        const double weight2 = RotationWeight * RotationWeight;
        for (int i = 0; i < N; i++)
        {
            linear[i] = Vector3.Cross(axes[i], tip - origins[i]);
            double rhs = Vector3.Dot(linear[i], translation) + weight2 * Vector3.Dot(axes[i], rotation);
            for (int j = 0; j <= i; j++)
            {
                double a = Vector3.Dot(linear[i], linear[j]) + weight2 * Vector3.Dot(axes[i], axes[j]);
                for (int k = 0; k < j; k++) a -= factor[i, k] * factor[j, k];
                if (j == i)
                {
                    a += Damping * Damping;
                    if (!(a > 0)) return false;
                    factor[i, i] = Math.Sqrt(a);
                }
                else
                {
                    factor[i, j] = a / factor[j, j];
                    rhs -= factor[i, j] * step[j];
                }
            }
            step[i] = rhs / factor[i, i];
        }
        for (int i = N - 1; i >= 0; i--)
        {
            for (int j = i + 1; j < N; j++) step[i] -= factor[j, i] * step[j];
            step[i] /= factor[i, i];
            if (double.IsNaN(step[i]) || double.IsInfinity(step[i])) return false;
        }
        return true;
    }

    internal enum Result { Solved, RateLimited, NoSolution, Mismatch, WristLimit }

    // A rotation about the flange's own revolute axis has an exact one-joint
    // solution if the controlled point is on that axis. Never use it for an
    // off-axis TCP, a translation, or a tilt.
    private bool IsWristTurn(ArticulationBody wrist, Pose measured, Pose goal,
        Vector3 error, out float degrees)
    {
        Vector3 localAxis = (wrist.anchorRotation * Vector3.right).normalized;
        Vector3 axis = measured.rotation * localAxis;
        float radians = Vector3.Dot(error, axis);
        degrees = radians * Mathf.Rad2Deg;
        return Vector3.Cross(controlOffset - wrist.anchorPosition, localAxis).sqrMagnitude < 1e-12f &&
            (measured.position - goal.position).sqrMagnitude <= PositionTolerance * PositionTolerance &&
            (error - radians * axis).sqrMagnitude <= RotationTolerance * RotationTolerance;
    }

    private static float ToInput(Zu7JointMapping.Joint joint, float modelDegrees)
    {
        float input = modelDegrees - joint.offsetDegrees;
        return joint.reversed ? -input : input;
    }

    internal Pose ReplayPose(Zu7JointMapping.Joint[] joints, Vector3 point, float[] radians)
    {
        if (!LoadState(joints, point, radians)) throw new InvalidOperationException("回放关节或限位不匹配");
        return Forward();
    }

    private bool LoadState(Zu7JointMapping.Joint[] joints, Vector3 localPoint, float[] virtualQ)
    {
        controlOffset = localPoint;
        for (int i = 0; i < N; i++)
        {
            ArticulationBody body = joints[i].body;
            if ((virtualQ == null && body.dofCount != 1) || body.twistLock != ArticulationDofLock.LimitedMotion)
                return false;
            var drive = body.xDrive;
            links[i] = new Link
            {
                parentPoint = body.parentAnchorPosition, childPoint = body.anchorPosition,
                parentFrame = body.parentAnchorRotation.normalized,
                inverseChildFrame = Quaternion.Inverse(body.anchorRotation.normalized),
                lower = drive.lowerLimit * Mathf.Deg2Rad, upper = drive.upperLimit * Mathf.Deg2Rad
            };
            start[i] = q[i] = virtualQ == null ? body.jointPosition[0] : virtualQ[i];
            if (!(q[i] >= links[i].lower - 1e-5f && q[i] <= links[i].upper + 1e-5f))
                return false;
        }

        return true;
    }

    internal Result Solve(Zu7JointMapping.Joint[] joints, Pose measured, Pose goal,
        Vector3 localPoint, float maxDegreesPerTick, float[] inputDegrees, bool lockPosition, bool requireWrist, out bool wristOnly, float[] virtualQ = null)
    {
        wristOnly = false;
        if (!(maxDegreesPerTick > 0) || !(localPoint.sqrMagnitude < float.PositiveInfinity))
            return Result.Mismatch;
        if (!LoadState(joints, localPoint, virtualQ)) return Result.Mismatch;
        Pose pose = Forward();
        if (Vector3.Distance(pose.position, measured.position) > 0.0003f ||
            RotationError(pose.rotation, measured.rotation).magnitude > 0.001f)
            return Result.Mismatch;

        Vector3 error = RotationError(goal.rotation, measured.rotation);
        var wrist = joints[N - 1];
        if (IsWristTurn(wrist.body, measured, goal, error, out float delta))
        {
            wristOnly = true;
            float now = start[N - 1] * Mathf.Rad2Deg;
            float next = now + Mathf.Clamp(delta, -maxDegreesPerTick, maxDegreesPerTick);
            float allowed = wrist.Limit(next);
            inputDegrees[N - 1] = ToInput(wrist, allowed);
            if (allowed != next) return Result.WristLimit;
            return Mathf.Abs(delta) > maxDegreesPerTick ? Result.RateLimited : Result.Solved;
        }
        // A wrist-only request must never fall back to a coordinated motion.
        if (requireWrist) return Result.Mismatch;

        float tolerance = lockPosition ? 0.000002f : PositionTolerance;
        // A re-grip can put the absolute goal far from the control point. Solve the next
        // Cartesian step from feedback without clipping or rebasing the final goal.
        float turn = error.magnitude;
        // Also subdivide tool translations in Cartesian space. Joint interpolation
        // would bow a straight tip path when the wrist changes configuration.
        bool cartesian = lockPosition || turn > RotationTolerance || controlOffset.sqrMagnitude > 0f;
        float fraction = turn * Mathf.Rad2Deg > maxDegreesPerTick
            ? maxDegreesPerTick / (turn * Mathf.Rad2Deg) : 1f;
        float largest;
        for (int retry = 0; ; retry++)
        {
            // Keep the original centre in pure rotation mode to avoid cumulative drift.
            Pose waypoint = fraction >= 1f ? goal : new Pose(
                lockPosition ? goal.position : Vector3.Lerp(measured.position, goal.position, fraction),
                Quaternion.Slerp(measured.rotation, goal.rotation, fraction));
            if (!Converge(pose, waypoint, tolerance)) return Result.NoSolution;
            largest = LargestChange();
            if (!cartesian || largest <= maxDegreesPerTick) break;
            if (retry >= 4) return Result.NoSolution;
            fraction *= 0.9f * maxDegreesPerTick / largest;
            Array.Copy(start, q, N);
            pose = Forward();
        }
        bool limited = fraction < 1f || largest > maxDegreesPerTick;
        float ratio = largest > maxDegreesPerTick ? maxDegreesPerTick / largest : 1f;
        for (int i = 0; i < N; i++)
        {
            float angle = Mathf.Lerp(start[i], q[i], ratio) * Mathf.Rad2Deg;
            inputDegrees[i] = ToInput(joints[i], angle);
        }
        return limited ? Result.RateLimited : Result.Solved;
    }

    private bool Converge(Pose pose, Pose goal, float positionTolerance)
    {
        for (int iteration = 0; iteration <= MaxIterations; iteration++)
        {
            Vector3 dp = goal.position - pose.position;
            Vector3 dr = RotationError(goal.rotation, pose.rotation);
            if (dp.magnitude <= positionTolerance && dr.magnitude <= RotationTolerance)
                return true;
            if (iteration == MaxIterations || !ComputeStep(pose.position, dp, dr)) break;

            double largest = 0;
            for (int i = 0; i < N; i++) largest = Math.Max(largest, Math.Abs(step[i]));
            double scale = largest > 0.1 ? 0.1 / largest : 1;
            for (int i = 0; i < N; i++)
                q[i] = Mathf.Clamp(q[i] + (float)(scale * step[i]), links[i].lower, links[i].upper);
            pose = Forward();
        }
        return false;
    }

    private float LargestChange()
    {
        float largest = 0;
        for (int i = 0; i < N; i++)
            largest = Mathf.Max(largest, Mathf.Abs(q[i] - start[i]) * Mathf.Rad2Deg);
        return largest;
    }
}
