using UnityEngine;

/// <summary>Runs before Zu7JointMapping.FixedUpdate. Only drives the local visual model.</summary>
[DefaultExecutionOrder(-100), DisallowMultipleComponent]
[RequireComponent(typeof(Zu7TouchPreview), typeof(Zu7JointMapping))]
public sealed class Zu7TouchIK : MonoBehaviour
{
    internal const float MaxPreviewSpeed = 150f;
    internal float StepSpeed => Mathf.Clamp(jointSpeedDegrees, 5f, MaxPreviewSpeed);
    [Tooltip("仿真中每个关节的最大角速度（度/秒）")]
    [SerializeField, Range(5f, MaxPreviewSpeed)] private float jointSpeedDegrees = MaxPreviewSpeed;

    private Zu7TouchPreview preview;
    private Zu7JointMapping mapping;
    private readonly Zu7IkSolver solver = new Zu7IkSolver();
    private readonly float[] angles = new float[Zu7JointMapping.JointCount];
    private string status;
    private bool warning;

    private void OnEnable()
    {
        mapping = GetComponent<Zu7JointMapping>();
        preview = GetComponent<Zu7TouchPreview>();
        SetStatus("等待 Touch");
    }

    private void SetStatus(string message, bool warn = false)
    {
        status = message;
        warning = warn;
    }

    private bool ValidChain()
    {
        if (!mapping || !mapping.isActiveAndEnabled || !preview || !preview.RobotBase ||
            !preview.Flange || mapping.joints == null || mapping.joints.Length != angles.Length)
            return false;
        Transform parent = preview.RobotBase;
        foreach (var joint in mapping.joints)
        {
            if (!joint.body || joint.body.transform.parent != parent ||
                joint.body.jointType != ArticulationJointType.RevoluteJoint ||
                float.IsNaN(joint.offsetDegrees) || float.IsInfinity(joint.offsetDegrees))
                return false;
            parent = joint.body.transform;
        }
        return parent == preview.Flange;
    }

    private void FixedUpdate()
    {
        if (TryGetComponent<Zu7PoseReceiver>(out _))
        {
            SetStatus("检测到 UDP 接收组件，IK 已停用", true);
            return;
        }
        if (!ValidChain())
        {
            SetStatus("请检查 Link_0 至 Link_6 的关节绑定", true);
            return;
        }
        if (preview.TracksTip && !preview.HasReference)
        {
            SetStatus("未找到刀尖，检查夹具及旧探针开关", true);
            return;
        }
        if (!preview.TryGetIkGoal(out Pose goal))
        {
            SetStatus("保持当前姿态");
            return;
        }

        Pose measured = preview.MeasureControlPose();
        if (Vector3.Distance(goal.position, measured.position) < 0.00002f &&
            Zu7IkSolver.RotationError(goal.rotation, measured.rotation).magnitude < 0.0001f)
        {
            SetStatus("已到达");
            return;
        }
        float maxStep = StepSpeed * Time.fixedDeltaTime;
        var result = solver.Solve(mapping.joints, measured, goal, preview.ControlOffset, maxStep, angles,
            preview.LockPosition, preview.WristOnly, out bool wristOnly);
        if (wristOnly)
        {
            mapping.SetWristAngle(angles[angles.Length - 1]);
            if (result == Zu7IkSolver.Result.WristLimit)
                SetStatus("J6 已到行程边界，请回转笔杆", true);
            else
                SetStatus(result == Zu7IkSolver.Result.RateLimited ? "仅 J6 · 限速自旋" : "仅 J6 · 自旋");
            return;
        }
        switch (result)
        {
            case Zu7IkSolver.Result.NoSolution:
                SetStatus("未找到邻近解，保持姿态，请往回移动", true);
                return;
            case Zu7IkSolver.Result.Mismatch:
                SetStatus("关节限位或坐标不一致，保持姿态", true);
                return;
            default:
                // This setter only queues degrees for the local Unity ArticulationBodies.
                mapping.SetStreamAngles(angles);
                SetStatus(result == Zu7IkSolver.Result.RateLimited ? "限速跟随" : "跟随中");
                break;
        }
    }

    private float Degrees(int i) => mapping.joints[i].body.jointPosition[0] * Mathf.Rad2Deg;

    private void OnGUI()
    {
        if (preview && preview.Isolated) return;
        if (Event.current.type != EventType.Repaint) return;
        float width = Mathf.Min(410, Screen.width - 16);
        GUI.Box(new Rect(8, 8, width, 96), "");
        Color old = GUI.contentColor;
        GUI.contentColor = warning ? new Color(1f, 0.65f, 0.2f) : new Color(0.48f, 1f, 0.84f);
        string frame = preview && preview.TracksTip
            ? (preview.HasReference ? $"轴上刀尖 {1000f * preview.ControlOffset.y:F1} mm" : "等待刀具")
            : "法兰";
        GUI.Label(new Rect(18, 12, width - 18, 22), $"离线 IK · {frame}  |  {status}");
        GUI.contentColor = old;
        if (!ValidChain()) return;
        string error = preview.MotionHint;
        if (preview.TryGetIkGoal(out Pose goal))
        {
            Pose actual = preview.MeasureControlPose();
            float distance = 1000f * Vector3.Distance(goal.position, actual.position);
            float angle = Mathf.Rad2Deg * Zu7IkSolver.RotationError(goal.rotation, actual.rotation).magnitude;
            error = $"{preview.PointName}误差  {distance:F3} mm       朝向误差  {angle:F3}°";
        }
        GUI.Label(new Rect(18, 34, width - 18, 22), error);
        for (int i = 0; i < angles.Length; i++)
        {
            if (mapping.joints[i].body.dofCount != 1) continue;
            float column = (width - 16) / 3f;
            GUI.Label(new Rect(18 + i % 3 * column, 56 + i / 3 * 21, column, 22), $"J{i + 1}   {Degrees(i):F2}°");
        }
    }
}
