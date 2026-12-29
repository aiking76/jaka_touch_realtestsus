using UnityEngine;

/// <summary>One calibrated Touch-to-flange orientation mapping per local IK session.</summary>
[DisallowMultipleComponent, RequireComponent(typeof(Zu7TouchPreview))]
public sealed class Zu7TouchRotation : MonoBehaviour
{
    private enum Mode { Translation = 1, Roll, Pitch, Yaw, Rotation, Combined, Wrist }
    private static readonly string[] Names =
        { "", "平移 · 观察手柄", "滚转 X", "俯仰 Y", "偏航 Z", "三轴旋转", "六自由度", "J6 自旋" };
    [Header("姿态固定映射 1:1 · 仅仿真")]
    [SerializeField] private bool reverseRoll;
    [SerializeField] private bool reversePitch;
    [SerializeField] private bool reverseYaw;

    private Zu7TouchPreview preview;
    private Mode mode = Mode.Combined;
    private bool reading, changed, aligned;
    private Quaternion hand, neutral, flangeAtAlignment, mapped;
    private Quaternion penToFlange, absoluteAtAlignment;
    internal bool AbsoluteMode => mode == Mode.Combined || mode == Mode.Rotation;
    private Vector3 wristAxis;

    internal bool Ready => isActiveAndEnabled && reading && aligned && !changed;
    internal bool Translate => mode == Mode.Translation || mode == Mode.Combined;
    internal bool Rotate => mode != Mode.Translation;
    internal bool WristOnly => mode == Mode.Wrist;
    internal string ModeName => $"{(int)mode} {Names[(int)mode]}";
    internal Vector3 HandRpy => Rpy(hand);
    internal string Hint => WristOnly ? "仅 J6 自旋 · J1～J5 保持原角度"
        : mode == Mode.Translation ? "平移 · 朝向锁定"
        : mode == Mode.Combined ? "位置和朝向联动 · 松开停止" : $"旋转 · {preview.PointName}位置锁定";

    private void OnEnable()
    {
        preview = GetComponent<Zu7TouchPreview>();
        mode = Mode.Combined;
        aligned = false;
        changed = true;
    }

    private void OnDisable() => ResetReading();
    private void OnValidate() => changed = true;

    // Losing a sample or reconnecting must not silently change the calibration.
    internal void ResetReading() => reading = false;

    // The caller drops the old goal on any change, including a change while the clutch is down.
    internal bool PollMode()
    {
        if (!isActiveAndEnabled) return false;
        if (Input.GetKeyDown(KeyCode.C)) return RequestAlignment();
        for (int i = 1; i <= (int)Mode.Wrist; i++)
            if (Input.GetKeyDown((KeyCode)((int)KeyCode.Alpha0 + i)) ||
                Input.GetKeyDown((KeyCode)((int)KeyCode.Keypad0 + i)))
                return SelectMode((Mode)i);
        if (changed) return SelectMode(mode);
        return false;
    }

    private bool RequestAlignment()
    {
        aligned = false;
        return SelectMode(mode);
    }

    private bool SelectMode(Mode next)
    {
        mode = next;
        changed = false;
        ResetReading();
        return true;
    }

    // A quaternion's vector part is an axial vector. The determinant corrects for a
    // handedness change under the same signed axis permutation used for translation.
    private Vector3 MapAxis(Vector3 axis)
    {
        Vector3 x = preview.MapVector(Vector3.right);
        Vector3 y = preview.MapVector(Vector3.up);
        Vector3 z = preview.MapVector(Vector3.forward);
        float parity = Vector3.Dot(x, Vector3.Cross(y, z));
        Vector3 v = parity * preview.MapVector(axis);
        if (reverseRoll) v.x = -v.x;
        if (reversePitch) v.y = -v.y;
        if (reverseYaw) v.z = -v.z;
        return new Vector3(v.y, -v.z, -v.x);
    }

    private Quaternion MapOrientation() => MapOrientation(hand);

    // Relative base-frame rotation for the active tool TCP, independent
    // of the preview's absolute flange alignment and diagnostic modes.
    internal Quaternion FollowDelta(Quaternion start, Quaternion current)
    {
        Quaternion delta = current * Quaternion.Inverse(start);
        Vector3 v = MapAxis(new Vector3(delta.x, delta.y, delta.z));
        return RobotTurn(new Quaternion(v.x, v.y, v.z, delta.w)).normalized;
    }

    internal Quaternion MapOrientation(Quaternion hand)
    {
        if (mode != Mode.Wrist)
        {
            // Transport the aligned pose in base space. Keys 2-4 keep their diagnostic reference.
            Quaternion start = AbsoluteMode ? absoluteAtAlignment : flangeAtAlignment;
            Quaternion delta = hand * Quaternion.Inverse(neutral);
            Vector3 v = MapAxis(new Vector3(delta.x, delta.y, delta.z));
            return (new Quaternion(v.x, v.y, v.z, delta.w) * start).normalized;
        }
        // A pen-local twist H -> H * Rz(a) must produce F -> F * Rj6(a),
        // even after a swing. Use the same calibrated frame for the entire session.
        Quaternion local = Quaternion.Inverse(neutral) * hand;
        return (flangeAtAlignment * penToFlange * local * Quaternion.Inverse(penToFlange)).normalized;
    }

    internal string Observe(Quaternion? value)
    {
        Quaternion sample = value.GetValueOrDefault();
        float norm2 = Quaternion.Dot(sample, sample);
        if (!isActiveAndEnabled || !(norm2 > 1e-8f) || float.IsInfinity(norm2))
        {
            ResetReading();
            return "等待有效的手柄姿态";
        }
        hand = sample.normalized;
        reading = true;
        if (aligned) mapped = MapOrientation();
        return null;
    }

    // Pair only with a stable, released sample. Clutch edges never redefine the pair.
    internal void AlignIfNeeded(Quaternion flangeInBase)
    {
        if (aligned || !reading) return;
        if (!preview.Flange || !preview.Flange.TryGetComponent(out ArticulationBody wrist)) return;
        neutral = hand;
        mapped = flangeAtAlignment = flangeInBase.normalized;
        // The revolute axis is anchor X expressed in Link_6, not base Z.
        wristAxis = (wrist.anchorRotation * Vector3.right).normalized;
        Quaternion toLocal = Quaternion.Inverse(flangeAtAlignment);
        Vector3 forward = toLocal * MapAxis(neutral * Vector3.forward);
        Vector3 up = toLocal * MapAxis(neutral * Vector3.up);
        // Make the smallest correction to the existing swing directions. At an
        // antiparallel start, use the pen's up vector to resolve the ambiguity.
        Quaternion correction = Vector3.Dot(forward, wristAxis) < -0.999999f
            ? Quaternion.AngleAxis(180f, up) : Quaternion.FromToRotation(forward, wristAxis);
        penToFlange = Quaternion.LookRotation(wristAxis, correction * up);
        // The pen +Z points toward the grip, parallel to J6 (-tool Y).
        // Swing the flange onto the mapped pen axis without adding a twist.
        // The old inverse swing is retained only for isolated J6 diagnostics.
        absoluteAtAlignment = (flangeAtAlignment * Quaternion.Inverse(correction)).normalized;
        aligned = true;
        mapped = MapOrientation();
    }

    // Robot vector coordinates (X,Y,Z) become (-Y,Z,X) in Unity, with opposite parity.
    private static Quaternion UnityTurn(Quaternion r) => new Quaternion(r.y, -r.z, -r.x, r.w);

    // Inverse of UnityTurn for a flange or target pose already expressed in Link_0.
    private static Quaternion RobotTurn(Quaternion u) => new Quaternion(-u.z, u.x, -u.y, u.w);
    internal static Vector3 BaseRpy(Quaternion u) => Rpy(RobotTurn(u).normalized);

    internal bool TryCommand(Quaternion heldPose, out Quaternion target)
    {
        target = heldPose;
        if (!Ready) return false;
        if (!Rotate) return true;
        if (mode == Mode.Rotation || mode == Mode.Combined)
        {
            target = mapped;
            return true;
        }
        if (WristOnly)
        {
            // Project onto the *local* J6 axis. A tilted hand can still turn the
            // wrist, but cannot issue a position or a swing command in this mode.
            Quaternion d = Quaternion.Inverse(heldPose) * mapped;
            float s = Vector3.Dot(new Vector3(d.x, d.y, d.z), wristAxis);
            if (s*s + d.w*d.w < 1e-8f) return false;
            Vector3 spin = s * wristAxis;
            target = (heldPose * new Quaternion(spin.x, spin.y, spin.z, d.w).normalized).normalized;
            return true;
        }
        // Single-axis inspection: project the absolute goal onto the selected base axis.
        Quaternion r = RobotTurn(mapped * Quaternion.Inverse(heldPose));
        var twist = new Quaternion(0, 0, 0, r.w);
        int axis = (int)mode - (int)Mode.Roll;
        twist[axis] = r[axis];
        if (Quaternion.Dot(twist, twist) > 1e-12f)
            target = (UnityTurn(twist.normalized) * heldPose).normalized;
        return true;
    }

    // Z-Y-X roll/pitch/yaw for display only. IK always receives the quaternion.
    private static Vector3 Rpy(Quaternion q)
    {
        float sinPitch = 2f * (q.w * q.y - q.z * q.x);
        if (Mathf.Abs(sinPitch) > 0.999999f)
            return new Vector3(0f, Mathf.Sign(sinPitch) * 90f,
                Mathf.DeltaAngle(0f, 2f * Mathf.Atan2(q.z, q.w) * Mathf.Rad2Deg));
        return Mathf.Rad2Deg * new Vector3(
            Mathf.Atan2(2f * (q.w*q.x + q.y*q.z), 1f - 2f * (q.x*q.x + q.y*q.y)),
            Mathf.Asin(sinPitch),
            Mathf.Atan2(2f * (q.w*q.z + q.x*q.y), 1f - 2f * (q.y*q.y + q.z*q.z)));
    }

    private static readonly Color[] Colors =
    {
        new Color(1f, .38f, .35f), new Color(.38f, 1f, .52f), new Color(.40f, .75f, 1f)
    };

    private static void DrawAxes(Vector2 center, Quaternion toCamera, float radius)
    {
        Matrix4x4 saved = GUI.matrix;
        Color tint = GUI.color;
        for (int i = 0; i < 3; i++)
        {
            Vector3 axis = i == 0 ? Vector3.forward : i == 1 ? Vector3.left : Vector3.up;
            Vector3 v = toCamera * axis;
            Vector2 d = radius * new Vector2(v.x, -v.y);
            GUI.color = Colors[i];
            GUIUtility.RotateAroundPivot(Mathf.Atan2(d.y, d.x) * Mathf.Rad2Deg, center);
            GUI.DrawTexture(new Rect(center.x, center.y - 1.5f, d.magnitude, 3f), Texture2D.whiteTexture);
            GUI.matrix = saved;
            Vector2 end = center + d;
            GUI.DrawTexture(new Rect(end.x-2, end.y-2, 5, 5), Texture2D.whiteTexture);
            Vector2 label = end + d.normalized * 10;
            GUI.Label(new Rect(label.x-6, label.y-10, 18, 22), i == 0 ? "X" : i == 1 ? "Y" : "Z");
        }
        GUI.color = tint;
    }

    private void OnGUI()
    {
        if (Event.current.type != EventType.Repaint || !preview || preview.Isolated || !preview.RobotBase || !preview.Flange) return;
        Camera cam = Camera.main;
        float left = Mathf.Max(8, Screen.width - 345);
        float top = left < 420 ? 110 : 8;
        GUI.Box(new Rect(left, top, 337, 152), "");
        GUI.Label(new Rect(left+10, top+4, 324, 22),
            $"{ModeName}    {(AbsoluteMode ? "绝对姿态" : "固定映射")} 1:1    " + (aligned ? "已对齐" : "等待松开对齐"));
        GUI.Label(new Rect(left+10, top+26, 80, 22), "基座轴");
        GUI.Label(new Rect(left+92, top+26, 78, 22), "手柄映射°");
        GUI.Label(new Rect(left+169, top+26, 70, 22), "目标°");
        Vector3 mappedRpy = Ready ? BaseRpy(mapped) : Vector3.zero;
        Vector3? wanted = preview.TargetRpy;
        Color saved = GUI.contentColor;
        for (int i = 0; i < 3; i++)
        {
            float y = top + 46 + i * 19;
            GUI.contentColor = Colors[i];
            GUI.Label(new Rect(left+10, y, 83, 22), i == 0 ? "X  Roll" : i == 1 ? "Y  Pitch" : "Z  Yaw");
            GUI.Label(new Rect(left+92, y, 70, 22), Ready ? mappedRpy[i].ToString("F1") : "—");
            GUI.Label(new Rect(left+169, y, 70, 22), wanted.HasValue ? wanted.Value[i].ToString("F1") : "—");
        }
        GUI.contentColor = saved;
        GUI.Label(new Rect(left+10, top+106, 325, 22), "1 平移   2/3/4 基座轴   5 旋转   6 联动   7 仅 J6");
        GUI.Label(new Rect(left+10, top+126, 325, 22), "松开按 C 对齐 · 5/6 定点调整刀轴");
        if (!cam) return;
        Quaternion view = Quaternion.Inverse(cam.transform.rotation);
        if (Ready)
            DrawAxes(new Vector2(left+274, top+65), view * preview.RobotBase.rotation * mapped, 34);
        if (!preview.HasReference || !preview.ShowTipAxes) return;
        Vector3 p = cam.WorldToScreenPoint(preview.ControlWorld);
        if (p.z > 0) DrawAxes(new Vector2(p.x, Screen.height-p.y), view * preview.Flange.rotation, 46);
    }
}
