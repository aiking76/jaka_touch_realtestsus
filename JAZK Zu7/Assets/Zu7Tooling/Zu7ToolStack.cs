using UnityEngine;
#if UNITY_EDITOR
using UnityEditor;
#endif

/// <summary>
/// Visual stack only. All offsets start at the Link_6 mounting face. The imported
/// robot's flange +Z is local Unity +Y. No joint, device, network or IK commands.
/// </summary>
[ExecuteAlways, DisallowMultipleComponent]
public sealed class Zu7ToolStack : MonoBehaviour
{
    public enum HeightGroup
    {
        [InspectorName("待确认  ·  暂按 31.5 mm")] Unconfirmed,
        [InspectorName("KWR75A / B  ·  31.5 mm")] AB,
        [InspectorName("KWR75C / D  ·  33.5 mm")] CD,
        [InspectorName("实测传感器总高")] Measured
    }
    public HeightGroup group;
    [Min(8)] public float measuredHeightMm = 31.5f;
    [Min(0)] public float rearPlateMm = 8.5f;
    [Min(0)] public float frontPlateMm;
    public float clockingDeg;
    public bool showCable = true;
    public bool showMock;
    [Min(1)] public float holderMm = 13f;
    [Min(1)] public float probeMm = 98f;
    public Vector2 offsetXYmm;

    [HideInInspector] public Transform rearPlate, sensor, body, boss, cable, outputFace;
    [HideInInspector] public Transform frontPlate, mountFace, mock, holder, probe, tip;

    public float HeightMm => group == HeightGroup.Measured ? Mathf.Max(8f, measuredHeightMm)
        : group == HeightGroup.CD ? 33.5f : 31.5f;
    public float MountMm => Mathf.Max(0f, rearPlateMm) + HeightMm + Mathf.Max(0f, frontPlateMm);
    public float PreviewZmm => MountMm + Mathf.Max(1f, holderMm) + Mathf.Max(1f, probeMm);
    // The offline solver reads only the axial distance to the mounted blade marker.
    public Transform MountedKnife => mountFace ? mountFace.Find("Scalpel_137_7") : null;
    public Transform KnifePoint => MountedKnife ? MountedKnife.Find("Scalpel11Reference/BladeEdgeTip") : null;
    public Vector3 KnifeLocalMm => KnifePoint ? mountFace.InverseTransformPoint(KnifePoint.position) * 1000f : Vector3.zero;
    public float KnifeEccentricityMm => new Vector2(KnifeLocalMm.x, KnifeLocalMm.z).magnitude;
    public float KnifeReachMm => KnifeLocalMm.y;
    private bool pending;

    private void OnEnable() => Refresh();
    private void OnValidate() => pending = true;
    private void Update() { if (pending) Refresh(); }
    private static Vector3 Z(float mm) => Vector3.up * (mm * .001f);
    private static void Length(Transform part, float length, float nominal)
    {
        bool visible = length > 0f;
        if (part.gameObject.activeSelf != visible) part.gameObject.SetActive(visible);
        if (visible) part.localScale = new Vector3(1f, length / nominal, 1f);
    }

    public void Refresh()
    {
        pending = false;
        if (!rearPlate || !sensor || !body || !boss || !cable || !outputFace ||
            !frontPlate || !mountFace || !mock || !holder || !probe || !tip) return;

        Length(rearPlate, rearPlateMm, 8.5f);
        sensor.localPosition = Z(Mathf.Max(0f, rearPlateMm));
        sensor.localRotation = Quaternion.AngleAxis(-clockingDeg, Vector3.up);
        // The 7 mm raised face is included in the overall dimension. Only the
        // shell absorbs the difference between variants in this visual model.
        Length(body, HeightMm - 7f, 24.5f);
        cable.gameObject.SetActive(showCable);
        boss.localPosition = Z(HeightMm - 7f);
        outputFace.localPosition = Z(HeightMm);
        frontPlate.localPosition = Z(Mathf.Max(0f,rearPlateMm) + HeightMm);
        Length(frontPlate, frontPlateMm, 7f);
        mountFace.localPosition = Z(MountMm);
        if (mock.gameObject.activeSelf != showMock) mock.gameObject.SetActive(showMock);
        var knife = MountedKnife;
        if (knife && knife.gameObject.activeSelf == showMock) knife.gameObject.SetActive(!showMock);
        float seat = Mathf.Max(1f, holderMm);
        float stick = Mathf.Max(1f, probeMm);
        Length(holder, seat, 13f);
        Length(probe, stick, 98f);
        probe.localPosition = new Vector3(-offsetXYmm.y, seat, offsetXYmm.x) * .001f;
        tip.localPosition = probe.localPosition + Z(stick);
    }

#if UNITY_EDITOR
    private void OnDrawGizmosSelected()
    {
        if (!outputFace || !mountFace || !tip) return;
        Gizmos.color = new Color(.14f,.91f,.94f);
        Gizmos.DrawLine(transform.position,mountFace.position);
        Gizmos.DrawWireSphere(outputFace.position,.002f);
        if (!showMock)
        {
            var point = KnifePoint;
            if (point)
            {
                Gizmos.color = new Color(.10f,.82f,.74f);
                Vector3 axisEnd = mountFace.TransformPoint(Z(KnifeReachMm));
                Gizmos.DrawLine(mountFace.position,axisEnd);
                Gizmos.color = new Color(1f,.70f,.22f);
                Gizmos.DrawLine(axisEnd,point.position);
                Gizmos.DrawWireSphere(point.position,.00125f);
            }
            return;
        }
        Gizmos.color = new Color(1f,.64f,.18f);
        Gizmos.DrawLine(mountFace.position,tip.position);
        Gizmos.DrawWireSphere(tip.position,.002f);
    }
#endif
}

#if UNITY_EDITOR
[CustomEditor(typeof(Zu7ToolStack))]
internal sealed class Zu7ToolStackEditor : Editor
{
    public override void OnInspectorGUI()
    {
        var stack = (Zu7ToolStack)target;
        serializedObject.Update();
        void Field(string key, string label) =>
            EditorGUILayout.PropertyField(serializedObject.FindProperty(key), new GUIContent(label));
        EditorGUILayout.LabelField("KWR75  ·  法兰装配", EditorStyles.boldLabel);
        Field("group", "高度规格");
        var selection = (Zu7ToolStack.HeightGroup)serializedObject.FindProperty("group").enumValueIndex;
        if (selection == Zu7ToolStack.HeightGroup.Measured) Field("measuredHeightMm","实测总高 mm");
        if (selection == Zu7ToolStack.HeightGroup.Unconfirmed)
            EditorGUILayout.HelpBox("后缀待确认。当前用 31.5 mm 预览，A/B 与 C/D 相差 2 mm。", MessageType.Warning);
        Field("rearPlateMm", "连接件有效厚度 mm");
        Field("frontPlateMm", "工具侧垫板 mm");
        Field("clockingDeg", "传感器安装方位 °");
        Field("showCable", "显示出线示意");
        EditorGUILayout.HelpBox("传感器总高含凸台。连接件暂按总长约 40 减 31.5 得 8.5 mm，包含安装间隙。换规格后请核对总长。", MessageType.Info);
        EditorGUILayout.Space(4);
        Field("showMock", stack.MountedKnife ? "切换为旧探针预览" : "预览模拟刀具");
        if (serializedObject.FindProperty("showMock").boolValue)
        {
            Field("holderMm", "刀座厚度 mm");
            Field("probeMm", "刀座外露段 mm");
            Field("offsetXYmm", "刀尖偏心 XY mm");
        }
        if (serializedObject.ApplyModifiedProperties()) stack.Refresh();
        EditorGUILayout.Space(4);
        EditorGUILayout.LabelField("传感器总高", $"{stack.HeightMm:F2} mm");
        EditorGUILayout.LabelField("法兰至刀座安装面", $"{stack.MountMm:F2} mm");
        if (stack.showMock) EditorGUILayout.LabelField("刀尖预览 Z", $"{stack.PreviewZmm:F2} mm");
        if (!stack.showMock && stack.KnifePoint)
        {
            EditorGUILayout.LabelField("贴合面至刀尖（轴向）", $"{stack.KnifeReachMm:F2} mm");
            EditorGUILayout.LabelField("法兰至刀尖（轴向估计）", $"{stack.MountMm + stack.KnifeReachMm:F2} mm");
            EditorGUILayout.LabelField("模型刀尖侧偏", $"{stack.KnifeEccentricityMm:F3} mm");
            EditorGUILayout.HelpBox("3 号柄与 11 号刀片。137.7 mm 已含圆盘。离线跟随取刀尖在刀柄轴线上的投影，暂不补偿侧偏。未做实机 TCP 标定。", MessageType.Info);
        }
        else EditorGUILayout.HelpBox("旧探针仅供预览。刀尖跟随需要装入手术刀并关闭旧探针。", MessageType.Info);
    }
}
#endif
