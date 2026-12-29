using UnityEngine;
#if UNITY_EDITOR
using UnityEditor;
#endif

/// <summary>Maps manual or streamed angles onto the imported Zu7's six revolute links.</summary>
[DisallowMultipleComponent]
public sealed class Zu7JointMapping : MonoBehaviour
{
    internal const int JointCount = 6;

    [System.Serializable]
    internal struct Joint
    {
        public ArticulationBody body;
        public float inputDegrees;
        public bool reversed;
        public float offsetDegrees;

        public float MappedDegrees => offsetDegrees + (reversed ? -inputDegrees : inputDegrees);

        public float Limit(float degrees)
        {
            if (body.twistLock != ArticulationDofLock.LimitedMotion)
                return degrees;

            ArticulationDrive drive = body.xDrive;
            return Mathf.Clamp(degrees, drive.lowerLimit, drive.upperLimit);
        }
    }

    [SerializeField] internal Joint[] joints = new Joint[JointCount];
    // A wrist-only update leaves the other five articulation states untouched.
    private int firstChanged = JointCount;

    // Unity calls Reset when adding this component to the robot root.
    private void Reset()
    {
        joints = new Joint[JointCount];
        Transform link = transform.Find("world/Link_0");
        for (int i = 0; i < JointCount && link != null; i++)
        {
            link = link.Find($"Link_{i + 1}");
            if (link != null)
                joints[i].body = link.GetComponent<ArticulationBody>();
        }
    }

    private void OnEnable() => firstChanged = 0;
    private void OnValidate() => firstChanged = 0;

    internal void DiscardPendingPose() => firstChanged = JointCount;

    internal void SetStreamAngles(float[] degrees)
    {
        for (int i = 0; i < JointCount; i++)
            joints[i].inputDegrees = degrees[i];
        firstChanged = 0;
    }

    internal void SetWristAngle(float degrees)
    {
        joints[JointCount - 1].inputDegrees = degrees;
        firstChanged = Mathf.Min(firstChanged, JointCount - 1);
    }

    internal string ValidationError()
    {
        if (joints == null || joints.Length != JointCount)
            return "需要六个关节。请在 jaka_zu7 根对象上重置此组件。";

        for (int i = 0; i < JointCount; i++)
        {
            Joint joint = joints[i];
            ArticulationBody body = joint.body;
            if (body == null || body.jointType != ArticulationJointType.RevoluteJoint ||
                !body.transform.IsChildOf(transform) || body.name != $"Link_{i + 1}")
                return $"J{i + 1} 应绑定到这台机械臂的 Link_{i + 1} 旋转关节。";

            if (float.IsNaN(joint.MappedDegrees) || float.IsInfinity(joint.MappedDegrees))
                return $"J{i + 1} 的输入角和零位偏移需要是有效的有限数值。";
        }
        return null;
    }

    private void FixedUpdate()
    {
        if (firstChanged >= JointCount)
            return;

        int first = firstChanged;
        firstChanged = JointCount;
        string error = ValidationError();
        if (error != null)
        {
            Debug.LogError(error, this);
            return;
        }

        // This visual-only URDF has zero drive stiffness. Set the actual pose
        // in radians and keep the Inspector drive target in degrees.
        for (int i = first; i < JointCount; i++)
        {
            Joint joint = joints[i];
            ArticulationBody body = joint.body;
            float degrees = joint.Limit(joint.MappedDegrees);
            ArticulationDrive drive = body.xDrive;
            drive.target = degrees;
            body.xDrive = drive;
            body.jointVelocity = new ArticulationReducedSpace(0f);
            body.jointPosition = new ArticulationReducedSpace(degrees * Mathf.Deg2Rad);
            body.WakeUp();
        }
    }
}

#if UNITY_EDITOR
[CustomEditor(typeof(Zu7JointMapping))]
internal sealed class Zu7JointMappingEditor : Editor
{
    private bool showBindings;

    public override bool RequiresConstantRepaint() => Application.isPlaying;

    public override void OnInspectorGUI()
    {
        serializedObject.Update();
        SerializedProperty joints = serializedObject.FindProperty("joints");
        if (joints.arraySize != Zu7JointMapping.JointCount)
        {
            EditorGUILayout.HelpBox("关节数量有误，请在组件菜单中选择 Reset。", MessageType.Error);
            return;
        }

        var mapping = (Zu7JointMapping)target;
        var receiver = mapping.GetComponent<Zu7PoseReceiver>();
        bool listening = Application.isPlaying && receiver != null && receiver.isActiveAndEnabled;
        bool streaming = listening && receiver.HasSample;
        if (listening)
            EditorGUILayout.HelpBox(receiver.Status, receiver.Stale ? MessageType.Warning : MessageType.Info);
        else
            EditorGUILayout.HelpBox(Application.isPlaying
                ? "手动预览中。退出 Play 后，本次修改会还原。"
                : "进入 Play 查看姿态。需要保留的设置请在编辑模式下填写并保存场景。", MessageType.Info);

        using (new EditorGUILayout.HorizontalScope())
        {
            GUILayout.Label("轴", GUILayout.Width(24));
            GUILayout.Label("输入角 °", GUILayout.MinWidth(50), GUILayout.ExpandWidth(true));
            GUILayout.Label("反向", GUILayout.Width(34));
            GUILayout.Label("零位偏移 °", GUILayout.MinWidth(62), GUILayout.ExpandWidth(true));
            GUILayout.Label("模型角 °", GUILayout.Width(62));
        }

        EditorGUI.BeginDisabledGroup(streaming);
        for (int i = 0; i < joints.arraySize; i++)
        {
            SerializedProperty row = joints.GetArrayElementAtIndex(i);
            using (new EditorGUILayout.HorizontalScope())
            {
                GUILayout.Label($"J{i + 1}", GUILayout.Width(24));
                EditorGUILayout.PropertyField(row.FindPropertyRelative("inputDegrees"), GUIContent.none, GUILayout.MinWidth(50));
                EditorGUILayout.PropertyField(row.FindPropertyRelative("reversed"), GUIContent.none, GUILayout.Width(34));
                EditorGUILayout.PropertyField(row.FindPropertyRelative("offsetDegrees"), GUIContent.none, GUILayout.MinWidth(62));
                var joint = mapping.joints[i];
                string result = joint.body == null ? "—" : joint.Limit(joint.MappedDegrees).ToString("0.##");
                GUILayout.Label(result, GUILayout.Width(62));
            }
        }

        if (GUILayout.Button("六轴输入归零（保留反向和偏移）"))
        {
            for (int i = 0; i < joints.arraySize; i++)
                joints.GetArrayElementAtIndex(i).FindPropertyRelative("inputDegrees").floatValue = 0f;
        }

        showBindings = EditorGUILayout.Foldout(showBindings, "关节绑定", true);
        if (showBindings)
        {
            for (int i = 0; i < joints.arraySize; i++)
                EditorGUILayout.PropertyField(joints.GetArrayElementAtIndex(i).FindPropertyRelative("body"), new GUIContent($"J{i + 1}"));
        }
        EditorGUI.EndDisabledGroup();
        serializedObject.ApplyModifiedProperties();

        string error = mapping.ValidationError();
        if (error != null)
        {
            EditorGUILayout.HelpBox(error, MessageType.Error);
            return;
        }

        foreach (var joint in mapping.joints)
        {
            float limited = joint.Limit(joint.MappedDegrees);
            if (limited != joint.MappedDegrees)
                EditorGUILayout.HelpBox($"{joint.body.name} 超出模型范围，已限制为 {limited:0.##}°。", MessageType.Warning);
        }
    }
}
#endif
