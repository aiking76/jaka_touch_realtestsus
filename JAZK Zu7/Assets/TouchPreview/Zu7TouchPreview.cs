using System;
using System.Collections.Generic;
using System.IO;
using System.Net.Sockets;
using System.Text;
using UnityEngine;

/// <summary>Touch preview and explicitly armed single MoveJ alignment.</summary>
[DisallowMultipleComponent, RequireComponent(typeof(Zu7JointMapping))]
public sealed partial class Zu7TouchPreview : MonoBehaviour
{
    private enum Axis
    {
        [InspectorName("+X")] X, [InspectorName("-X")] NegativeX,
        [InspectorName("+Y")] Y, [InspectorName("-Y")] NegativeY,
        [InspectorName("+Z")] Z, [InspectorName("-Z")] NegativeZ
    }

    [SerializeField] private Transform robotBase;
    [SerializeField] private Transform flange;
    [SerializeField] private string deviceName = "Default Device";
    [Header("Touch → JAKA 平移映射（仅仿真）")]
    [SerializeField, Range(0.01f, 1f)] private float motionScale = 0.1f;
    // For the assembled scene, a missing tool must suspend IK instead of falling back to Link_6.
    [SerializeField, HideInInspector] private bool requireAxialTip;
    [SerializeField] private Axis robotX = Axis.NegativeX;
    [SerializeField] private Axis robotY = Axis.NegativeZ;
    [SerializeField] private Axis robotZ = Axis.Y;

    [Header("Touch 自适应滤波 · 离线仿真")]
    [SerializeField] private bool filterEnabled = true;
    [SerializeField, Min(.1f)] private float positionMinHz = 2f;
    [SerializeField, Min(0f)] private float positionBeta = .35f;
    [SerializeField, Min(.1f)] private float rotationMinHz = 2f;
    [SerializeField, Min(0f)] private float rotationBeta = .4f;
    private readonly TouchPoseFilter smoother = new TouchPoseFilter();
    private readonly TouchStillCapture capture = new TouchStillCapture();
    private TouchInputGuide inputGuide;
    private readonly Zu7TouchDevice device = new Zu7TouchDevice();
    private readonly TouchPositionGate gate = new TouchPositionGate();
    private Zu7PoseReceiver receiver;
    private Zu7TouchRotation rotation;
    private Zu7ToolStack tool;
    private Transform tipMarker;
    private bool trackTip;
    private Vector3 controlOffset;
    private long session;
    private bool aligning;
    private bool settingsChanged, armed, following, hasReference, hasTarget;
    private Vector3 referenceMm, handMm, handStart, referenceStart, targetMm;
    private Quaternion rotationStart, targetRotation;
    private double lastInputTime;
    private string source, status;
    private static readonly Color Cyan = new Color(0.1f, 0.94f, 1f);
    private static readonly Color Orange = new Color(1f, 0.61f, 0.1f);

    internal Transform RobotBase => robotBase;
    internal Transform Flange => flange;
    internal Vector3 ControlOffset => controlOffset;
    internal bool TracksTip => trackTip;
    internal bool HasReference => hasReference;
    internal Vector3 ControlWorld => flange.TransformPoint(controlOffset);
    internal string PointName => trackTip ? "轴上刀尖" : "模型法兰";
    internal Vector3? TargetRpy => hasTarget ? Zu7TouchRotation.BaseRpy(targetRotation) : (Vector3?)null;
    internal bool LockPosition => aligning || (rotation && !rotation.Translate);
    internal bool WristOnly => rotation && rotation.WristOnly;
    internal string MotionHint => rotation ? rotation.Hint : "按住跟随时锁定法兰朝向    ·    松开停止";

    // Only the dedicated offline scene may drive joints. A released target is display-only.
    internal bool TryGetIkGoal(out Pose goal)
    {
        goal = default;
        if (Isolated || (trackTip && following && !penHeld && spaceHeld && !Input.GetKey(KeyCode.Space)) || receiver || !isActiveAndEnabled || settingsChanged || !hasReference ||
            (rotation && !rotation.Ready) || !CurrentToolMatches() ||
            (!following && !aligning) || !hasTarget || Time.realtimeSinceStartupAsDouble - lastInputTime >= Zu7Guard.LiveTimeoutSeconds)
            return false;
        goal = new Pose(BasePoint(targetMm), targetRotation);
        return true;
    }

    private void OnEnable()
    {
        receiver = GetComponent<Zu7PoseReceiver>();
        rotation = receiver ? null : GetComponent<Zu7TouchRotation>();
        BindTool();
        status = "未连接 · 在 Game 窗口按 F8";
#if UNITY_EDITOR
        UnityEditor.EditorApplication.pauseStateChanged += EditorPause;
#endif
    }

    private void OnDisable()
    {
#if UNITY_EDITOR
        UnityEditor.EditorApplication.pauseStateChanged -= EditorPause;
#endif
        if (mirror || helper!=null) LockPreview("预览停用");
        Disconnect("已断开");
    }

#if UNITY_EDITOR
    private void EditorPause(UnityEditor.PauseState state) => OnApplicationPause(state == UnityEditor.PauseState.Paused);
#endif
    private void OnApplicationPause(bool paused) { if (paused) InterruptInput("已暂停"); }
    private void OnApplicationFocus(bool focus) { if (!focus) InterruptInput("窗口失焦"); }
    private void InterruptInput(string reason)
    {
        trialPreview=false;
        if (inputGuide!=null) Disconnect(reason+" · F8 重连");
        else if (device.Connected || mirror) LockPreview(reason);
    }
    private void OnValidate() => settingsChanged = true;

    private readonly Zu7Replay replay = new Zu7Replay();

    private void ClearTarget()
    {
        guard.ClearHistory();
        replay.Cancel();
        smoother.Reset();
        if (capture.Active) capture.Cancel();
        aligning = armed = following = hasTarget = false;
    }

    private void Disconnect(string message)
    {
        if (inputGuide != null)
        {
            trialHint = inputGuide.Save(false);
            inputGuide = null;
        }
        CloseBatch(true);
        trailFrozen = true;
        EndTrial(false);
        ClearTarget();
        if (rotation) rotation.ResetReading();
        status = message;
        try { device.Dispose(); }
        catch (Exception error) { Debug.LogException(error, this); }
    }

    private void BindTool()
    {
        // Opt in only in the assembled offline scene. Leave the legacy and UDP views alone.
        trackTip = !receiver && requireAxialTip;
        tool = trackTip && flange ? flange.GetComponentInChildren<Zu7ToolStack>(true) : null;
        tipMarker = tool ? tool.KnifePoint : null;
        controlOffset = Vector3.zero;
    }

    private bool ReadAxialLength(out float metres)
    {
        metres = 0f;
        if (!trackTip) return true;
        if (!tool || !tool.isActiveAndEnabled || tool.showMock || tool.transform.parent != flange) return false;
        if (!tipMarker) tipMarker = tool.KnifePoint;
        if (!tipMarker || !tipMarker.gameObject.activeInHierarchy || !tipMarker.IsChildOf(tool.transform))
            return false;
        // Project onto the handle axis in the flange frame, never onto world Y.
        metres = flange.InverseTransformPoint(tipMarker.position).y;
        return metres > 0 && metres < float.PositiveInfinity;
    }

    private bool CurrentToolMatches() => ReadAxialLength(out float length)
        && Mathf.Abs(length - controlOffset.y) <= 0.000005f;

    // Using flange-parallel axes preserves the existing calibrated rotation mapping.
    internal Pose MeasureControlPose() => new Pose(robotBase.InverseTransformPoint(ControlWorld),
        Quaternion.Inverse(robotBase.rotation) * flange.rotation);

    // Inverse of the URDF importer's ROS (X,Y,Z) → Unity (-Y,Z,X).
    private static Vector3 RobotMm(Vector3 p) => new Vector3(p.z, -p.x, p.y) * 1000f;

    private static Vector3 BasePoint(Vector3 mm) => new Vector3(-mm.y, mm.z, mm.x) * 0.001f;
    private Vector3 World(Vector3 mm) => robotBase.TransformPoint(BasePoint(mm));

    private void UpdateReference()
    {
        long currentSession = receiver ? receiver.SessionId : 0;
        if (session != currentSession || settingsChanged)
        {
            ClearTarget();
            if (settingsChanged) BindTool();
            settingsChanged = false;
            session = currentSession;
        }
        hasReference = robotBase && flange && (!receiver || (receiver.isActiveAndEnabled && !receiver.Stale));
        if (!hasReference)
        {
            source = receiver && receiver.Stale ? "UDP 超时，等待新数据" : "请检查接收器和模型绑定";
            ClearTarget();
        }
        else if (receiver && receiver.TryGetLiveTcpMm(out referenceMm)) source = "LIVE 实机 TCP";
        else
        {
            if (!ReadAxialLength(out float reach))
            {
                ClearTarget();
                hasReference = false;
                source = "检查刀具，关闭旧探针";
                return;
            }
            if (Mathf.Abs(reach - controlOffset.y) > 0.000005f)
            {
                ClearTarget(); // Never retain a target across tool length changes.
                controlOffset = Vector3.up * reach;
            }
            source = receiver && receiver.IsDemo ? "DEMO 法兰" : "离线" + PointName;
            referenceMm = RobotMm(MeasureControlPose().position);
        }
    }

    private readonly Zu7Guard guard = new Zu7Guard();
    private Zu7PoseReceiver mirror;
    private float[] savedAngles;
    private readonly float[] feedbackQ = new float[6];
    private Pose frozenTarget;
    private string comparison;
    private bool disabling;
    private double alignmentStarted, disablingStarted;
    private System.Diagnostics.Process helper;
    private volatile string helperMessage;
    private readonly System.Collections.Concurrent.ConcurrentQueue<string> messages =
        new System.Collections.Concurrent.ConcurrentQueue<string>();
    private string lastReply, lastMonitor;
    private void ReadHelper(object sender, System.Diagnostics.DataReceivedEventArgs e)
    {
        if (string.IsNullOrEmpty(e.Data)) return;
        messages.Enqueue(e.Data);
        if (sender == helper) helperMessage = e.Data;
    }
    private const string BridgeFolder = @"E:/Zzz/Fluent Simulation/Tools/Zu7Bridge";

    private void StartHelper(long followId=0)
    {
        var info = new System.Diagnostics.ProcessStartInfo
        {
            FileName = @"D:/pycharm/python.exe",
            Arguments = followId==0 ? "-B -X utf8 -u zu7.py align --real --unity"
                : "-B -X utf8 -u zu7.py follow --real --unity --session "+followId,
            WorkingDirectory = BridgeFolder,
            UseShellExecute = false,
            CreateNoWindow = true,
            RedirectStandardInput = true,
            RedirectStandardOutput = true,
            RedirectStandardError = true,
            StandardOutputEncoding = Encoding.UTF8,
            StandardErrorEncoding = Encoding.UTF8
        };
        helperMessage = "正在连接控制柜";
        helper = new System.Diagnostics.Process { StartInfo = info };
        helper.OutputDataReceived += ReadHelper;
        helper.ErrorDataReceived += ReadHelper;
        helper.Start();
        helper.BeginOutputReadLine();
        helper.BeginErrorReadLine();
    }

    private void ReleaseHelper()
    {
        if (helper == null) return;
        try { helper.StandardInput.Close(); }
        catch (InvalidOperationException) { }
        catch (IOException) { }
        var closing = helper;
        helper = null;
        // Let redirected output drain through disable verification without blocking Unity.
        System.Threading.Tasks.Task.Run(() => {
            try { closing.WaitForExit(); }
            finally { closing.Dispose(); }
        });
    }

    private string pathResult;
    private readonly List<float[]> alignmentPath = new List<float[]>();
    private UdpClient alignmentSocket;
    private long alignmentSession;
    private double lastAlignmentReply, lastAlignmentHeartbeat;
    private bool controllerDone, alignmentSubmitted, holdingEnabled;
    private bool trialPreview, trialOnly;
    private string abDigest, abDescription, abReference, abReferenceTime;
    private bool abStreaming;
    private enum AbState { None, ReadyA, RunA, ReadyB, RunB, Finished }
    private AbState ab;
    private bool abReleased;
    private bool AbRunning => ab==AbState.RunA || ab==AbState.RunB;
    private static bool CtrlPressed => Input.GetKey(KeyCode.LeftControl) || Input.GetKey(KeyCode.RightControl);

    // A held or pre-pressed key cannot cross the F5 or WAIT_B boundary.
    // PollAlignment can run twice per frame. Consume a press at most once.
    private static bool StartEdge(ref bool released, bool ready, bool keyHeld,
                                 bool aDown, bool bDown, bool wantA)
    {
        if (!ready) { released=false; return false; }
        if (!keyHeld && !aDown && !bDown) { released=true; return false; }
        bool accept=released && (wantA ? aDown && !bDown : bDown && !aDown);
        released=false;
        return accept;
    }

    private void SendExperiment(byte kind, string body)
    {
        var header=AlignmentPacket(kind);
        var payload=Encoding.ASCII.GetBytes("ZYP3"+body);
        byte[] packet=new byte[header.Length+payload.Length];
        header.CopyTo(packet,0);
        payload.CopyTo(packet,header.Length);
        alignmentSocket.Send(packet,packet.Length);
    }

    private void PollExperiment()
    {
        if (!trialOnly || !Application.isFocused || settingsChanged || guard.Fault!=null ||
            !mirror || !mirror.enabled || Input.GetKey(KeyCode.Escape))
        { LockPreview(guard.Fault ?? "实验中断"); return; }
        if (AbRunning)
        {
            // During stationary setup the alignment receiver and guard enforce
            // the 5 s limit. A streaming pass keeps the separate 1 s watchdog.
            if (abStreaming && !mirror.FreshForFollow) LockPreview("实验停止 · 反馈中断 ≥1 s");
            return;
        }
        if (ab!=AbState.ReadyA && ab!=AbState.ReadyB) return;
        bool plain=!CtrlPressed && !Input.GetKey(KeyCode.LeftAlt) && !Input.GetKey(KeyCode.RightAlt)
                   && !Input.GetKey(KeyCode.LeftShift) && !Input.GetKey(KeyCode.RightShift);
        bool retry=ab==AbState.ReadyA && !string.IsNullOrEmpty(abReference) && Input.GetKeyDown(KeyCode.B);
        bool wantA=ab==AbState.ReadyA && !retry;
        if (!StartEdge(ref abReleased,plain && mirror.FreshForFollow && !string.IsNullOrEmpty(abDigest),
                Input.GetKey(KeyCode.A) || Input.GetKey(KeyCode.B),
                Input.GetKeyDown(KeyCode.A),Input.GetKeyDown(KeyCode.B),wantA)) return;
        ab=wantA ? AbState.RunA : AbState.RunB;
        abStreaming=false;
        pathResult="已请求启动 · 等待 Bridge 确认";
        if (retry) SendExperiment(9,abDigest+abReference);
        else SendExperiment(wantA ? (byte)5 : (byte)6,abDigest);
        lastAlignmentHeartbeat=Time.realtimeSinceStartupAsDouble;
        Debug.Log($"[Zu7][AB] 单次启动 {ab} · {abDescription} · Esc 中止"+
                  (retry ? $" · 复用 {abReferenceTime} 的 A，B 从第 1 点开始" : ""));
    }

    private byte[] AlignmentPacket(byte kind)
    {
        using (var stream = new MemoryStream())
        using (var writer = new BinaryWriter(stream))
        {
            writer.Write(0x5A55374A);
            writer.Write(alignmentSession);
            writer.Write(kind);
            writer.Write(DateTime.UtcNow.Ticks);
            if (kind == 0)
            {
                writer.Write(alignmentPath.Count);
                foreach (var point in alignmentPath)
                    foreach (float angle in point) writer.Write(angle);
            }
            return stream.ToArray();
        }
    }

    private void SendAlignment(byte kind)
    {
        byte[] packet = AlignmentPacket(kind);
        alignmentSocket.Send(packet, packet.Length);
        if (kind != 1) Debug.Log("[Zu7 UDP TX] " + (kind==0 ? "目标" : kind==2 ? "取消" : "握手"));
    }

    private void CloseAlignment(bool cancel)
    {
        if (alignmentSocket == null) return;
        try { if (cancel && alignmentSubmitted && !controllerDone) SendAlignment(2); }
        catch (SocketException) { }
        finally { alignmentSocket.Dispose(); alignmentSocket = null; }
    }

    private void TryExecuteAlignment()
    {
        alignmentSession = mirror.SessionId;
        alignmentSocket = new UdpClient();
        alignmentSocket.Connect("127.0.0.1", 25078);
        lastAlignmentReply = lastAlignmentHeartbeat = Time.realtimeSinceStartupAsDouble;
        pathResult = "等待单次 MoveJ 执行端";
        alignmentSubmitted = false;
        SendAlignment(3);
    }

    private static string ControllerMessage(string code)
    {
        switch (code)
        {
            case "ESTOP_ACTIVE": return "控制柜报告急停已触发";
            case "POWER_OFF": return "控制柜报告机械臂本体未上电";
            case "SERVO_DISABLED": return "控制柜报告机械臂未使能";
            default: return "控制柜状态检查失败 · " + code;
        }
    }

    private void PollAlignment()
    {
        if (alignmentSocket == null || controllerDone) return;
        try
        {
            for (int i=0;i<16 && alignmentSocket.Available>0;i++)
            {
                System.Net.IPEndPoint from=null;
                string reply=Encoding.UTF8.GetString(alignmentSocket.Receive(ref from));
                if (lastReply!=reply) { Debug.Log("[Zu7 UDP RX] "+reply); lastReply=reply; }
                lastAlignmentReply=Time.realtimeSinceStartupAsDouble;
                if (reply.StartsWith("NOT_READY ",StringComparison.Ordinal))
                {
                    CloseAlignment(false);
                    pathResult=ControllerMessage(reply.Substring(10))+" · 仅预览 · Esc 退出";
                    return;
                }
                if (!alignmentSubmitted)
                {
                    if (reply=="USED")
                    {
                        CloseAlignment(false);
                        pathResult="该执行会话已使用 · 重启执行版后重新定格";
                        return;
                    }
                    if (reply!="READY") continue;
                    alignmentSubmitted=true;
                    SendAlignment(0);
                    continue;
                }
                if (reply.StartsWith("FAULT ",StringComparison.Ordinal))
                { LockPreview(reply); return; }
                if (reply.StartsWith("AB_PROFILE4 ",StringComparison.Ordinal))
                {
                    var fields=reply.Split(new[]{' '},5);
                    if (trialOnly && ab==AbState.ReadyA && string.IsNullOrEmpty(abDigest) &&
                        fields.Length==5 && fields[1].Length==64 && fields[2].Length==64 &&
                        DateTime.TryParseExact(fields[3],"yyyyMMdd_HHmmss",
                            System.Globalization.CultureInfo.InvariantCulture,
                            System.Globalization.DateTimeStyles.None,out var sourceTime))
                    {
                        abDigest=fields[1];
                        abReference=fields[2];
                        abReferenceTime=sourceTime.ToString("MM-dd HH:mm");
                        abDescription=fields[4];
                        abReleased=false;
                    }
                    continue;
                }
                if (reply.StartsWith("AB_PROFILE3 ",StringComparison.Ordinal))
                {
                    var fields=reply.Split(new[]{' '},3);
                    if (trialOnly && ab==AbState.ReadyA && string.IsNullOrEmpty(abDigest) &&
                        fields.Length==3 && fields[1].Length==64)
                    {
                        abDigest=fields[1];
                        abDescription=fields[2];
                        abReleased=false;
                    }
                    continue;
                }
                if (reply=="HOLD")
                {
                    if (ab!=AbState.None) continue;
                    if (trialOnly)
                    {
                        ab=AbState.ReadyA;
                        abReleased=false;
                        continue;
                    }
                    holdingEnabled=true;
                    pathResult="已到位 · 保持使能 · F4 跟随 · Esc 下使能";
                    continue;
                }
                if (reply=="AB WAIT_B")
                {
                    if (ab==AbState.RunA)
                    {
                        ab=AbState.ReadyB;
                        abReleased=false;
                        Debug.Log("[Zu7][AB] A 已完成 · 等待新的 B 按键");
                    }
                    continue;
                }
                if (reply.StartsWith("AB ",StringComparison.Ordinal))
                {
                    if (AbRunning && (reply.EndsWith(" baseline",StringComparison.Ordinal) ||
                        reply.Contains(" move_") || reply.Contains(" hold_"))) abStreaming=true;
                    pathResult=reply;
                    continue;
                }
                if (reply=="DISABLING")
                {
                    if (ab!=AbState.None) ab=AbState.Finished;
                    if (!disabling) disablingStarted = Time.realtimeSinceStartupAsDouble;
                    disabling = true;
                    mirror.enabled = false;
                    pathResult = "关节已到位 · 正在核实关闭使能";
                    continue;
                }
                if (reply=="DONE")
                {
                    if (ab!=AbState.None) ab=AbState.Finished;
                    controllerDone=true;
                    pathResult=(trialOnly ? "B 已完成 · 已请求恢复 NLF" : "已到位")+" · 已核实关闭使能 · F12 返回仿真";
                    mirror.enabled=false;
                    ReleaseHelper();
                    CloseAlignment(false);
                    return;
                }
                if (reply=="ACCEPTED" || reply.StartsWith("RUN ",StringComparison.Ordinal))
                    pathResult="单次低速对齐 · "+reply;
            }
            if (disabling)
            {
                if (Time.realtimeSinceStartupAsDouble-disablingStarted>20)
                    LockPreview("关闭使能未确认，请核对示教器");
                return;
            }
            if (Time.realtimeSinceStartupAsDouble-lastAlignmentReply >= Zu7PoseReceiver.AlignmentGapMs/1000.0)
            { HandleAlignmentSocketFailure("单次执行端无响应"); return; }
            if (trialOnly && ab!=AbState.None)
            {
                PollExperiment();
                if (alignmentSocket==null) return;
            }
            double now=Time.realtimeSinceStartupAsDouble;
            if (now-lastAlignmentHeartbeat>=(AbRunning ? .02 : .04))
            {
                if (AbRunning)
                {
                    // Liveness only. Neither starts a group nor chooses the next one.
                    SendExperiment(8,ab==AbState.RunA ? "A" : "B");
                }
                else
                {
                    SendAlignment(alignmentSubmitted ? (byte)1 : (byte)3);
                    if (trialOnly && ab==AbState.ReadyA && string.IsNullOrEmpty(abDigest))
                        SendExperiment(7,"R");
                }
                lastAlignmentHeartbeat=now;
            }
        }
        catch (SocketException) { HandleAlignmentSocketFailure("单次执行端连接失败"); }
    }

    private void HandleAlignmentSocketFailure(string reason)
    {
        if (alignmentSubmitted) { LockPreview(reason); return; }
        CloseAlignment(false);
        LockPreview("执行端未就绪");
    }

    private static float[] ControllerAngles(Zu7JointMapping.Joint[] joints, float[] modelRadians)
    {
        var point = new float[6];
        for (int i=0;i<6;i++)
        {
            float angle=modelRadians[i]*Mathf.Rad2Deg-joints[i].offsetDegrees;
            point[i]=joints[i].reversed ? -angle : angle;
        }
        return point;
    }
    private void CompareFeedback()
    {
        if (!mirror.CopyLiveAngles(feedbackQ)) return;
        if (alignmentPath.Count==0)
        {
            var target = savedAngles;
            var joints = GetComponent<Zu7JointMapping>().joints;
            for (int i=0;i<6;i++)
            {
                var j = joints[i];
                j.inputDegrees=target[i];
                if (j.Limit(j.MappedDegrees)!=j.MappedDegrees ||
                    !(Mathf.Abs(target[i]-feedbackQ[i])<=180f))
                { LockPreview($"J{i+1} 目标越限或转角超过 180°"); return; }
            }
            alignmentPath.Add((float[])feedbackQ.Clone());
            alignmentPath.Add((float[])target.Clone());
            try { TryExecuteAlignment(); }
            catch (SocketException) { LockPreview("MoveJ 执行端连接失败"); return; }
        }
        float maxError=0;
        for (int i=0;i<6;i++)
            maxError=Mathf.Max(maxError,Mathf.Abs(savedAngles[i]-feedbackQ[i]));
        comparison=$"六轴最大误差 {maxError:F3}° · J6 实测 {feedbackQ[5]:F2}° / 目标 {savedAngles[5]:F2}°";
    }

    private void SnapshotAlignment(bool held, bool programOnly=false)
    {
        bool ready = programOnly
            ? trialPreview && !device.Connected && trackTip && requireAxialTip && robotBase && flange &&
              !settingsChanged && ValidMapping() && CurrentToolMatches() && !receiver && !mirror &&
              helper==null && alignmentSocket==null && !GetComponent<Zu7PoseReceiver>()
            : armed && rotation && rotation.Ready && rotation.AbsoluteMode && hasReference;
        if (held || following || aligning || !ready || !Application.isFocused ||
            trial!=null || replay.Armed || capture.Active || batch!=null)
        {
            if (programOnly)
            {
                trialPreview=false;
                status="实验准备条件不满足，请核对模型与刀具绑定并松键";
            }
            else status="请结束记录、松键，等 C 对齐完成后按 F5";
            return;
        }
        var map=GetComponent<Zu7JointMapping>();
        if (map.ValidationError()!=null) { LockPreview("关节绑定错误"); return; }
        // Store the displayed pose once, before any feedback can overwrite the model.
        frozenTarget=MeasureControlPose();
        var radians=new float[6];
        for (int i=0;i<6;i++)
        {
            if (map.joints[i].body.dofCount!=1) { LockPreview("关节模型未就绪"); return; }
            radians[i]=map.joints[i].body.jointPosition[0];
        }
        savedAngles=ControllerAngles(map.joints,radians);
        trialOnly=programOnly;
        trialPreview=false;
        ab=AbState.None;
        abReleased=false;
        abDigest=abDescription=abReference=abReferenceTime=null;
        abStreaming=false;
        // Keep the Touch connection for the F4 handoff. No targets during MoveJ.
        ClearTarget();
        status = "目标已冻结";
        holdingEnabled = false;
        map.DiscardPendingPose();
        trailCount=0;
        pathResult=null;
        alignmentPath.Clear();
        alignmentSubmitted=controllerDone=disabling=false;
        lastReply=lastMonitor=null;
        alignmentStarted=Time.realtimeSinceStartupAsDouble;
        comparison="等待实机反馈";
        mirror=gameObject.AddComponent<Zu7PoseReceiver>();
        mirror.FeedbackOnly=true;
        mirror.Monitor=guard;
        if (!mirror.enabled) { LockPreview("姿态接收端不可用"); return; }
        helperMessage = null;
        try
        {
            // An existing menu-3 session owns the same named mutex as the helper.
            if (System.Threading.Mutex.TryOpenExisting(@"Local\JakaZu7Pose25077", out var owner))
                owner.Dispose();
            else
                StartHelper();
        }
        catch (Exception ex) { LockPreview("启动失败 · "+ex.Message); }
    }
    private bool penHeld, spaceHeld;
    private double previousAt;
    private Quaternion previousRaw;
    private Vector3 previousPosition;
    internal bool Isolated => inputGuide!=null || followSession!=0 || savedAngles != null || guard.Fault != null;

    private void TickInputGuide()
    {
        if (inputGuide==null)
        {
            if (!device.Connected || !Application.isFocused || !rotation || !ValidMapping() ||
                receiver || mirror || helper!=null || alignmentSocket!=null || holdingEnabled ||
                GetComponent<Zu7PoseReceiver>()!=null || trial!=null || following || aligning ||
                batch!=null || replay.Armed || capture.Active || Input.GetKey(KeyCode.Space))
            {
                trialHint="离线按 F8 连接 Touch，结束其他操作并松键后按 G";
                return;
            }
            trialHint=null;
            ClearTarget();
            inputGuide=new TouchInputGuide();
        }
        if (Input.GetKeyDown(KeyCode.Escape) || !Application.isFocused || !device.Connected)
        {
            Disconnect("已退出采集 · F8 重连");
            return;
        }
        try
        {
            if (!inputGuide.Read(device,rotation,this,motionScale)) return;
            string result=inputGuide.Save(true);
            inputGuide=null;
            Disconnect("采集结束 · F8 重连");
            trialHint=result;
        }
        catch (Exception ex)
        {
            Disconnect("采集已中断 · F8 重连");
            Debug.LogException(ex,this);
        }
    }

    private void LockPreview(string reason)
    {
        if (alignmentSocket!=null && alignmentSubmitted && followSession==0 && !controllerDone)
            Debug.LogWarning($"[Zu7][F5/AB][STOP] {reason} · 阶段 {ab} · 上次回复 {lastReply}");
        trialPreview=false;
        ab=AbState.None;
        if (followSession!=0)
        {
            Debug.LogWarning($"[Zu7][FOLLOW][STOP] #{followSequence} {reason} · 等待执行端确认下使能");
            followSession = 0;
        }
        holdingEnabled=false;
        CloseAlignment(true);
        ReleaseHelper();
        if (requireAxialTip)
        {
            guard.Trip(reason);
            if (mirror)
            {
                mirror.enabled = false;
                GetComponent<Zu7JointMapping>().DiscardPendingPose();
            }
        }
        Disconnect(reason + " · F8 重连");
    }

    private void LateUpdate()
    {
        while (messages.TryDequeue(out string line))
        {
            if (followSession!=0 && line=="FOLLOW_READY "+followSession) pipeReady = true;
            lastMonitor=line;
            Debug.Log("[Zu7] "+line);
        }
        if (followSession!=0)
        {
            try { TickFollow(); }
            catch (Exception ex) { LockPreview("[FOLLOW] "+ex.Message); Debug.LogException(ex,this); }
            return;
        }
        if (guard.Fault != null || controllerDone)
        {
            trailFrozen = true;
            if (device.Connected || helper!=null || (mirror && mirror.enabled)) LockPreview(guard.Fault);
            if (guard.Reset(Input.GetKeyDown(KeyCode.F12) && Application.isFocused,
                            !Input.GetKey(KeyCode.Space)))
            {
                if (mirror) Destroy(mirror);
                // Unity can restore a null array as an empty one on a hot script reload.
                var restoreMap=GetComponent<Zu7JointMapping>();
                if (savedAngles?.Length == Zu7JointMapping.JointCount &&
                    restoreMap && restoreMap.joints?.Length == Zu7JointMapping.JointCount)
                    restoreMap.SetStreamAngles(savedAngles);
                if (savedAngles != null) trailCount = 0;
                savedAngles = null;
                controllerDone=disabling=false;
                status = "已复位 · 仅仿真 · F8 重连";
            }
            return;
        }
        if (savedAngles != null)
        {
            if (disabling) { PollAlignment(); return; }
            if (mirror && mirror.FeedbackOnly && alignmentSocket!=null)
            {
                PollAlignment();
                if (disabling || controllerDone || guard.Fault!=null) return;
            }
            if (!trialOnly && holdingEnabled && ab==AbState.None && FollowKey() && !Input.GetKeyDown(KeyCode.Escape))
            {
                BeginFollow(true);
                return;
            }
            if (helper!=null && helper.HasExited && !alignmentSubmitted)
            { LockPreview("执行端退出 · "+helperMessage); return; }
            if (mirror && mirror.FeedbackOnly && !mirror.HasSample &&
                Time.realtimeSinceStartupAsDouble-alignmentStarted>45)
            { LockPreview("等待反馈超时 · "+helperMessage); return; }
            if (!mirror || !mirror.enabled || Input.GetKeyDown(KeyCode.Escape))
                LockPreview(holdingEnabled ? "Esc 或会话中断 · 请求下使能" : "镜像已停止");
            else if (robotBase && mirror.TryGetLiveTcpMm(out Vector3 tcp))
            {
                SampleTrail(World(tcp));
                if (mirror.FeedbackOnly)
                {
                    CompareFeedback();
                    if (guard.Fault==null) PollAlignment();
                }
            }
            return;
        }
        // Consume all hotkeys here while recording, before any real session entry.
        if (inputGuide!=null || (trackTip && !receiver && Input.GetKeyDown(KeyCode.G)))
        {
            TickInputGuide();
            return;
        }
        if (trialPreview)
        {
            if (Input.GetKeyDown(KeyCode.Escape) || !Application.isFocused || settingsChanged)
            { trialPreview=false; return; }
            if (!CtrlPressed && Input.GetKeyDown(KeyCode.F5) && !Input.GetKey(KeyCode.LeftAlt) &&
                !Input.GetKey(KeyCode.RightAlt) && !Input.GetKey(KeyCode.LeftShift) && !Input.GetKey(KeyCode.RightShift))
                SnapshotAlignment(Input.GetKey(KeyCode.Space) || Input.GetKey(KeyCode.Return),true);
            return;
        }
        if (requireAxialTip && !receiver && !device.Connected && !mirror && helper==null &&
            CtrlPressed && Input.GetKeyDown(KeyCode.F9) && !settingsChanged && Application.isFocused &&
            !following && !aligning && trial==null && !replay.Armed && !capture.Active && batch==null)
        {
            trialPreview=true;
            return;
        }
        if (requireAxialTip && !receiver && FollowKey())
        {
            BeginFollow();
            return;
        }
        if (requireAxialTip && !receiver && Input.GetKeyDown(KeyCode.F11))
        {
            if (device.Connected || !Application.isFocused || Input.GetKey(KeyCode.Space))
            {
                status = "请先 Esc 断开 Touch 并松开空格";
                return;
            }
            var map = GetComponent<Zu7JointMapping>();
            if (map.ValidationError() != null) { LockPreview("关节绑定错误"); return; }
            ClearTarget();
            savedAngles = Array.ConvertAll(map.joints, j => j.inputDegrees);
            trailCount = 0;
            mirror = gameObject.AddComponent<Zu7PoseReceiver>();
            mirror.Monitor = guard;
            return;
        }
        UpdateReference();
        if (trackTip && Input.GetKeyDown(KeyCode.V)) tipAxes = !tipAxes;
        if (trackTip && hasReference && device.Connected) SampleTrail(ControlWorld);
        if (batch != null && (!trackTip || !hasReference || !device.Connected)) CloseBatch(true);
        if (Input.GetKeyDown(KeyCode.R) && trackTip && !device.Connected)
            batchMessage = "请先按 F8 连接 Touch";
        if (rotation && rotation.PollMode())
        {
            if (trackTip && (following || aligning)) { LockPreview("操作中切换模式"); return; }
            ClearTarget();
        }
        if (trial != null && (!rotation || !rotation.Ready || !rotation.Translate || !rotation.Rotate))
            EndTrial(false);
        if (!receiver && rotation && Input.GetKeyDown(KeyCode.T))
        {
            if (trial != null) EndTrial(false);
            else if (!device.Connected || !rotation.Ready || !rotation.Translate || !rotation.Rotate ||
                     !trackTip || !armed || aligning || following || Input.GetKey(KeyCode.Space))
                trialHint = "请连接 Touch，选 6，松开按键等就绪，再按 T";
            else
            {
                trial = new System.Text.StringBuilder("sec,phase,handX,handY,handZ,hqx,hqy,hqz,hqw,goalX,goalY,goalZ,gqx,gqy,gqz,gqw,actualX,actualY,actualZ,aqx,aqy,aqz,aqw\n");
                trialStart = -1;
                trialHint = "竖笔，按住空格直到结束（约 24 秒）";
            }
        }
        if (Input.GetKeyDown(KeyCode.Escape))
        {
            if (trackTip && (following || aligning)) LockPreview("手动停止");
            else Disconnect("已断开 · F8 重连");
            return;
        }
        try
        {
            if (!device.Connected && Input.GetKeyDown(KeyCode.F8))
            {
                trialHint=null;
                device.Connect(deviceName);
                gate.Reset(Time.realtimeSinceStartupAsDouble);
            }
            if (trackTip && !receiver && !following && !aligning && !Input.GetKey(KeyCode.Space)
                && Input.GetKeyDown(KeyCode.F7) && !replay.Armed && trial == null && !capture.Active)
            {
                replay.Repeat(GetComponent<Zu7JointMapping>().joints);
                return;
            }
            if (!device.Connected) return;
            Vector3 sample = device.Read(rotation != null, out bool pressed, out Quaternion? attitude);
            bool held = pressed || Input.GetKey(KeyCode.Space);
            if (trackTip && rotation && !held && !following && !aligning && armed)
            {
                if (Input.GetKeyDown(KeyCode.F10) && !capture.Active)
                {
                    filterEnabled = !filterEnabled;
                    smoother.Reset();
                }
                if (Input.GetKeyDown(KeyCode.F9))
                {
                    if (capture.Active) capture.Cancel();
                    else capture.Begin();
                }
            }
            double now = Time.realtimeSinceStartupAsDouble;
            // Releasing both clutch inputs pauses tracking without losing calibration.
            if (trackTip && (aligning || (armed && held)))
            {
                Quaternion q=attitude.GetValueOrDefault();
                if ((!guard.Touch(now-previousAt,
                        Vector3.Distance(previousPosition,sample),Quaternion.Angle(previousRaw,q),true)) ||
                    !guard.Observe(now,sample.x,sample.y,sample.z,q.x,q.y,q.z,q.w))
                {
                    LockPreview(guard.Fault);
                    return;
                }
            }
            else guard.ClearHistory();
            previousAt=now;
            previousPosition=sample;
            previousRaw=attitude.GetValueOrDefault();
            spaceHeld = Input.GetKey(KeyCode.Space);
            penHeld = pressed;
            ProcessPoseSample(now, sample, held, attitude);
            if (trackTip && !receiver && Input.GetKeyDown(KeyCode.F5) &&
                !Input.GetKey(KeyCode.LeftControl) && !Input.GetKey(KeyCode.RightControl) &&
                !Input.GetKey(KeyCode.LeftAlt) && !Input.GetKey(KeyCode.RightAlt) &&
                !Input.GetKey(KeyCode.LeftShift) && !Input.GetKey(KeyCode.RightShift))
            {
                SnapshotAlignment(held);
                return;
            }
            if (trackTip && !receiver && Input.GetKeyDown(KeyCode.F6))
                replay.Toggle(!held && armed && !aligning && rotation && rotation.Ready &&
                    rotation.Translate && rotation.Rotate && trial == null && !capture.Active);
            if (replay.Armed)
            {
                if (!armed || aligning || !rotation || !rotation.Ready || !rotation.Translate ||
                    !rotation.Rotate || !attitude.HasValue || held != following || trial != null || capture.Active)
                    replay.Cancel();
                else if (held || replay.Started)
                    replay.Sample(now, held, sample, attitude.Value.normalized, rotation,
                        GetComponent<Zu7JointMapping>().joints, controlOffset, GetComponent<Zu7TouchIK>().StepSpeed,
                        new Vector4(positionMinHz, positionBeta, rotationMinHz, rotationBeta),
                        BasePoint(motionScale * MapVector(Vector3.right)),
                        BasePoint(motionScale * MapVector(Vector3.up)),
                        BasePoint(motionScale * MapVector(Vector3.forward)));
            }
            if (trial != null) RecordTrial(sample, attitude);
            if (trackTip && device.Connected) UpdateBatch();
        }
        catch (Exception error)
        {
            LockPreview("连接或读取失败");
            Debug.LogError("Touch: " + error.Message, this);
        }
    }

    private static float Component(Vector3 delta, Axis axis) =>
        delta[(int)axis / 2] * (((int)axis & 1) == 0 ? 1 : -1);

    internal Vector3 MapVector(Vector3 v) => new Vector3(
        Component(v, robotX), Component(v, robotY), Component(v, robotZ));

    private void ProcessPoseSample(double now, Vector3 sample, bool held, Quaternion? attitude)
    {
        if (rotation)
        {
            if (!ValidMapping())
            {
                ClearTarget();
                status = "检查比例及重复轴";
                return;
            }
            // Validate and gate raw samples first. No filtered data can conceal a jump.
            Quaternion raw = attitude.GetValueOrDefault();
            float norm = Quaternion.Dot(raw,raw);
            if (!(norm > 1e-8f) || float.IsInfinity(norm))
            {
                rotation.ResetReading();
                ClearTarget();
                gate.Reset(now);
                status = "等待有效的手柄姿态";
                return;
            }
        }
        if (!AcceptRaw(now,sample)) return;
        if (rotation)
        {
            if (trackTip)
            {
                var raw = attitude.Value.normalized;
                smoother.Push(now,sample,raw,held,positionMinHz,positionBeta,rotationMinHz,rotationBeta);
                if (capture.Active)
                {
                    if (held || aligning) capture.Cancel();
                    else capture.Sample(now,sample,raw,smoother);
                }
                if (filterEnabled) { sample=smoother.Position; attitude=smoother.Rotation; }
            }
            string issue = rotation.Observe(attitude);
            if (issue != null)
            {
                ClearTarget();
                gate.Reset(now);
                status = issue;
                return;
            }
        }
        ProcessSample(now, sample, held);
    }

    private bool ValidMapping()
    {
        int x = (int)robotX / 2, y = (int)robotY / 2, z = (int)robotZ / 2;
        return (uint)robotX < 6 && (uint)robotY < 6 && (uint)robotZ < 6 &&
            x != y && x != z && y != z && motionScale >= 0.01f && motionScale <= 1;
    }

    private bool AcceptRaw(double now, Vector3 sample)
    {
        var result = gate.Observe(now, sample.x, sample.y, sample.z, 25, following);
        if (result == TouchPositionGate.Result.Jump || result == TouchPositionGate.Result.TimedOut)
        {
            LockPreview(result == TouchPositionGate.Result.Jump
                ? "位置突跳，已断开 · F8 重连" : "采样不稳定，已断开 · F8 重连");
            return false;
        }
        if (result != TouchPositionGate.Result.Ready || !hasReference || !ValidMapping())
        {
            ClearTarget();
            status = !hasReference ? source : !ValidMapping() ? "检查比例及重复轴" : "请保持手柄静止约 1 秒";
            return false;
        }
        return true;
    }

    private void ProcessSample(double now, Vector3 sample, bool held)
    {
        handMm = sample;
        if (!held)
        {
            if (rotation) rotation.AlignIfNeeded(Quaternion.Inverse(robotBase.rotation) * flange.rotation);
            // Explicit C in offline modes 5/6 captures one fixed pose. Never
            // chase a moving hand while released, or auto-move on connection.
            if (!receiver && rotation && rotation.AbsoluteMode && rotation.Ready &&
                Input.GetKeyDown(KeyCode.C))
            {
                rotationStart = MeasureControlPose().rotation;
                targetMm = referenceMm;
                aligning = hasTarget = rotation.TryCommand(rotationStart, out targetRotation);
            }
            if (aligning)
            {
                Pose actual = MeasureControlPose();
                aligning = Quaternion.Angle(actual.rotation, targetRotation) > 0.05f ||
                    Vector3.Distance(actual.position, BasePoint(targetMm)) > 0.00005f;
                lastInputTime = now;
            }
            armed = true;
            following = false;
            status = aligning ? "定点对齐中 · Esc 断开" : !hasTarget ? "就绪 · 按住开始" :
                rotation && rotation.Rotate ? "已暂停 · 再按跟随当前朝向" : "保持目标 · 再按从参考点起步";
            return;
        }
        if (!armed)
        {
            status = "请先松开按键，再按住";
            return;
        }
        aligning = false;
        // Re-anchor translation on each press. Rotation keeps the session calibration.
        if (!following)
        {
            handStart = handMm;
            referenceStart = referenceMm;
            rotationStart = Quaternion.Inverse(robotBase.rotation) * flange.rotation;
            following = hasTarget = true;
        }
        Vector3 d = handMm - handStart;
        targetRotation = rotationStart;
        if (rotation)
        {
            if (!rotation.TryCommand(rotationStart, out targetRotation))
            {
                ClearTarget();
                status = "请松开按键，按 C 重新对齐";
                return;
            }
            if (!rotation.Translate) d = Vector3.zero;
        }
        lastInputTime = now;
        targetMm = referenceStart + motionScale * MapVector(d);
        status = "跟随中 · 松开保持";
    }

    // World samples keep the path fixed to the model when the camera moves.
    private const double TrailSeconds = 1.5;
    private readonly Vector3[] trail = new Vector3[128];
    private readonly Vector3[] desiredTrail = new Vector3[128];
    private readonly double[] stamps = new double[128];
    private int trailHead, trailCount;
    private bool tipAxes;
    internal bool ShowTipAxes => !trackTip || tipAxes;

    // Independent of clutch, short trail, and timed T experiment.
    private System.IO.StreamWriter batch;
    private double batchStart, batchLast, batchFlush;
    private int batchRows;
    private string batchMessage = "", batchName;

    private void UpdateBatch()
    {
        double now = Time.realtimeSinceStartupAsDouble;
        try
        {
            if (batch == null)
            {
                if (!Input.GetKeyDown(KeyCode.R)) return;
                if (!hasReference) { batchMessage = "刀尖参考点不可用"; return; }
                DateTime date = DateTime.Now;
                string folder = System.IO.Path.Combine(Application.dataPath, "..", "Trajectories",
                    date.ToString("yyyy-MM-dd", System.Globalization.CultureInfo.InvariantCulture));
                System.IO.Directory.CreateDirectory(folder);
                batchName = date.ToString("HHmmss_fff", System.Globalization.CultureInfo.InvariantCulture)
                    + "_" + Guid.NewGuid().ToString("N").Substring(0, 6) + ".csv";
                batch = new System.IO.StreamWriter(new System.IO.FileStream(
                    System.IO.Path.Combine(folder, batchName), System.IO.FileMode.CreateNew,
                    System.IO.FileAccess.Write, System.IO.FileShare.Read));
                batch.WriteLine("elapsed_s,tip_base_x_mm,tip_base_y_mm,tip_base_z_mm,flange_roll_deg,flange_pitch_deg,flange_yaw_deg,axis_base_x,axis_base_y,axis_base_z,following,aligning,goal_base_x_mm,goal_base_y_mm,goal_base_z_mm,touch_x_mm,touch_y_mm,touch_z_mm");
                batchRows = 0;
                batchStart = batchFlush = now;
                batchLast = now - 1;
            }
            bool released = !Input.GetKey(KeyCode.R);
            if (!released && now - batchLast < 1.0 / 60) return;
            Pose pose = MeasureControlPose();
            Vector3 p = RobotMm(pose.position);
            Vector3 r = Zu7TouchRotation.BaseRpy(pose.rotation);
            Vector3 axis = RobotMm(pose.rotation * Vector3.up).normalized;
            string goal = TryGetIkGoal(out _)
                ? FormattableString.Invariant($"{targetMm.x},{targetMm.y},{targetMm.z}") : ",,";
            batch.WriteLine(FormattableString.Invariant($"{now-batchStart:F6},{p.x},{p.y},{p.z},{r.x},{r.y},{r.z},{axis.x},{axis.y},{axis.z},{(following?1:0)},{(aligning?1:0)},{goal},{handMm.x},{handMm.y},{handMm.z}"));
            batchRows++;
            batchLast = now;
            if (released) CloseBatch(false);
            else if (batchRows == 1 || now - batchFlush >= 1) { batch.Flush(); batchFlush = now; }
        }
        catch (Exception ex)
        {
            CloseBatch(true);
            batchMessage = "记录失败，请查看 Console";
            Debug.LogException(ex, this);
        }
    }

    private void CloseBatch(bool interrupted)
    {
        if (batch == null) return;
        var writer = batch;
        batch = null;
        try
        {
            writer.Dispose();
            batchMessage = (interrupted ? "中断，已保存 " : "已保存 ") + batchName + $"  {batchRows} 点";
        }
        catch (Exception ex)
        {
            batchMessage = "保存失败，请查看 Console";
            Debug.LogException(ex, this);
        }
    }

    private bool trailFrozen;
    private void SampleTrail(Vector3 point)
    {
        if (trailFrozen) { trailCount = 0; trailFrozen = false; }
        double now = Time.realtimeSinceStartupAsDouble;
        if (trailCount > 0)
        {
            double gap = now - stamps[trailHead];
            if (gap < 1.0 / 60) return;
            if (gap > 0.25) trailCount = 0;
        }
        trailHead = (trailHead + 1) % trail.Length;
        trail[trailHead] = point;
        stamps[trailHead] = now;
        trailCount = Mathf.Min(trailCount + 1, trail.Length);
    }

    private void DrawTrail(Camera cam, bool desired = false)
    {
        if (trailCount < 2) return;
        var points = desired ? desiredTrail : trail;
        double now = trailFrozen || guard.Fault != null ? stamps[trailHead] : Time.realtimeSinceStartupAsDouble;
        Matrix4x4 saved = GUI.matrix;
        Color tint = GUI.color;
        Vector3 p = cam.WorldToScreenPoint(points[trailHead]);
        for (int i = 0; i < trailCount; i++)
        {
            int k = (trailHead - i + trail.Length) % trail.Length;
            float strength = 1f - (float)((now - stamps[k]) / TrailSeconds);
            if (strength <= 0f) break;
            Vector3 q = cam.WorldToScreenPoint(points[k]);
            Vector2 delta = new Vector2(q.x - p.x, p.y - q.y);
            if (p.z >= cam.nearClipPlane && q.z >= cam.nearClipPlane && delta.sqrMagnitude > 0.0001f)
            {
                Vector2 start = new Vector2(p.x, Screen.height - p.y);
                GUIUtility.RotateAroundPivot(Mathf.Atan2(delta.y, delta.x) * Mathf.Rad2Deg, start);
                float length = delta.magnitude + 0.6f;
                GUI.color = desired ? new Color(1f,.6f,0f,.24f*strength) : new Color(0f, 0.55f, 0.75f, 0.22f * strength);
                GUI.DrawTexture(new Rect(start.x, start.y - 2.5f, length, 5f), Texture2D.whiteTexture);
                GUI.color = desired ? new Color(1f,.85f,.05f,strength) : new Color(0.22f, 0.97f, 1f, 0.95f * strength);
                GUI.DrawTexture(new Rect(start.x, start.y - 1f, length, 2f), Texture2D.whiteTexture);
                GUI.matrix = saved;
            }
            p = q;
        }
        GUI.color = tint;
    }

    private void OnDrawGizmos()
    {
        if (trackTip || !Application.isPlaying || !isActiveAndEnabled || !hasReference) return;
        Gizmos.color = Cyan;
        Gizmos.DrawWireSphere(World(referenceMm), 0.005f);
        if (!hasTarget) return;
        Gizmos.color = Orange;
        Gizmos.DrawWireSphere(World(targetMm), 0.008f);
        Gizmos.DrawLine(World(referenceMm), World(targetMm));
    }

    // Project over the mesh so the selected reference remains visible.
    private static void Marker(Camera cam, Vector3 point, bool target)
    {
        Vector3 p = cam.WorldToScreenPoint(point);
        if (p.z <= 0) return;
        float x = p.x, y = Screen.height - p.y;
        Color old = GUI.color;
        GUI.color = target ? Orange : Cyan;
        if (target)
        {
            for (int sign = -1; sign <= 1; sign += 2)
            {
                GUI.DrawTexture(new Rect(x - 11, y + sign * 10 - 1, 22, 2), Texture2D.whiteTexture);
                GUI.DrawTexture(new Rect(x + sign * 10 - 1, y - 11, 2, 22), Texture2D.whiteTexture);
            }
        }
        else
        {
            GUI.DrawTexture(new Rect(x - 7, y - 1, 14, 2), Texture2D.whiteTexture);
            GUI.DrawTexture(new Rect(x - 1, y - 7, 2, 14), Texture2D.whiteTexture);
        }
        GUI.color = old;
    }

    private static string XYZ(Vector3 p) => $"X {p.x:F2}    Y {p.y:F2}    Z {p.z:F2}";

    private static readonly string[] PoseHeaders = { "X", "Y", "Z", "Roll", "Pitch", "Yaw" };

    private Vector3 FlangeRpy() =>
        Zu7TouchRotation.BaseRpy(Quaternion.Inverse(robotBase.rotation) * flange.rotation);

    private void DrawPosePanel()
    {
        // Absolute hand values use the device frame. Control point and goal use the robot base.
        // The last row is the commanded motion since the most recent press, not a
        // subtraction of Euler angles (which would jump across +/-180 degrees).
        const float width = 544f;
        float height = trackTip ? 234f : 164f;
        float scale = Mathf.Clamp01((Screen.width - 16f) / width);
        float top = Mathf.Max(8f, Screen.height - height * scale - 8f);
        Matrix4x4 saved = GUI.matrix;
        Color old = GUI.contentColor;
        GUIUtility.ScaleAroundPivot(Vector2.one * scale, new Vector2(8f, top));
        GUI.Box(new Rect(8, top, width, height), "");
        if (trackTip)
            GUI.Label(new Rect(18, top+height-25, width-16, 23), "F6 录制 / 取消    F7 重算    |    " + replay.Status);
        if (trackTip)
            GUI.Label(new Rect(18, top+height-48, width-16, 23),
                $"G 分段采笔   |   F10 滤波{(filterEnabled ? "开" : "关")}   |   {capture.Label}");
        if (trackTip)
        {
            GUI.contentColor = batch == null ? Color.white : Orange;
            string label = batch == null ? batchMessage :
                $"● 记录中  {Time.realtimeSinceStartupAsDouble-batchStart:F1} 秒  {batchRows} 点";
            GUI.Label(new Rect(18, top + 160, width - 16, 24), "按住 R 记录 · 松开保存   |   " + label);
            GUI.contentColor = old;
        }
        float pitch = (width - 110f) / 6f;
        float left = 108f;
        float Cell(int i) => left + i * pitch + (i >= 3 ? 6f : 0f);
        GUI.Label(new Rect(18, top + 4, width - 16, 22),
            $"{rotation.ModeName}  |  XYZ ×{motionScale:0.##}   RPY 1:1  |  {status}");
        GUI.contentColor = new Color(0.78f, 0.84f, 0.9f);
        GUI.Label(new Rect(18, top + 28, 90, 21), "mm   /   °");
        for (int i = 0; i < 6; i++)
            GUI.Label(new Rect(Cell(i), top + 28, pitch, 21), PoseHeaders[i]);

        void Row(int row, string label, Color tint, Vector3? position, Vector3? rpy)
        {
            float y = top + 49 + row * 21;
            GUI.contentColor = tint;
            GUI.Label(new Rect(18, y, 90, 21), label);
            for (int i = 0; i < 6; i++)
            {
                Vector3? values = i < 3 ? position : rpy;
                string text = values.HasValue ? values.Value[i % 3].ToString("F2") : "—";
                GUI.Label(new Rect(Cell(i), y, pitch, 21), text);
            }
        }
        bool handValid = rotation.Ready && hasReference;
        Row(0, "手柄 (设备)", Color.white, handValid ? handMm : (Vector3?)null,
            handValid ? rotation.HandRpy : (Vector3?)null);
        Row(1, "+ " + PointName, Cyan, hasReference ? referenceMm : (Vector3?)null,
            hasReference ? FlangeRpy() : (Vector3?)null);
        Row(2, "□ 目标", Orange, hasTarget ? targetMm : (Vector3?)null, TargetRpy);
        Row(3, "本次增量", Orange, hasTarget ? targetMm - referenceStart : (Vector3?)null,
            hasTarget ? Zu7TouchRotation.BaseRpy(targetRotation * Quaternion.Inverse(rotationStart)) : (Vector3?)null);
        GUI.contentColor = old;
        GUI.Label(new Rect(18, top + 137, width - 16, 22),
            "F8 Touch   F4 跟随 / F5 MoveJ（均上电使能）  Ctrl+F9 无笔对照准备  F11 镜像  Esc 退出");
        GUI.matrix = saved;
    }

    private void OnGUI()
    {
        if (Event.current.type != EventType.Repaint) return;
        if (inputGuide!=null) { inputGuide.Draw(); return; }
        if (followSession!=0) { DrawFollow(); return; }
        if (trialPreview)
        {
            GUI.Box(new Rect(8,84,Mathf.Min(700,Screen.width-16),78),
                "NLF 对照 · 无 Touch · 尚未启动 · Esc 取消\n"+
                "F5 将上电使能并执行实机 MoveJ 至当前 Unity 六轴姿态，完成后原地等待\n"+
                "仅限无刀空载、现场已核对路径与急停的实验环境");
            return;
        }
        if (guard.Fault != null || savedAngles != null)
        {
            if (!string.IsNullOrEmpty(lastMonitor))
                GUI.Box(new Rect(8,166,Mathf.Min(660,Screen.width-16),28),lastMonitor);
            if (Camera.main) DrawTrail(Camera.main);
            if (mirror && robotBase && Camera.main && mirror.TryGetLiveTcpMm(out Vector3 mm))
                Marker(Camera.main, World(mm), false);
            if (guard.Fault==null && mirror && mirror.FeedbackOnly)
            {
                if (ab!=AbState.None)
                {
                    string label=ab==AbState.Finished ? pathResult :
                        AbRunning ? (ab==AbState.RunA ? "A 运行中 · NLF 开" : "B 运行中 · NLF 关")+" · "+pathResult :
                        string.IsNullOrEmpty(abDigest) ? "对齐完成 · 正在核对轨迹" :
                        !mirror.FreshForFollow ? "等待最新反馈" :
                        !abReleased ? "松开按键等待就绪" :
                        ab==AbState.ReadyA && !string.IsNullOrEmpty(abReference) ?
                            $"A 重新开始对照  /  B 单跑无滤波组（复用 {abReferenceTime} 的 A）" :
                        ab==AbState.ReadyA ? "对齐完成 · 单按 A 运行整组（NLF 开）" :
                        "A 完成 · 保持使能 · 单按 B 运行整组（NLF 关）";
                    GUI.Box(new Rect(8,84,Mathf.Min(700,Screen.width-16),78),
                        "实机对照 · "+label+"\n"+(abDescription ?? "等待 Bridge 轨迹参数")+" · 无 Touch 输入\n"+
                        "仅限无刀空载 · 松键继续运行 · Esc 中止 · 失焦中止 · 实机 TCP 用青色显示");
                    return;
                }
                if (Camera.main && robotBase)
                    Marker(Camera.main,robotBase.TransformPoint(frozenTarget.position),true);
                GUI.Box(new Rect(8,84,Mathf.Min(660,Screen.width-16),78),
                    "单次 MoveJ · 六轴已定格 · TCP 会移动 · Esc 取消\n"+comparison+"\n"+(pathResult??helperMessage??"等待菜单 3 连接"));
                return;
            }
            GUI.Box(new Rect(8,84,Mathf.Min(660,Screen.width-16),38), guard.Fault != null
                ? "显示锁定 · " + guard.Fault + " · 确认安全并松键后 F12 返回离线"
                : controllerDone ? pathResult : "只读镜像 · 等待或显示本机 LIVE · 禁止控制 · Esc 退出");
            return;
        }
        Camera cam = Camera.main;
        if (cam && hasReference)
        {
            if (trackTip) DrawTrail(cam);
            else
            {
                Marker(cam, World(referenceMm), false);
                if (hasTarget) Marker(cam, World(targetMm), true);
            }
        }
        if (rotation)
        {
            DrawPosePanel();
            if (!string.IsNullOrEmpty(trialHint))
            {
                int depth = GUI.depth;
                GUI.depth = -100;
                float hintWidth=Mathf.Min(644,Screen.width-16);
                var box = new Rect((Screen.width - hintWidth) / 2f, Screen.height * 0.45f, hintWidth, 62);
                GUI.DrawTexture(box, Texture2D.blackTexture);
                GUI.Label(box, trialHint, new GUIStyle(GUI.skin.label)
                    { alignment = TextAnchor.MiddleCenter, fontSize = 16, wordWrap = true });
                GUI.depth = depth;
            }
            return;
        }
        float top = Mathf.Max(80, Screen.height - 150);
        float width = Mathf.Min(410, Screen.width - 16);
        GUI.Box(new Rect(8, top, width, 142), "");
        Color old = GUI.contentColor;
        void Row(int row, string text, Color color)
        {
            GUI.contentColor = color;
            GUI.Label(new Rect(18, top + 6 + 21 * row, width - 16, 22), text);
        }
        Row(0, $"Touch   ×{motionScale:0.##}   |   {status}", Color.white);
        Row(1, "F8 连接    按住笔键 1 / 空格跟随    Esc 断开    ·    " +
            (receiver ? "仅预览" : "仅仿真"), Color.white);
        Row(2, "手柄 mm      " + (device.Connected ? XYZ(handMm) : "—"), Color.white);
        Row(3, hasReference ? $"+  {source}   {XYZ(referenceMm)}" : source, Cyan);
        Row(4, "□  目标 mm   " + (hasTarget ? XYZ(targetMm) : "—"), Orange);
        Row(5, "本次位移 mm  " + (hasTarget ? XYZ(targetMm - referenceStart) : "—"), Orange);
        GUI.contentColor = old;
    }

    // Passive observer. Hand in device mm, goal and measured positions in robot mm.
    // Quaternion columns are xyzw in device and Unity robot-base frames respectively.
    private System.Text.StringBuilder trial;
    private double trialStart;
    private string trialHint;
    private static readonly int[] TrialEnds = { 3, 12, 18, 24 };
    private static readonly string[] TrialSteps = {
        "竖笔静止", "保持竖笔，左右转平台，再回中",
        "笔尖尽量不动，前后左右倾笔，再回正", "竖笔，手指来回捻笔杆" };

    private void RecordTrial(Vector3 h, Quaternion? hand)
    {
        if (!Input.GetKey(KeyCode.Space))
        {
            if (trialStart >= 0) EndTrial(false);
            return;
        }
        if (!hand.HasValue || !TryGetIkGoal(out Pose goal))
        {
            EndTrial(false);
            return;
        }
        double now = Time.realtimeSinceStartupAsDouble;
        if (trialStart < 0) trialStart = now;
        double elapsed = now - trialStart;
        int phase = 0;
        while (phase < TrialEnds.Length && elapsed >= TrialEnds[phase]) phase++;
        if (phase == TrialEnds.Length) { EndTrial(true); return; }
        trialHint = $"{phase+1}/4  {TrialSteps[phase]}   {Math.Ceiling(TrialEnds[phase]-elapsed)} 秒";
        Pose actual = MeasureControlPose();
        Vector3 g = RobotMm(goal.position), a = RobotMm(actual.position);
        Quaternion q = hand.Value, r = goal.rotation, u = actual.rotation;
        trial.AppendLine(FormattableString.Invariant($"{elapsed:F6},{phase+1},{h.x},{h.y},{h.z},{q.x},{q.y},{q.z},{q.w},{g.x},{g.y},{g.z},{r.x},{r.y},{r.z},{r.w},{a.x},{a.y},{a.z},{u.x},{u.y},{u.z},{u.w}"));
    }

    private void EndTrial(bool complete)
    {
        if (trial == null) return;
        var data = trial;
        trial = null;
        trialHint = "已取消 · 松开空格后按 T 重试";
        if (trialStart < 0) return;
        try
        {
            string folder = System.IO.Path.Combine(Application.dataPath, "..", "Logs", "KnifeTouch");
            System.IO.Directory.CreateDirectory(folder);
            string name = DateTime.Now.ToString("yyyyMMdd_HHmmss_fff") + (complete ? "_full.csv" : "_partial.csv");
            System.IO.File.WriteAllText(System.IO.Path.Combine(folder, name), data.ToString());
            trialHint = complete ? "已完成并保存 · 松开空格" : "已保存部分数据 · 松开空格后按 T 重试";
        }
        catch (Exception ex)
        {
            trialHint = "保存失败，请查看 Console";
            Debug.LogException(ex);
        }
    }
}
