using System;
using System.Globalization;
using UnityEngine;

public sealed partial class Zu7TouchPreview
{
    private long followSession;
    private int followSequence, clutch;
    private bool pipeReady, clutchReady, engaged;
    private double followStarted, followTick, lastFollowSend;
    private Vector3 followHand, liveTcp;
    // Display only. The controller's reported TCP is not an independent blade measurement.
    private Vector3 tipStartMm, tipGoalMm;
    private bool tipShown;
    private Quaternion followHandStart;
    // The offline F10 preview has its own smoother. Never stack it on the live path.
    private readonly TouchStreamFilter followInput=new TouchStreamFilter();

    private static bool FollowKey() => Input.GetKeyDown(KeyCode.F4) &&
            !Input.GetKey(KeyCode.LeftAlt) && !Input.GetKey(KeyCode.RightAlt) &&
            !Input.GetKey(KeyCode.LeftControl) && !Input.GetKey(KeyCode.RightControl) &&
            !Input.GetKey(KeyCode.LeftShift) && !Input.GetKey(KeyCode.RightShift);

    private void BeginFollow(bool fromAlignment=false)
    {
        if (!device.Connected || !Application.isFocused || !trackTip || !ValidMapping() ||
            !robotBase || !flange || !rotation || settingsChanged ||
            (fromAlignment ? !holdingEnabled || !mirror || !mirror.enabled || !mirror.FreshForFollow ||
                alignmentSocket==null || mirror.SessionId!=alignmentSession :
                helper!=null || GetComponent<Zu7PoseReceiver>()!=null) ||
            following || aligning || trial!=null || batch!=null || capture.Active || replay.Armed ||
            Input.GetKey(KeyCode.Space) || GetComponent<Zu7JointMapping>().ValidationError()!=null)
        {
            Debug.LogWarning("[Zu7][FOLLOW] F4 实机跟随需 F8 连接 Touch，结束预览操作并松键");
            return;
        }
        try
        {
            device.Read(true,out bool down,out Quaternion? attitude);
            if (down || !attitude.HasValue)
            {
                Debug.LogWarning("[Zu7][FOLLOW] 请松开笔键并等待 Touch 就绪");
                return;
            }
            ClearTarget();
            GetComponent<Zu7JointMapping>().DiscardPendingPose();
            trailCount = 0;
            followStarted = followTick = Time.realtimeSinceStartupAsDouble;
            followSequence = clutch = 0;
            pipeReady = clutchReady = engaged = tipShown = false;
            followInput.Reset();
            Debug.Log($"[Zu7][FOLLOW] Touch 输入滤波 {TouchStreamFilter.Tau*1000:g} ms · 偏差上限 {TouchStreamFilter.PositionBoundMm:g} mm / {TouchStreamFilter.AngleBoundDeg:g}°");
            if (fromAlignment)
            {
                gate.Reset(followTick);
                followSession = alignmentSession;
                mirror.FeedbackOnly = false;
                savedAngles = null;
                holdingEnabled = false;
                pipeReady = true;
                Debug.Log("[Zu7][FOLLOW] F5 → F4 · 保持使能，松键等待跟随就绪");
                return;
            }
            mirror = gameObject.AddComponent<Zu7PoseReceiver>();
            mirror.Monitor = guard;
            if (!mirror.enabled) throw new InvalidOperationException("反馈端口不可用");
            followSession = DateTime.UtcNow.Ticks;
            Debug.Log("[Zu7][FOLLOW] 实机上电、使能 · 松键等待 LIVE 反馈");
            StartHelper(followSession);
        }
        catch (Exception ex) { LockPreview("[FOLLOW] 启动失败 "+ex.Message); }
    }

    private void TickFollow()
    {
        double now = Time.realtimeSinceStartupAsDouble;
        if (Input.GetKeyDown(KeyCode.Escape)) { LockPreview("Esc 退出实机跟随"); return; }
        if (!Application.isFocused || settingsChanged || !device.Connected)
        { LockPreview("失焦、映射改变或 Touch 断开"); return; }
        if (FollowKey()) { LockPreview("F4 退出跟随 · 请求下使能"); return; }
        if ((helper==null && alignmentSocket==null) || (helper!=null && helper.HasExited))
        { LockPreview("实机进程退出 · "+helperMessage); return; }
        if (!mirror || !mirror.enabled || guard.Fault!=null)
        { LockPreview(guard.Fault ?? "实机反馈接收停止"); return; }
        if (pipeReady && now-followTick>=Zu7Guard.LiveTimeoutSeconds)
        { LockPreview($"Unity 帧中断 {(now-followTick)*1000:F1} ms"); return; }
        followTick = now;
        bool live = mirror.TryGetLiveTcpMm(out liveTcp);
        if (live && mirror.SessionId!=followSession)
        { LockPreview("反馈会话不匹配"); return; }
        if (!live && now-followStarted>45)
        { LockPreview("等待实机反馈超时"); return; }
        if (!pipeReady) return;

        Vector3 raw = device.Read(true,out bool pressed,out Quaternion? orientation);
        bool held = pressed || Input.GetKey(KeyCode.Space);
        if (!orientation.HasValue) { LockPreview("Touch 姿态中断"); return; }
        var sample = gate.Observe(now,raw.x,raw.y,raw.z,25,engaged);
        if (sample==TouchPositionGate.Result.Jump || sample==TouchPositionGate.Result.TimedOut ||
            (engaged && sample!=TouchPositionGate.Result.Ready))
        { LockPreview("Touch 采样异常 "+sample); return; }
        if (!live || sample!=TouchPositionGate.Result.Ready) clutchReady = false;
        else if (!held) clutchReady = true;
        held &= clutchReady;
        if (held)
        {
            var q = orientation.Value;
            if (!guard.Observe(now,raw.x,raw.y,raw.z,q.x,q.y,q.z,q.w,pauseOnStill:true))
            { LockPreview(guard.Fault); return; }
        }
        Quaternion turn = Quaternion.identity;
        Vector3 displacement = Vector3.zero;
        if (held)
        {
            // Validate the unfiltered sample above. Process every valid Touch read
            // before the send gate, with no state carried between button presses.
            if (!engaged) followInput.Reset();
            followInput.Push(now,raw,orientation.Value);
            if (!engaged)
            {
                clutch++;
                followHand = followInput.Position;
                followHandStart = followInput.Rotation;
                Debug.Log($"[Zu7][FOLLOW] 按下 #{clutch} 起点 {liveTcp:F2} mm");
            }
            displacement = motionScale*MapVector(followInput.Position-followHand);
            turn = rotation.FollowDelta(followHandStart,followInput.Rotation);
        }
        else
        {
            if (engaged) Debug.Log("[Zu7][FOLLOW] 松键 · 请求暂停");
            followInput.Reset();
            guard.ClearHistory();
        }
        bool edge = held!=engaged;
        engaged = held;
        // Keep the target at the blade position at grip plus hand translation.
        // Re-anchoring it every frame would hide tip drift during a pure turn.
        if (live && tipMarker && tipMarker.gameObject.activeInHierarchy)
        {
            Vector3 tip = tipMarker.position;
            if (!held || edge || !tipShown)
                tipStartMm = RobotMm(robotBase.InverseTransformPoint(tip));
            tipGoalMm = tipStartMm + displacement;
            tipShown = true;
            int previousHead = trailHead;
            SampleTrail(tip);
            if (trailHead != previousHead) desiredTrail[trailHead] = World(tipGoalMm);
        }
        else
        {
            tipShown = false;
            trailCount = 0;
        }
        // Keep reading Touch every frame. Send clutch transitions immediately.
        if (followSequence!=0 && !edge && now-lastFollowSend<.008) return;
        lastFollowSend = now;
        byte[] header = alignmentSocket!=null ? AlignmentPacket(4) : null;
        long stamp = header==null ? DateTime.UtcNow.Ticks : BitConverter.ToInt64(header,13);
        string frame = string.Format(CultureInfo.InvariantCulture,
            "[{0},{1},{2},{3},{4:R},{5:R},{6:R},{7:R},{8:R},{9:R},{10:R}]",++followSequence,stamp,clutch,
            held?"true":"false",displacement.x,displacement.y,displacement.z,turn.x,turn.y,turn.z,turn.w);
        if (header!=null)
        {
            byte[] body = System.Text.Encoding.UTF8.GetBytes(frame);
            byte[] packet = new byte[header.Length+body.Length];
            header.CopyTo(packet,0);
            body.CopyTo(packet,header.Length);
            alignmentSocket.Send(packet,packet.Length);
        }
        else
        {
            helper.StandardInput.WriteLine(frame);
            helper.StandardInput.Flush();
        }
    }

    private void DrawFollow()
    {
        Camera cam = Camera.main;
        string overlay = "等待模型刀尖和关节反馈";
        if (tipShown && tipMarker && tipMarker.gameObject.activeInHierarchy && cam)
        {
            Vector3 tip = tipMarker.position;
            Vector3 tipMm = RobotMm(robotBase.InverseTransformPoint(tip));
            DrawTrail(cam,true);
            DrawTrail(cam);
            Marker(cam,World(tipGoalMm),true);
            Marker(cam,tip,false);
            overlay = $"橙 手柄目标 {tipGoalMm:F1}    青 模型刀尖 {tipMm:F1}    Δ {Vector3.Distance(tipGoalMm,tipMm):F2} mm";
        }
        string state = !clutchReady ? "松键等待实机反馈" : engaged ? "跟随中" : "已松键";
        GUI.Box(new Rect(8,84,Mathf.Min(680,Screen.width-16),68),
            $"刀尖为模型估算 · 控制器 TCP 待核对 · {state} · 笔键 / 空格跟随 · F4 或 Esc 退出并下使能\n"+
            $"{overlay}\n"+
            lastMonitor);
    }
}
