using System;
using System.Globalization;
using System.Net;
using System.Net.Sockets;
using System.Text;
using UnityEngine;

/// <summary>Receives read-only pose snapshots from ReadPose on this PC.</summary>
[DisallowMultipleComponent]
[RequireComponent(typeof(Zu7JointMapping))]
public sealed class Zu7PoseReceiver : MonoBehaviour
{
    private const int Port = 25077;
    // FeedbackOnly is the F5 alignment session. F4 and F11 use the normal mirror deadline.
    internal const int AlignmentGapMs = 5000;
    private const int MirrorGapMs = Zu7Guard.LiveTimeoutMs;
    private int GapMs => FeedbackOnly ? AlignmentGapMs : MirrorGapMs;
    private long TimeoutTicks => GapMs * TimeSpan.TicksPerMillisecond;
    // Sender and Unity are separate processes/clocks; never reject a packet for being
    // a few ms "in the future" just because time.time_ns() is ahead of DateTime.UtcNow.
    private const long ClockSkewTicks = 100 * TimeSpan.TicksPerMillisecond;
    private string rejectReason = "";
    private readonly byte[] buffer = new byte[1024];
    private readonly float[] candidate = new float[12];
    private readonly float[] pose = new float[12];
    private Socket socket;
    private Zu7JointMapping mapping;
    private long session;
    private long sequence;
    private long readTicks;
    private bool demo;
    private int packetCount;
    private double rateStart;
    private double rate;

    public bool HasSample => readTicks != 0;
    public bool Stale { get; private set; }
    public string Status { get; private set; }
    public long SessionId => session;
    internal long LiveReadTicks => readTicks;
    public bool IsDemo => HasSample && demo;

    public bool TryGetLiveTcpMm(out Vector3 tcpMm)
    {
        tcpMm = default;
        if (!isActiveAndEnabled || !HasSample || demo || Stale) return false;
        tcpMm = new Vector3(pose[6], pose[7], pose[8]);
        return true;
    }

    private void OnEnable()
    {
        openedAt = DateTime.UtcNow.Ticks;
        mapping = GetComponent<Zu7JointMapping>();
        session = sequence = readTicks = 0;
        Stale = false;
        Status = $"等待本机 UDP 127.0.0.1:{Port}";
        try
        {
            socket = new Socket(AddressFamily.InterNetwork, SocketType.Dgram, ProtocolType.Udp);
            socket.ExclusiveAddressUse = true;
            socket.Bind(new IPEndPoint(IPAddress.Loopback, Port));
            socket.Blocking = false;
        }
        catch (SocketException error)
        {
            Fail(error);
        }
    }

    private void OnDisable()
    {
        socket?.Dispose();
        socket = null;
    }

    private void Fail(SocketException error)
    {
        Debug.LogError($"Zu7 UDP 端口 {Port} 接收失败：{error.Message}。请检查是否重复运行接收端。", this);
        enabled = false;
    }

    internal Zu7Guard Monitor;
    internal bool FeedbackOnly;
    internal bool FreshForFollow => HasSample && !Stale &&
        DateTime.UtcNow.Ticks - readTicks < MirrorGapMs * TimeSpan.TicksPerMillisecond;
    internal bool CopyLiveAngles(float[] dest)
    {
        if (!TryGetLiveTcpMm(out _)) return false;
        Array.Copy(pose,dest,6);
        return true;
    }
    private double lastArrival;
    private long openedAt;
    private void Update()
    {
        // Keep the monotonic stall deadline. Validate queued frames before
        // evaluating the source age (ReceiveFrames and Guard.Frame).
        if (Monitor != null && HasSample && Time.realtimeSinceStartupAsDouble - lastArrival >= GapMs/1000.0)
            Monitor.Trip($"镜像断流 · 接收间隔 ≥{GapMs} ms");
        if (Monitor?.Fault == null) ReceiveFrames();
        if (Monitor?.Fault != null)
        {
            mapping.DiscardPendingPose();
            Stale = true;
            enabled = false;
        }
    }

    private void ReceiveFrames()
    {
        bool received = false;
        // Drain queued datagrams, but apply only the newest complete sample per frame.
        for (int i = 0; i < 64; i++)
        {
            try
            {
                if (!socket.Poll(0, SelectMode.SelectRead)) break;
                int size = socket.Receive(buffer);
                // A read begun before the socket opened may finish after binding.
                // Ignore this initial in-flight sample without publishing it.
                if (Monitor != null && !HasSample)
                {
                    string[] first = Encoding.ASCII.GetString(buffer,0,size).Split(',');
                    if (first.Length==17 && first[0]=="ZU7v1" && first[1]=="LIVE" &&
                        long.TryParse(first[4],out long start) && start<openedAt) continue;
                }
                if (!Accept(size))
                {
                    if (Monitor == null) continue;
                    Debug.LogWarning($"[Zu7] 镜像包被拒绝: {rejectReason}");
                    Monitor.Trip("数据包无效或过期");
                    return;
                }
                received = true;
            }
            catch (SocketException error)
            {
                if (Monitor == null && error.SocketErrorCode == SocketError.MessageSize) continue;
                if (error.SocketErrorCode == SocketError.WouldBlock) break;
                Fail(error);
                return;
            }
        }
        if (!HasSample) return;

        long age = DateTime.UtcNow.Ticks - readTicks;
        Stale = age < -ClockSkewTicks || age >= TimeoutTicks;
        if (age < 0) age = 0;
        if (Stale) Monitor?.Trip("镜像数据过期");
        string source = demo ? "DEMO 模拟" : "LIVE 实机只读";
        if (Stale)
        {
            Status = $"{source}  数据超时，保持最后姿态 #{sequence}";
            return;
        }
        if (received)
        {
            if (!FeedbackOnly) mapping.SetStreamAngles(pose);
            double elapsed = Time.realtimeSinceStartupAsDouble - rateStart;
            if (elapsed >= 1)
            {
                rate = packetCount / elapsed;
                rateStart = Time.realtimeSinceStartupAsDouble;
                packetCount = 0;
            }
        }

        Status = $"{source}  #{sequence}  接收 {rate:0.0} Hz  数据年龄 {age / TimeSpan.TicksPerMillisecond} ms";
        if (!demo)
            Status += $"\nTCP (mm)   X {pose[6]:F2}   Y {pose[7]:F2}   Z {pose[8]:F2}" +
                      $"\nRPY (rad)   {pose[9]:F3}   {pose[10]:F3}   {pose[11]:F3}";
    }

    private bool Accept(int size)
    {
        // ZU7v1, source, session UTC ticks, sequence, PC read-start UTC ticks,
        // six joint angles (deg), TCP XYZ (mm) and RPY (rad). Demo leaves TCP blank.
        string[] fields = Encoding.ASCII.GetString(buffer, 0, size).Split(',');
        if (fields.Length != 17 || fields[0] != "ZU7v1")
            return Reject($"字段数={fields.Length} 头={(fields.Length > 0 ? fields[0] : "")}");
        bool isDemo = fields[1] == "DEMO";
        if (!isDemo && fields[1] != "LIVE") return Reject("source=" + fields[1]);
        if (!long.TryParse(fields[2], out long id) || id <= 0 || id < session ||
            !long.TryParse(fields[3], out long seq) || seq <= 0 ||
            !long.TryParse(fields[4], out long ticks) || ticks < id)
            return Reject($"字段解析失败 id={fields[2]} seq={fields[3]} ticks={fields[4]}");

        long now = DateTime.UtcNow.Ticks;
        long age = now - ticks;
        if (age < -ClockSkewTicks || age >= TimeoutTicks)
            return Reject($"时间戳年龄异常 age={age / TimeSpan.TicksPerMillisecond}ms");
        if (id == session && (seq <= sequence || ticks < readTicks || isDemo != demo))
            return Reject($"seq/ticks不连续 seq={seq} lastSeq={sequence} ticks={ticks} lastTicks={readTicks} demo={isDemo}/{demo}");
        int count = isDemo ? 6 : 12;
        for (int i = 0; i < count; i++)
        {
            if (!float.TryParse(fields[5 + i], NumberStyles.Float, CultureInfo.InvariantCulture, out float value) ||
                float.IsNaN(value) || float.IsInfinity(value))
                return Reject($"数值无效 index={i}");
            candidate[i] = value;
        }

        if (Monitor != null)
        {
            if (isDemo || ticks < openedAt || !Monitor.Frame(session, sequence, readTicks, id, seq, ticks,
                    now, pose, candidate, GapMs)) return Reject($"monitor拒绝 fault={Monitor.Fault} ticks<openedAt={ticks < openedAt}");
            if (!Monitor.VerifiedMirrorInput(candidate)) return Reject($"输入校验失败 fault={Monitor.Fault}");
            if (mapping.ValidationError() != null) return Monitor.Trip("关节绑定错误");
            for (int i=0; i<6; i++)
            {
                var joint = mapping.joints[i];
                joint.inputDegrees = candidate[i];
                if (joint.Limit(joint.MappedDegrees) != joint.MappedDegrees)
                    return Monitor.Trip($"J{i+1} 超出模型范围");
            }
            lastArrival = Time.realtimeSinceStartupAsDouble;
        }
        if (session != id || Stale)
        {
            rateStart = Time.realtimeSinceStartupAsDouble;
            packetCount = 0;
            rate = 0;
        }
        Array.Copy(candidate, pose, count);
        demo = isDemo;
        session = id;
        sequence = seq;
        readTicks = ticks;
        packetCount++;
        return true;
    }

    private bool Reject(string reason)
    {
        rejectReason = reason;
        return false;
    }

    private void OnGUI()
    {
        GUI.Box(new Rect(8, 8, Mathf.Min(410, Screen.width - 16), HasSample && !demo && !Stale ? 68 : 30), Status);
    }
}
