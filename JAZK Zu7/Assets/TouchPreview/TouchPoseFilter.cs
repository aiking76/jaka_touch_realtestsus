using System;
using System.IO;
using System.Text;
using UnityEngine;

// One Euro: derivative low-pass, then a speed-dependent cutoff. Vectors share
// one cutoff per domain. Rotation increments use the shortest arc in device space.
internal sealed class TouchPoseFilter
{
    private bool ready, lastHeld;
    private double previous;
    private Vector3 lastPosition, speed, angularSpeed;
    private Quaternion lastRotation;
    public Vector3 Position { get; private set; }
    public Quaternion Rotation { get; private set; }
    public void Reset() => ready = false;
    private static float Alpha(float hz, float dt) => 1f / (1f + 1f / (2f * Mathf.PI * hz * dt));
    internal static Vector3 RotationVector(Quaternion value)
    {
        if (value.w < 0) value = new Quaternion(-value.x,-value.y,-value.z,-value.w);
        Vector3 v = new Vector3(value.x,value.y,value.z);
        float length = v.magnitude;
        return v * (Mathf.Rad2Deg * (length < 1e-7f ? 2f : 2f*Mathf.Atan2(length,value.w)/length));
    }
    public void Push(double time, Vector3 p, Quaternion r, bool held, float posHz, float posBeta, float rotHz, float rotBeta)
    {
        float dt = (float)(time-previous);
        r = r.normalized;
        if (!ready || held != lastHeld || !(dt > 0 && dt <= .25f))
        {
            Position = p;
            Rotation = r;
            speed = angularSpeed = Vector3.zero;
        }
        else
        {
            float gain = Alpha(1.5f, dt);
            speed = Vector3.Lerp(speed,(p-lastPosition)/dt,gain);
            angularSpeed = Vector3.Lerp(angularSpeed,RotationVector(r*Quaternion.Inverse(lastRotation))/dt,gain);
            Position = Vector3.Lerp(Position,p,Alpha(Mathf.Max(.1f,posHz)+Mathf.Max(0,posBeta)*speed.magnitude,dt));
            Rotation = Quaternion.Slerp(Rotation,r,Alpha(Mathf.Max(.1f,rotHz)+Mathf.Max(0,rotBeta)*angularSpeed.magnitude,dt)).normalized;
        }
        lastHeld=held; previous=time; lastPosition=p; lastRotation=r; ready=true;
    }
}

// A short released-hand measurement. File I/O only at completion.
internal sealed class TouchStillCapture
{
    private struct Stats
    {
        public int count;
        private Vector3 mean;
        private double m2;
        public void Add(Vector3 v)
        {
            var d=v-mean;
            mean+=d/++count;
            m2+=Vector3.Dot(d,v-mean);
        }
        public double Rms => Math.Sqrt(Math.Max(0,m2/Math.Max(1,count)));
    }
    private Stats rawP, smoothP, rawR, smoothR;
    private double start, last;
    private Quaternion origin;
    private StringBuilder rows;
    public bool Active => rows!=null;
    public string Label { get; private set; } = "F9 静止采样 5 秒";
    public void Cancel(string text="采样已取消")
    {
        rows=null;
        Label=text;
    }
    public void Begin()
    {
        rawP=smoothP=rawR=smoothR=default;
        rows=new StringBuilder(128*1024);
        rows.AppendLine("elapsed_s,raw_x_mm,raw_y_mm,raw_z_mm,raw_qx,raw_qy,raw_qz,raw_qw,filtered_x_mm,filtered_y_mm,filtered_z_mm,filtered_qx,filtered_qy,filtered_qz,filtered_qw");
        Label="采样中 · 保持静止";
    }
    public void Sample(double t, Vector3 p, Quaternion r, TouchPoseFilter filter)
    {
        if (!Active) return;
        if (rawP.count==0) { start=t;origin=Quaternion.Inverse(r); }
        else if (t<=last || t-last>.25) { Cancel("采样中断，请重新采集");return; }
        last=t;
        var q=filter.Rotation;var v=filter.Position;
        rawP.Add(p);smoothP.Add(v);
        rawR.Add(TouchPoseFilter.RotationVector(r*origin));
        smoothR.Add(TouchPoseFilter.RotationVector(q*origin));
        rows.AppendLine(FormattableString.Invariant($"{t-start:F7},{p.x:R},{p.y:R},{p.z:R},{r.x:R},{r.y:R},{r.z:R},{r.w:R},{v.x:R},{v.y:R},{v.z:R},{q.x:R},{q.y:R},{q.z:R},{q.w:R}"));
        if(t-start<5.0) return;
        Label=$"静止 RMS {rawP.Rms:F3}→{smoothP.Rms:F3} mm  {rawR.Rms:F3}→{smoothR.Rms:F3}°";
        try
        {
#if UNITY_EDITOR
            string root=Path.GetDirectoryName(Application.dataPath);
#else
            string root=Application.persistentDataPath;
#endif
            string folder=Path.Combine(root,"TouchMeasurements");
            Directory.CreateDirectory(folder);
            string file=Path.Combine(folder,"Still_"+DateTime.Now.ToString("yyyyMMdd_HHmmss_fff")+".csv");
            File.WriteAllText(file,rows.ToString(),new UTF8Encoding(false));
            Debug.Log($"Touch {Label}  n={rawP.count}  {file}");
        }
        catch(Exception e){ Label="CSV 保存失败，详见 Console"; Debug.LogWarning(e.Message); }
        finally { rows=null; }
    }
}
