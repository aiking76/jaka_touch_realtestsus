using System;
using System.IO;
using System.Collections.Generic;
using UnityEngine;
using Joint = Zu7JointMapping.Joint;
using Result = Zu7IkSolver.Result;

// Pure numerical A/B. Never call a device, set a drive or apply a pose to the scene.
internal sealed class Zu7Replay
{
    [Serializable] internal struct Frame
    {
        public double t;
        public Vector3 mm;
        public Quaternion hand, mapped;
    }
    [Serializable] internal class Take
    {
        public float[] seed = new float[6];
        public Vector3 offset, x, y, z;
        public Vector4 filter;
        public float dt, speed;
        public double release;
        public List<Frame> frames = new List<Frame>();
        public Vector3 Move(Vector3 d) => x*d.x + y*d.y + z*d.z;
    }

    private static string Folder => Path.GetFullPath(Path.Combine(Application.dataPath,"../Logs/TouchReplay"));
    private Take take;
    private double start;
    public bool Armed { get; private set; }
    public bool Started => take != null;
    public string Status { get; private set; } = "同轨迹对比 · 模式 6";
    public void Cancel()
    {
        if (Armed) Status = "已取消";
        Armed = false;
        take = null;
    }
    public void Toggle(bool ready)
    {
        if (Armed) { Cancel(); return; }
        Armed = ready;
        Status = ready ? "按住空格或笔键，松开自动比较（≤30 秒）" : "松开按键，选 6，等就绪";
    }
    private void Fail(Exception ex)
    {
        Cancel();
        Status = "未完成 · " + ex.Message;
        Debug.LogWarning("Touch A/B " + ex.Message);
    }
    public void Sample(double now, bool held, Vector3 mm, Quaternion hand, Zu7TouchRotation mapping,
        Joint[] joints, Vector3 offset, float speed, Vector4 filter, Vector3 x, Vector3 y, Vector3 z)
    {
        try
        {
            if (take == null)
            {
                start = now;
                take = new Take { offset=offset, speed=speed, dt=Time.fixedDeltaTime, filter=filter, x=x,y=y,z=z };
                for (int i=0;i<6;i++) take.seed[i]=joints[i].body.jointPosition[0];
            }
            double t=now-start;
            if (t>30 || take.frames.Count>=50000) throw new Exception("请缩短到 30 秒内");
            if (held)
            {
                take.frames.Add(new Frame {t=t,mm=mm,hand=hand,mapped=mapping.MapOrientation(hand)});
                Status="录制中 · 松开自动比较";
                return;
            }
            Take done=take;
            Cancel();
            done.release=t;
            if (t<.5 || done.frames.Count<3) throw new Exception("请至少录 0.5 秒");
            Directory.CreateDirectory(Folder);
            string file=Path.Combine(Folder,Stamp()+"_raw.json");
            File.WriteAllText(file,JsonUtility.ToJson(done));
            Analyse(file,joints);
        }
        catch(Exception ex) { Fail(ex); }
    }
    private static string Stamp() => DateTime.Now.ToString("yyyyMMdd_HHmmss_fff");
    public void Repeat(Joint[] joints)
    {
        try
        {
            if (!Directory.Exists(Folder)) throw new Exception("请先用 F6 录制");
            string[] files=Directory.GetFiles(Folder,"*_raw.json");
            if (files.Length==0) throw new Exception("请先用 F6 录制");
            Array.Sort(files,StringComparer.Ordinal);
            Analyse(files[files.Length-1],joints);
        }
        catch(Exception ex) { Fail(ex); }
    }
    private void Analyse(string file,Joint[] joints)
    {
        string path=Path.Combine(Folder,Stamp()+"_AB");
        Take data=JsonUtility.FromJson<Take>(File.ReadAllText(file));
        string report=Run(data,joints,path+".csv",out string label);
        File.WriteAllText(path+".txt",Path.GetFileName(file)+"\n"+report);
        Status=label;
        Debug.Log(report+"\n"+path+".txt");
    }

    private static float Angle(Quaternion a,Quaternion b) =>
        TouchPoseFilter.RotationVector(a*Quaternion.Inverse(b)).magnitude;
    private sealed class Branch
    {
        readonly Zu7IkSolver solver=new Zu7IkSolver();
        readonly float[] q, output=new float[6], peak=new float[6];
        readonly List<float> error=new List<float>(), angle=new List<float>(), own=new List<float>();
        readonly List<Vector3> path=new List<Vector3>(), reference=new List<Vector3>();
        // A single time shift is descriptive only. Evaluate identical support at each shift.
        string Timing(float dt)
        {
            int skip=Mathf.CeilToInt(.2f/dt)+1;
            float span=0, rough=0;
            for(int i=2;i<path.Count;i++)
            {
                rough+=(path[i]-2*path[i-1]+path[i-2]).sqrMagnitude;
                span=Mathf.Max(span,(reference[i]-reference[0]).magnitude);
            }
            string text=$"刀尖二阶差分 RMS {1000*Mathf.Sqrt(rough/(path.Count-2)):F4} mm/步²";
            if(span<.001f || path.Count<=skip+2) return text+"，位移或时长不足以估计滞后\n";
            double best=double.PositiveInfinity, zero=0;
            int lag=0;
            for(int ms=0;ms<=200;ms++)
            {
                double sum=0;
                float shift=.001f*ms/dt;
                for(int i=skip;i<path.Count;i++)
                {
                    float f=i-shift;
                    int j=(int)f;
                    var p=Vector3.Lerp(reference[j],reference[Mathf.Min(j+1,i)],f-j);
                    sum+=(path[i]-p).sqrMagnitude;
                }
                if(ms==0) zero=sum;
                if(sum<best){ best=sum; lag=ms; }
            }
            double Rms(double v)=>1000*Math.Sqrt(v/(path.Count-skip));
            return text+$"，最佳平移 {lag} ms{(lag==200?"（搜索上界）":"")}，同期 → 对齐 RMS {Rms(zero):F3} → {Rms(best):F3} mm\n";
        }
        public Pose pose;
        public int limited, failed, boundary;
        public float p95;
        public Branch(Take d,Joint[] joints)
        {
            q=(float[])d.seed.Clone();
            pose=solver.ReplayPose(joints,d.offset,q);
        }
        public Result Step(Take d,Joint[] joints,Pose goal,Pose raw)
        {
            Result result=Result.Solved;
            if (Vector3.Distance(goal.position,pose.position)>=.00002f ||
                Zu7IkSolver.RotationError(goal.rotation,pose.rotation).magnitude>=.0001f)
            {
                result=solver.Solve(joints,pose,goal,d.offset,d.speed*d.dt,output,false,false,out bool wrist,q);
                if (result==Result.Mismatch) throw new Exception("模型不匹配");
                if (result==Result.RateLimited) limited++;
                if (result==Result.WristLimit) boundary++;
                if (result==Result.NoSolution) failed++;
                else
                {
                    for(int i=wrist?5:0;i<6;i++)
                    {
                        Joint copy=joints[i];
                        copy.inputDegrees=output[i];
                        float next=copy.Limit(copy.MappedDegrees)*Mathf.Deg2Rad;
                        float speed=Mathf.Abs(next-q[i])*Mathf.Rad2Deg/d.dt;
                        if (!(speed<=d.speed+.02f)) throw new Exception("回放步长越界");
                        peak[i]=Mathf.Max(peak[i],speed);
                        q[i]=next;
                    }
                    pose=solver.ReplayPose(joints,d.offset,q);
                }
            }
            path.Add(pose.position);
            reference.Add(raw.position);
            error.Add(1000*Vector3.Distance(raw.position,pose.position));
            angle.Add(Angle(raw.rotation,pose.rotation));
            own.Add(1000*Vector3.Distance(goal.position,pose.position));
            return result;
        }
        public string Summary(string name,float dt)
        {
            float end=error[error.Count-1];
            p95=P95(error);
            return $"{name}  对原目标 P95 {p95:F3} mm / {P95(angle):F3}°，对自身目标 P95 {P95(own):F3} mm，末步对原目标 {end:F3} mm\n"+
                $"限速或分步 {limited}/{error.Count}，无解 {failed}，J6 边界 {boundary}。各轴峰值 °/s  "+
                string.Join("  ",Array.ConvertAll(peak,v=>v.ToString("F2")))+"\n"+Timing(dt);
        }
    }
    private static float P95(List<float> list)
    {
        list.Sort();
        return list[Mathf.CeilToInt(.95f*list.Count)-1];
    }
    private static string XYZ(Vector3 p) => FormattableString.Invariant($"{p.x*1000:F5},{p.y*1000:F5},{p.z*1000:F5}");
    internal static string Run(Take d,Joint[] joints,string csv,out string label)
    {
        if (!(d.dt>=.001f && d.dt<=.1f && d.speed>=5 && d.speed<=Zu7TouchIK.MaxPreviewSpeed && d.release>=.5 && d.release<=30)
            || d.frames.Count<3 || d.frames[0].t!=0 || d.seed.Length!=6) throw new Exception("录制参数异常");
        double last=-1;
        foreach(var f in d.frames)
        {
            if (!(f.t>last && f.t<d.release && (last<0 || f.t-last<=.25) &&
                f.mm.sqrMagnitude<float.PositiveInfinity && Mathf.Abs(Quaternion.Dot(f.mapped,f.mapped)-1)<.001f))
                throw new Exception("采样缺失或异常");
            last=f.t;
        }
        if(d.release-last>.25) throw new Exception("松开前采样中断");
        var a=new Branch(d,joints);
        var b=new Branch(d,joints);
        var filter=new TouchPoseFilter();
        var diff=new List<float>();
        var turns=new List<float>();
        Vector3 origin=a.pose.position, initial=d.frames[0].mm;
        Vector4 k=d.filter;
        int index=0;
        Frame sample=default;
        // Use every device sample, then hold latest at each fixed tick. No catch-up after release.
        using(var writer=new StreamWriter(csv))
        {
            writer.WriteLine("s,rawUXmm,rawUYmm,rawUZmm,filteredUXmm,filteredUYmm,filteredUZmm,aUXmm,aUYmm,aUZmm,bUXmm,bUYmm,bUZmm,aRawDeg,bRawDeg,aStatus,bStatus");
            for(int tick=1;tick*(double)d.dt+1e-6<d.release;tick++)
            {
                double t=tick*(double)d.dt;
                while(index<d.frames.Count && d.frames[index].t<=t)
                {
                    sample=d.frames[index++];
                    // Combined mode maps rotation by a fixed isometry, preserving angles and SLERP.
                    filter.Push(sample.t,sample.mm,sample.mapped,true,k.x,k.y,k.z,k.w);
                }
                Pose raw=new Pose(origin+d.Move(sample.mm-initial),sample.mapped);
                Pose smooth=new Pose(origin+d.Move(filter.Position-initial),filter.Rotation);
                var ra=a.Step(d,joints,raw,raw);
                var rb=b.Step(d,joints,smooth,raw);
                diff.Add(1000*Vector3.Distance(raw.position,smooth.position));
                turns.Add(Angle(raw.rotation,smooth.rotation));
                writer.WriteLine(FormattableString.Invariant($"{t:F6},{XYZ(raw.position)},{XYZ(smooth.position)},{XYZ(a.pose.position)},{XYZ(b.pose.position)},{Angle(a.pose.rotation,raw.rotation):F5},{Angle(b.pose.rotation,raw.rotation):F5},{ra},{rb}"));
            }
        }
        string report=$"同输入 · 离线运动学 · {d.release:F3}s · {d.dt*1000:F2} ms/步 · {d.speed:F1}°/s · TCP {d.offset.magnitude*1000:F2} mm\n"+
            $"One Euro {k:F3}。滤波前后目标差 P95 {P95(diff):F3} mm / {P95(turns):F3}°\n"+
            a.Summary("A 关",d.dt)+b.Summary("B 开",d.dt)+
            "CSV 坐标为 Unity 基座轴。时间平移在 0–200 ms 内拟合，波动包含真实加速。按输入时间重采样，松开即截断。同期误差含滞后，不代表几何精度或实机延迟。";
        label=$"P95 mm  关 {a.p95:F2}  开 {b.p95:F2}  |  异常步 {a.failed+a.boundary}/{b.failed+b.boundary} · Logs/TouchReplay";
        return report;
    }
}

