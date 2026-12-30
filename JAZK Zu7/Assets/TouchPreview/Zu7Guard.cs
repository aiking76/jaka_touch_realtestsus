using System;

// Offline diagnostic thresholds only. No motion output or safety-rated stop.
internal sealed class Zu7Guard
{
    internal const float WristRange = 360f;
    internal const int LiveTimeoutMs = 1000;
    internal const double LiveTimeoutSeconds = LiveTimeoutMs/1000.0;
    // Unity mirror diagnostic for J1..J6, independent of tool and controller settings.
    internal const double MirrorJointSpeedDegS = 150.0;

    // Continuous absolute joint readings; never wrap measured feedback.
    internal static bool ShortStep(float start, float previous, float next)
        => Math.Abs(next-previous)<=.501f && Math.Abs(next-start)<=180f;

    internal static float WristMargin(float angle, float lower, float upper)
        => Math.Min(angle-Math.Max(-WristRange,lower),Math.Min(WristRange,upper)-angle);

    internal string Fault { get; private set; }
    internal bool Trip(string reason) { Fault = Fault ?? reason; return false; }
    internal bool Reset(bool confirmed, bool released)
    {
        if (!confirmed || !released) return false;
        ClearHistory();
        Fault = null;
        return true;
    }
    internal bool Touch(double dt, double mm, double angle, bool held)
    {
        if (Fault != null) return false;
        if (!held) { ClearHistory(); return false; }
        if (!(dt > 0 && dt < LiveTimeoutSeconds)) return Trip("Touch 采样中断");
        if (!(mm >= 0 && mm <= 25)) return Trip("位置突跳");
        if (!(angle >= 0 && angle <= 20)) return Trip("姿态突跳或无效");
        return true;
    }
    // Unfiltered device coordinates. Compare time windows, not adjacent render frames.
    private struct Point
    {
        public double t,x,y,z,qx,qy,qz,qw;
        public double Distance(Point b) => Norm(x-b.x,y-b.y,z-b.z);
        public double Angle(Point b)
        {
            double dot = Math.Abs(qx*b.qx+qy*b.qy+qz*b.qz+qw*b.qw);
            return 360 / Math.PI * Math.Acos(Math.Min(1,dot));
        }
        public bool Same(Point b) => x==b.x && y==b.y && z==b.z &&
            qx==b.qx && qy==b.qy && qz==b.qz && qw==b.qw;
    }
    private static double Norm(double x,double y,double z) => Math.Sqrt(x*x+y*y+z*z);
    private readonly Point[] history = new Point[128];
    private int head,count;
    private Point last;
    private double changed;
    internal bool Still { get; private set; }
    internal void ClearHistory() { head=count=0; Still=false; }
    private bool Before(double time, out Point point)
    {
        for (int i=1;i<=count;i++)
        {
            point=history[(head+history.Length-i)%history.Length];
            if (point.t<=time) return true;
        }
        point=default;
        return false;
    }

    internal bool Observe(double t,double x,double y,double z,double qx,double qy,double qz,double qw, bool pauseOnStill=false)
    {
        if (Fault!=null) return false;
        double n=Math.Sqrt(qx*qx+qy*qy+qz*qz+qw*qw);
        if (!(n>.99 && n<1.01) || double.IsNaN(t) || double.IsInfinity(t) ||
            !(Norm(x,y,z)<2000)) return Trip("原始位姿无效");
        var p=new Point { t=t,x=x,y=y,z=z,qx=qx/n,qy=qy/n,qz=qz/n,qw=qw/n };
        if (count>0 && !Touch(t-last.t,p.Distance(last),p.Angle(last),true)) return false;
        // HapticsDirect has no source frame ID. Repetition alone cannot prove a disconnect.
        if (count==0 || !p.Same(last)) changed=t;
        Still = t-changed>=LiveTimeoutSeconds;
        if (Still && !pauseOnStill) return Trip("原始位姿持续不变，疑似断流");
        last=p;
        if (Before(t-.020,out Point a))
        {
            double dt=t-a.t;
            if (p.Distance(a)>(10.0/.020)*dt + 1e-8) return Trip("笔尖速度过大");
            if (p.Angle(a)>(10.0/.020)*dt + 1e-8) return Trip("笔杆角速度过大");
            if (Before(a.t-.020,out Point b))
            {
                double prev=a.t-b.t;
                double dv=Norm((p.x-a.x)/dt-(a.x-b.x)/prev,
                               (p.y-a.y)/dt-(a.y-b.y)/prev,
                               (p.z-a.z)/dt-(a.z-b.z)/prev);
                if (2*dv/(dt+prev)>6500) return Trip("笔尖突然加速");
            }
        }
        if (Before(t-.080,out Point start) && t-start.t<=.100)
        {
            double window=t-start.t;
            if (p.Distance(start)>(30.0/.080)*window + 1e-8 || p.Angle(start)>(25.0/.080)*window + 1e-8)
                return Trip("短时位移或转角过大");
        }
        if (count==0 || t-history[(head+history.Length-1)%history.Length].t>=.001)
        {
            history[head]=p;
            head=(head+1)%history.Length;
            count=Math.Min(history.Length,count+1);
        }
        return true;
    }

    // All-zero telemetry can also be a genuine zero pose. Require independent verification.
    internal bool VerifiedMirrorInput(float[] data)
    {
        if (Fault!=null) return false;
        for (int i=0; i<6; i++) if (data[i]!=0) return true;
        return Trip("六轴全零，姿态未核实 · 请核对本体电源与示教器");
    }
    internal bool Frame(long session, long seq, long ticks, long id, long next, long stamp,
                        long now, float[] prior, float[] data, int gapMs=LiveTimeoutMs)
    {
        if (Fault != null) return false;
        long nowTicks = TimeSpan.TicksPerMillisecond * 100;
        if (id <= 0 || next <= 0 || stamp < id || stamp > now + nowTicks ||
            now - stamp >= TimeSpan.TicksPerMillisecond * gapMs) return Trip("数据过期");
        double dt = (stamp - ticks) / (double)TimeSpan.TicksPerSecond;
        if (session != 0 && (session != id || next != seq + 1 || dt <= 0 || dt >= gapMs/1000.0))
            return Trip("会话变化、丢帧或时间异常");
        for (int i=0; i<12; i++)
        {
            float v = data[i];
            if (float.IsNaN(v) || float.IsInfinity(v)) return Trip("无效数据");
            if (i >= 6) continue;
            double min = i == 1 || i == 3 ? -85 : i == 2 ? -175 : i == 5 ? -WristRange : -360;
            double max = min == -85 ? 265 : -min;
            if (v < min || v > max) return Trip($"J{i+1} 越界 {v:F2}°");
            double travel = Math.Abs((double)v - prior[i]);
            if (session != 0 && travel > MirrorJointSpeedDegS * dt + .0001)
                return Trip($"J{i+1} 采样角速度超过 {MirrorJointSpeedDegS:g}°/s，" +
                    $"{travel/dt:F2}°/s，{prior[i]:F4}° → {v:F4}°，{dt*1000:F3} ms，镜像 #{seq} → #{next}");
        }
        return true;
    }
}
