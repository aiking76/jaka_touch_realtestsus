using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using UnityEngine;

// One sample per Unity read. No command transport, IK, or device output.
internal sealed class TouchInputGuide
{
    // Zero seconds means wait for the action. Holds start on the observed action.
    private static readonly (string id, int seconds, string hint)[] Steps = {
        ("ready",      2, "松开笔键，手放在舒适的中间位置"),
        ("free",       5, "松键，笔尖和笔杆都保持不动"),
        ("press",      0, "按住笔键 1，接下来一直按住"),
        ("held",       5, "保持按键，手自然静止"),
        ("slide",      0, "向你自己的右边平移 20 mm，尽量不转笔"),
        ("slide_stop", 5, "停在这里，不要修正位置"),
        ("back",       0, "沿原路向左平移，回到起点"),
        ("back_stop",  4, "保持静止，下一段会自动重设笔姿零点"),
        ("tilt",       0, "固定笔尖，笔杆上端向你的右边倾 15°"),
        ("tilt_stop",  5, "保持这个角度，不要回正"),
        ("upright",    0, "沿原路回到倾笔前的姿态"),
        ("turn_stop",  5, "按住笔键，保持不动"),
        ("release",    0, "请真正松开笔键 1，笔留在手里"),
        ("released",   5, "松键静止，等待保存")
    };
    private struct Frame
    {
        public double t, readMs;
        public int step, frame;
        public bool pen, space, valid;
        public Vector3 pos, mapped;
        public Quaternion rot, turn;
        public float targetX, targetAngle, along, offAxis;
        public Vector3 direction;
        public double phaseTime;
    }
    private readonly List<Frame> rows = new List<Frame>(48000);
    private double start;
    private Vector3 origin;
    private Quaternion neutral;
    private Quaternion tiltZero;
    private Vector3 slideZero, direction;
    private int phase;
    private double phaseStart, insideSince=-1;
    private bool Qualified(bool ok, double t, double seconds)
    {
        if (!ok) { insideSince=-1; return false; }
        if (insideSince<0) insideSince=t;
        return t-insideSince>=seconds;
    }

    // These signed projections affect only the offline guide. The robot mapping
    // and the common recording origin stay unchanged throughout the capture.
    private bool Advance(ref Frame f)
    {
        double t=f.t;
        bool keyed=f.valid && !f.space && (phase>=2 && phase<=11 ? f.pen : !f.pen);
        bool angular=phase>=8;
        Vector3 v=angular && f.valid
            ? TouchPoseFilter.RotationVector(f.rot*Quaternion.Inverse(tiltZero))
            : f.pos-slideZero;
        if ((phase==4 || phase==8) && keyed && direction==Vector3.zero && v.magnitude>=4f)
            direction=v.normalized;
        f.along=Vector3.Dot(v,direction);
        f.offAxis=(v-f.along*direction).magnitude;
        f.direction=direction;
        f.step=phase;
        f.targetX=phase==4 || phase==5 ? 20f : 0;
        f.targetAngle=phase==8 || phase==9 ? 15f : 0;
        if (!keyed && Steps[phase].seconds>0) phaseStart=t;
        f.phaseTime=t-phaseStart;
        bool next;
        if (phase==2 || phase==12)
            next=Qualified(keyed,t,.15);
        else if (Steps[phase].seconds==0)
        {
            float target=angular ? f.targetAngle : f.targetX;
            next=Qualified(keyed && direction!=Vector3.zero && Mathf.Abs(f.along-target)<=2f,t,.18);
            // Keep a difficult return from trapping the operator. Never skip a key edge.
            if (keyed && direction!=Vector3.zero && Input.GetKeyDown(KeyCode.Return)) next=true;
        }
        else next=keyed && f.phaseTime>=Steps[phase].seconds;
        if (!next) return false;
        phase++;
        insideSince=-1;
        phaseStart=t;
        if (phase==4) { slideZero=f.pos; direction=Vector3.zero; }
        if (phase==8) { tiltZero=f.rot; direction=Vector3.zero; }
        return phase==Steps.Length;
    }
    private bool saved;
    private GUIStyle heading, caption, detail;
    private static readonly Color GuideColor = new Color(1f,.75f,.32f);
    private static readonly Color HandColor = new Color(.32f,.91f,.86f);

    public bool Read(Zu7TouchDevice device, Zu7TouchRotation mapping, Zu7TouchPreview preview, float scale)
    {
        double now=Time.realtimeSinceStartupAsDouble;
        var pos=device.Read(true,out bool pressed,out Quaternion? attitude);
        double cost=(Time.realtimeSinceStartupAsDouble-now)*1000;
        if (rows.Count==0)
        {
            if (!attitude.HasValue) throw new InvalidOperationException("Touch 姿态未就绪，请稍后重试");
            start=now;
            origin=slideZero=pos;
            neutral=tiltZero=attitude.Value.normalized;
        }
        double t=now-start;
        var q=attitude.HasValue ? attitude.Value.normalized : default;
        // A single common reference also retains the displacement due to pressing the button.
        var frame=new Frame {
            t=t, readMs=cost, step=phase, frame=Time.frameCount, pen=pressed,
            space=Input.GetKey(KeyCode.Space), valid=attitude.HasValue, pos=pos, rot=q,
            mapped=scale*preview.MapVector(pos-origin),
            turn=attitude.HasValue ? mapping.FollowDelta(neutral,q) : default
        };
        bool done=Advance(ref frame);
        rows.Add(frame);
        return done;
    }

    // Match the analyser's 0.8 s settling interval. Don't score incomplete holds.
    private string Noise(int phase)
    {
        Vector3 mean=default,angles=default;
        Quaternion inverse=default;
        double pos2=0,rot2=0,last=0,begin=-1;
        int n=0;
        foreach (var f in rows)
        {
            if (f.step!=phase) continue;
            if (begin<0) begin=f.t;
            if (f.t-begin<.8) continue;
            if (!f.valid || f.pen!=(phase==3) || f.space ||
                (n>0 && (f.t<=last || f.t-last>.08))) return "请查看分段数据";
            if (n==0) inverse=Quaternion.Inverse(f.rot);
            last=f.t;
            n++;
            var v=TouchPoseFilter.RotationVector(f.rot*inverse);
            var dp=f.pos-mean; var dr=v-angles;
            mean+=dp/n; angles+=dr/n;
            pos2+=Vector3.Dot(dp,f.pos-mean);
            rot2+=Vector3.Dot(dr,v-angles);
        }
        if (n<2 || last-begin<1.8) return "样本不足";
        return $"{Math.Sqrt(Math.Max(0,pos2/n)):F3} mm / {Math.Sqrt(Math.Max(0,rot2/n)):F3}°";
    }

    public string Save(bool complete)
    {
        if (saved || rows.Count==0) return "未采集到数据";
        try
        {
#if UNITY_EDITOR
            string root=Path.GetDirectoryName(Application.dataPath);
#else
            string root=Application.persistentDataPath;
#endif
            string folder=Path.Combine(root,"TouchMeasurements");
            Directory.CreateDirectory(folder);
            string file=Path.Combine(folder,"Guide_"+DateTime.Now.ToString("yyyyMMdd_HHmmss_fff")+
                (complete ? "_full.csv" : "_partial.csv"));
            // Defer all formatting and I/O until recording is over.
            using (var output=new StreamWriter(new FileStream(file,FileMode.CreateNew,FileAccess.Write),new UTF8Encoding(false)))
            {
                output.WriteLine("elapsed_s,phase,unity_frame,read_ms,pen,space,valid,raw_x_mm,raw_y_mm,raw_z_mm,raw_qx,raw_qy,raw_qz,raw_qw,mapped_x_mm,mapped_y_mm,mapped_z_mm,turn_qx,turn_qy,turn_qz,turn_qw,guide_x_mm,guide_angle_deg,local_signed,off_axis,axis_x,axis_y,axis_z,phase_s,stream_x_mm,stream_y_mm,stream_z_mm,stream_qx,stream_qy,stream_qz,stream_qw");
                // Apply the causal candidate on the recorded clock, after capture only.
                // Raw values, calibration and phase decisions never depend on its output.
                var stream=new TouchStreamFilter();
                bool wasHeld=false;
                foreach (var f in rows)
                {
                    var p=f.pos;var q=f.rot;var m=f.mapped;var r=f.turn;
                    bool held=f.pen || f.space;
                    if (!f.valid || held!=wasHeld) stream.Reset();
                    if (f.valid) stream.Push(f.t,p,q);
                    wasHeld=held;
                    var a=f.valid ? stream.Position : p;
                    var b=f.valid ? stream.Rotation : q;
                    output.WriteLine(FormattableString.Invariant($"{f.t:F8},{Steps[f.step].id},{f.frame},{f.readMs:F5},{(f.pen?1:0)},{(f.space?1:0)},{(f.valid?1:0)},{p.x:R},{p.y:R},{p.z:R},{q.x:R},{q.y:R},{q.z:R},{q.w:R},{m.x:R},{m.y:R},{m.z:R},{r.x:R},{r.y:R},{r.z:R},{r.w:R},{f.targetX:R},{f.targetAngle:R},{f.along:R},{f.offAxis:R},{f.direction.x:R},{f.direction.y:R},{f.direction.z:R},{f.phaseTime:F6},{a.x:R},{a.y:R},{a.z:R},{b.x:R},{b.y:R},{b.z:R},{b.w:R}"));
                }
            }
            saved=true;
            Debug.Log($"[Touch] 只采笔 · {rows.Count} 帧 · {file}");
            return (complete ? $"RMS  松键 {Noise(1)}    按键 {Noise(3)}" : "部分记录已保存")+
                "\nTouchMeasurements/"+Path.GetFileName(file);
        }
        catch (Exception ex)
        {
            Debug.LogException(ex);
            return "采集文件保存失败 · 详见 Console";
        }
    }

    private static void Block(Rect rect, Color color)
    {
        Color old=GUI.color;
        GUI.color=color;
        GUI.DrawTexture(rect,Texture2D.whiteTexture);
        GUI.color=old;
    }
    private static GUIStyle Style(int pixels, Color color) => new GUIStyle(GUI.skin.label) {
        alignment=TextAnchor.MiddleCenter, fontSize=pixels, normal={textColor=color}
    };
    public void Draw()
    {
        if (rows.Count==0) return;
        var f=rows[rows.Count-1];
        var step=Steps[f.step];
        if (heading==null)
        {
            heading=Style(24,Color.white);
            caption=Style(16,HandColor);
            detail=Style(15,Color.white);
        }
        int oldDepth=GUI.depth;
        Matrix4x4 old=GUI.matrix;
        float scale=Mathf.Min(1f,(Screen.width-12)/660f,(Screen.height-12)/260f);
        GUI.depth=-150;
        GUI.matrix=Matrix4x4.TRS(new Vector3((Screen.width-660*scale)/2,(Screen.height-260*scale)/2,0),
            Quaternion.identity,new Vector3(scale,scale,1));
        Block(new Rect(0,0,660,260),new Color(.055f,.095f,.13f,.98f));
        float progress=step.seconds==0 ? 0 : Mathf.Clamp01((float)f.phaseTime/step.seconds);
        Block(new Rect(0,0,660*(f.step+progress)/Steps.Length,5),HandColor);
        string clock=step.seconds==0 ? "等你完成动作" : $"本段剩 {Math.Ceiling(Math.Max(0,step.seconds-f.phaseTime))} 秒";
        GUI.Label(new Rect(12,15,636,26),$"仅采集 Touch   ·   {f.step+1} / {Steps.Length}   ·   {clock}",caption);
        bool wrong=f.space || (f.step>=3 && f.step<=11 && !f.pen) || ((f.step<2 || f.step==13) && f.pen);
        bool move=f.step==4 || f.step==6 || f.step==8 || f.step==10;
        bool angular=f.step>=8;
        float desired=angular ? f.targetAngle : f.targetX;
        string unit=angular ? "°" : " mm";
        bool learned=f.direction!=Vector3.zero;
        float remaining=desired-f.along;
        string instruction=step.hint;
        if (move && learned)
        {
            string side=remaining>0 ? "右" : "左";
            instruction=Mathf.Abs(remaining)<=2 ? "已到目标，停住即可" :
                $"向{side}{(angular?"倾笔":"平移")} {Mathf.Abs(remaining):F1}{unit}  {(remaining>0?"→":"←")}";
        }
        if (wrong) instruction=f.space ? "请松开空格，仅使用笔键 1" : f.pen ? "请松开笔键 1" : "请继续按住笔键 1";
        if (!f.valid) instruction="等待有效笔姿";
        GUI.Label(new Rect(8,48,644,40),instruction,heading);
        if (move && f.valid)
        {
            float X(float value) => 58+544*Mathf.InverseLerp(-25,25,value);
            Block(new Rect(58,125,544,3),Color.gray);
            Block(new Rect(X(desired)-3,106,6,40),GuideColor);
            Block(new Rect(X(f.along)-7,120,14,14),HandColor);
            GUI.Label(new Rect(8,151,644,28),learned ?
                $"橙线 目标 {desired:F1}{unit}    青块 {f.along:+0.0;-0.0;0.0}{unit}    轴外偏差 {f.offAxis:F1}{unit}"
                : "本段已重新定零，先向你的右边动作，自动识别方向",detail);
        }
        else GUI.Label(new Rect(8,116,644,32),step.seconds>0 ? "自然保持，无需追线" : "以笔键实际状态为准",detail);
        GUI.Label(new Rect(8,183,644,27),$"笔键 {(f.pen?"按下":"松开")}   ·   {rows.Count} 帧   ·   {f.t:F1} 秒",caption);
        GUI.Label(new Rect(8,218,644,25),move && learned ? "沿标记轴进入 ±2 即可   ·   回车接受当前位置   ·   Esc 保存退出" :
            "离线采集，不发送机器人指令    ·    Esc 提前保存并退出",detail);
        GUI.matrix=old;
        GUI.depth=oldDepth;
    }
}
