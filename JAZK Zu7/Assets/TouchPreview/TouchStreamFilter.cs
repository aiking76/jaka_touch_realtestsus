using System;
using UnityEngine;

// Causal low-pass on the Touch read clock, upstream of the 8 ms send gate.
// Work in device mm and relative quaternion angle. Large movements reduce
// the old-sample weight, bounding the amount still owed at a sudden stop.
internal sealed class TouchStreamFilter
{
    internal const double Tau = .012;
    internal const double PositionBoundMm = .08;
    internal const double AngleBoundDeg = .10;
    private bool ready;
    private double last;
    internal Vector3 Position { get; private set; }
    internal Quaternion Rotation { get; private set; }

    internal void Reset() => ready=false;

    // d * weight is strictly smaller than bound for every finite d.
    private static double Weight(double decay, double distance, double bound)
        => decay / Math.Sqrt(1 + distance*distance/(bound*bound));

    internal void Push(double time, Vector3 position, Quaternion rotation)
    {
        double dt=time-last;
        last=time;
        rotation=rotation.normalized;
        if (!ready || !(dt>0 && dt<.080))
        {
            Position=position;
            Rotation=rotation;
            ready=true;
            return;
        }
        double decay=Math.Exp(-dt/Tau);
        var difference=Position-position;
        Position=position+difference*(float)Weight(decay,difference.magnitude,PositionBoundMm);

        // Quaternion.Angle loses tiny turns near zero. The chord length of
        // same-hemisphere unit quaternions is 2 sin(angle/4).
        var prev=Rotation;
        if (Quaternion.Dot(rotation,prev)<0)
            prev=new Quaternion(-prev.x,-prev.y,-prev.z,-prev.w);
        double x=prev.x-rotation.x, y=prev.y-rotation.y, z=prev.z-rotation.z, w=prev.w-rotation.w;
        double halfAngle=2*Math.Asin(Math.Min(1,.5*Math.Sqrt(x*x+y*y+z*z+w*w)));
        double weight=Weight(decay,halfAngle*(360/Math.PI),AngleBoundDeg);
        // Normalized interpolation is sufficient for sensor noise. Use
        // shortest-arc spherical interpolation for larger displacements.
        double a=1-weight, b=weight;
        if (halfAngle>1e-4)
        {
            double sin=Math.Sin(halfAngle);
            a=Math.Sin(a*halfAngle)/sin;
            b=Math.Sin(b*halfAngle)/sin;
        }
        Rotation=new Quaternion((float)(a*rotation.x+b*prev.x),(float)(a*rotation.y+b*prev.y),
            (float)(a*rotation.z+b*prev.z),(float)(a*rotation.w+b*prev.w)).normalized;
    }
}
