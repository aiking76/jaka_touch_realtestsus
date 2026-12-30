using System;

/// <summary>Device-free, wall-clock based position acquisition and discontinuity guard.</summary>
public sealed class TouchPositionGate
{
    public enum Result { Waiting, Ready, Jump, TimedOut }
    private double startedAt, stableAt, previousAt;
    private double previousX, previousY, previousZ, anchorX, anchorY, anchorZ;
    private int samples;
    private bool hasPrevious, ready;
    public double LastJumpMm { get; private set; }
    public double LastIntervalSeconds { get; private set; }

    public void Reset(double now)
    {
        startedAt = stableAt = previousAt = now;
        hasPrevious = ready = false;
        samples = 0;
        LastJumpMm = LastIntervalSeconds = 0;
    }

    public Result Observe(double now, double x, double y, double z, double jumpLimit, bool following)
    {
        if (double.IsNaN(now) || double.IsInfinity(now)
            || double.IsNaN(x) || double.IsInfinity(x)
            || double.IsNaN(y) || double.IsInfinity(y)
            || double.IsNaN(z) || double.IsInfinity(z))
            throw new ArgumentException("Invalid Touch sample");
        LastIntervalSeconds = hasPrevious ? now - previousAt : 0;
        LastJumpMm = hasPrevious ? Distance(x, y, z, previousX, previousY, previousZ) : 0;
        bool jumped = hasPrevious && LastJumpMm > Math.Max(1, jumpLimit);
        bool gap = hasPrevious && (LastIntervalSeconds >= Zu7Guard.LiveTimeoutSeconds || LastIntervalSeconds < 0);
        if (ready && !gap && jumped && following) return Result.Jump;

        // An idle discontinuity or stale acquisition must never move the knife.
        // Reacquire while frozen, then require a fresh release/press in the adapter.
        if (gap || (ready && jumped)) Reset(now);
        if (!hasPrevious || Distance(x, y, z, anchorX, anchorY, anchorZ) > 2)
        {
            anchorX = x; anchorY = y; anchorZ = z;
            stableAt = now;
            samples = 0;
        }
        samples++;
        previousX = x; previousY = y; previousZ = z;
        previousAt = now;
        hasPrevious = true;
        if (!ready)
        {
            if (now - startedAt >= 10) return Result.TimedOut;
            // Scheduler startup may initially return a zero/default coordinate.
            // It is NOT a movement baseline until acquisition has settled.
            if (now - startedAt < 1 || now - stableAt < 0.25 || samples < 5)
                return Result.Waiting;
            ready = true;
        }
        return Result.Ready;
    }

    private static double Distance(double x, double y, double z, double a, double b, double c)
    {
        double dx = x - a, dy = y - b, dz = z - c;
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }
}
