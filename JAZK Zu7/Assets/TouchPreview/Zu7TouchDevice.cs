using System;
using System.Runtime.InteropServices;
using System.Text;
using UnityEngine;

// Shares the HapticsDirect ABI used by TouchKnifeInput without importing the cutting scene.
internal sealed class Zu7TouchDevice : IDisposable
{
    private const string Library = "HapticsDirect";
    [DllImport(Library)] private static extern int initDevice(string name);
    [DllImport(Library)] private static extern void startSchedulers();
    [DllImport(Library)] private static extern void getPosition(string name, [Out] double[] xyz);
    [DllImport(Library)] private static extern void getTransform(string name, [Out] double[] columnMajor);
    [DllImport(Library)] private static extern void getButtons(string name, [Out] int[] buttons, [Out] int[] previous, ref int inkwell);
    [DllImport(Library)] private static extern int getHDError(StringBuilder message, int length);
    [DllImport(Library)] private static extern void disconnectAllDevices();

    private static Zu7TouchDevice owner;
    private readonly double[] xyz = new double[3];
    private readonly double[] matrix = new double[16];
    private readonly int[] buttons = new int[4];
    private readonly int[] previous = new int[4];
    private readonly StringBuilder error = new StringBuilder(512);
    private string device;
    public bool Connected => owner == this;

    public void Connect(string name)
    {
        if (owner != null) throw new InvalidOperationException("已有预览组件连接 Touch。");
        if (string.IsNullOrWhiteSpace(name)) throw new ArgumentException("请填写 Touch 设备名称。");
        device = name.Trim();
        int result = initDevice(device);
        if (result < 0) throw new InvalidOperationException($"Touch 初始化失败 ({result})，请检查设备名称和连接。");
        owner = this;
        startSchedulers();
    }

    // Same column order and LookRotation convention as HapticPlugin.ExtractRotation.
    // On startup the scheduler can briefly return an empty matrix. Never use that as zero.
    internal static Quaternion? DecodeRotation(double[] values)
    {
        if (values == null || values.Length != 16) return null;
        for (int i = 0; i < values.Length; i++)
            if (double.IsNaN(values[i]) || double.IsInfinity(values[i])) return null;
        Vector3 x = new Vector3((float)values[0], (float)values[1], (float)values[2]);
        Vector3 y = new Vector3((float)values[4], (float)values[5], (float)values[6]);
        Vector3 z = new Vector3((float)values[8], (float)values[9], (float)values[10]);
        if (Mathf.Abs(x.sqrMagnitude - 1) > 0.04f || Mathf.Abs(y.sqrMagnitude - 1) > 0.04f ||
            Mathf.Abs(z.sqrMagnitude - 1) > 0.04f || Mathf.Abs(Vector3.Dot(x, y)) > 0.02f ||
            Mathf.Abs(Vector3.Dot(x, z)) > 0.02f || Mathf.Abs(Vector3.Dot(y, z)) > 0.02f)
            return null;
        return Quaternion.LookRotation(z, y);
    }

    public Vector3 Read(bool readRotation, out bool pressed, out Quaternion? attitude)
    {
        int inkwell = 0;
        getPosition(device, xyz);
        attitude = null;
        if (readRotation)
        {
            Array.Clear(matrix, 0, matrix.Length);
            getTransform(device, matrix);
            attitude = DecodeRotation(matrix);
        }
        getButtons(device, buttons, previous, ref inkwell);
        error.Clear();
        int code = getHDError(error, error.Capacity);
        if (code != 0) throw new InvalidOperationException($"Touch 错误 {code}，{error}");
        foreach (double value in xyz)
        {
            if (double.IsNaN(value) || Math.Abs(value) > 1000)
                throw new InvalidOperationException("Touch 位置读数无效。");
        }
        pressed = buttons[0] == 1;
        return new Vector3((float)xyz[0], (float)xyz[1], (float)xyz[2]);
    }

    public void Dispose()
    {
        if (!Connected) return;
        owner = null;
        disconnectAllDevices();
    }
}
