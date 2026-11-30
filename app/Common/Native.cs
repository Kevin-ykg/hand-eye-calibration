using System.Runtime.InteropServices;

namespace HandEyes;

// 原生入口同步执行。托管端分配输入与输出数组。像素为紧密排列的 8 位灰度。
internal static class Native
{
    private const string Library = "HandEyeNative.dll";

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_detect(byte[] pixels, int width, int height, int cols, int rows,
        int circles, [Out] double[] xy);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_intrinsics_details(double[] xyz, double[] xy, int count, int frames,
        int width, int height, [Out] double[] k, [Out] double[] d, out double rms, [Out] double[] frameRms);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_intrinsics_fixed_k3(double[] xyz, double[] xy, int count, int frames,
        int width, int height, [Out] double[] k, [Out] double[] d, out double rms, [Out] double[] frameRms);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_intrinsics_radial_k1(double[] xyz, double[] xy, int count, int frames,
        int width, int height, [Out] double[] k, [Out] double[] d, out double rms, [Out] double[] frameRms);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_pnp_details(double[] xyz, double[] xy, int count, double[] k,
        double[] d, [Out] double[] output, [Out] double[] rotationVector);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_undistort(byte[] pixels, int width, int height, double[] k,
        double[] d, [Out] byte[] output);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_project(double[] xyz, int count, double[] pose, double[] k,
        double[] d, [Out] double[] xy);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_solve(double[] robot, double[] target, int count, int fixedCamera,
        [Out] double[] output);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_solve_horaud(double[] robot, double[] target, int count, int fixedCamera,
        [Out] double[] output);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_plane(double[] worldToCamera, double[] xy, int frames, int count,
        double[] k, out double planeRms, out double imageRms);
}

