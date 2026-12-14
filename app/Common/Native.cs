using System.Runtime.InteropServices;

namespace HandEyes;

// 原生入口同步执行。托管端分配输入与输出数组。像素为紧密排列的 8 位灰度。
internal static class Native
{
    private const string Library = "HandEyeNative.dll";

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_detect(byte[] pixels, int width, int height, int cols, int rows,
        int circles, [Out] double[] xy);

    // 数组 xy 按棋盘点序交错写入 u/v，长度为 2 × cols × rows。仅相机入口优先在原图搜索棋盘。
    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_detect_camera(byte[] pixels, int width, int height, int cols, int rows,
        int circles, [Out] double[] xy);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_detect_charuco(byte[] pixels, int width, int height, int cols, int rows,
        double squareMm, double markerMm, int dictionary, [Out] double[] xy);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_view_quality(byte[] pixels, int width, int height, double[] xyz,
        double[] xy, int cols, int rows, int circles, [Out] double[] metrics);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_intrinsics_model(double[] xyz, double[] xy, int count, int frames,
        int width, int height, int radial, int tangential, [Out] double[] k, [Out] double[] d,
        out double rms, [Out] double[] frameRms);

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
    public static extern int he_pnp_alternatives(double[] xyz, double[] xy, int count, double[] k,
        double[] d, [Out] double[] output, [Out] double[] rms);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_unproject(double[] uv, double[] k, double[] d, [Out] double[] xy);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_rotation_excitation(double[] robot, int count, int fixedCamera, [Out] double[] degrees);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_undistort(byte[] pixels, int width, int height, double[] k,
        double[] d, [Out] byte[] output);

    [DllImport(Library, CallingConvention = CallingConvention.Cdecl)]
    public static extern int he_grid_straightness(double[] xy, int cols, int rows, double[] k, double[] d,
        out double rawRms, out double correctedRms);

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
    public static extern int he_compare_solver(double[] robot,double[] target,int count,int fixedCamera,int method,[Out] double[] output);

    // 仅本次调用修改两个候选矩阵及阻尼，单位为毫米，角点按帧和板点顺序排列。
    [DllImport(Library,CallingConvention=CallingConvention.Cdecl)]
    public static extern int he_refine_step(double[] factors,double[] xyz,double[] xy,int frames,int points,
        double[] k,double[] d,[In,Out] double[] poses,ref double damping);

    [DllImport(Library,CallingConvention=CallingConvention.Cdecl)]
    public static extern int he_plane(double[] worldToCamera, double[] xy, int frames, int count,
        double[] k, out double planeRms, out double imageRms);
}

