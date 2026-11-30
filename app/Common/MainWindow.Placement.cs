using System.Runtime.InteropServices;
using System.Windows;
using System.Windows.Interop;

namespace HandEyes;

public partial class MainWindow
{
    private void FitStartupWindow(object sender, RoutedEventArgs e)
    {
        Loaded -= FitStartupWindow;
        nint window = new WindowInteropHelper(this).Handle;
        if (TryWorkingArea(window, out var work))
        {
            // HWND 坐标为物理像素，可直接处理高 DPI 及位于主屏左侧的副屏。
            double initialDpi = WindowDpi(window);
            bool placed = PlaceWindow(window,work,initialDpi);
            // 移到不同缩放比例的显示器时，窗口会接收新的 DPI，再按该工作区校正尺寸。
            double targetDpi = WindowDpi(window);
            if (placed && targetDpi != initialDpi) placed = PlaceWindow(window,work,targetDpi);
            if (placed) return;
        }

        Rect area = SystemParameters.WorkArea;
        MinWidth = Math.Min(MinWidth,area.Width);
        MinHeight = Math.Min(MinHeight,area.Height);
        Width = Math.Min(Width,area.Width);
        Height = Math.Min(Height,area.Height);
        Left = area.Left+(area.Width-Width)/2;
        Top = area.Top+(area.Height-Height)/2;
    }

    private static double WindowDpi(nint window) => Math.Max(96,NativeWindow.GetDpiForWindow(window))/96.0;

    private bool PlaceWindow(nint window, NativeWindow.Bounds work, double dpi)
    {
        var bounds = StartupBounds(work,dpi);
        MinWidth = Math.Min(800,bounds.Width/dpi);
        MinHeight = Math.Min(480,bounds.Height/dpi);
        return NativeWindow.SetWindowPos(window,nint.Zero,bounds.Left,bounds.Top,bounds.Width,bounds.Height,
            NativeWindow.NoZOrder | NativeWindow.NoActivate);
    }

    private void WindowSizeChanged(object sender, SizeChangedEventArgs e)
    {
        if (FrameColumn is null || InspectorColumn is null || PhotoHint is null || NextButton is null) return;
        bool compact = ActualWidth < 1150;
        FrameColumn.Width = new GridLength(compact ? Math.Clamp(ActualWidth * .17, 120, 182) : 231);
        InspectorColumn.Width = new GridLength(compact ? Math.Clamp(ActualWidth * .34, 254, 340) : 372);
        PhotoHint.Visibility = compact ? Visibility.Collapsed : Visibility.Visible;
        NextButton.MinWidth = compact ? 116 : 156;
    }

    private static NativeWindow.Bounds StartupBounds(NativeWindow.Bounds work, double dpi)
    {
        int inset = Math.Min((int)Math.Ceiling(12*dpi), Math.Min(work.Width,work.Height)/16);
        int width = Math.Min((int)Math.Round(1440*dpi),work.Width-2*inset);
        int height = Math.Min((int)Math.Round(920*dpi),work.Height-2*inset);
        int left = work.Left+(work.Width-width)/2;
        int top = work.Top+(work.Height-height)/2;
        return new(left,top,left+width,top+height);
    }

    private static bool TryWorkingArea(nint window, out NativeWindow.Bounds work)
    {
        nint screen = NativeWindow.MonitorFromWindow(window, NativeWindow.NearestMonitor);
        if (NativeWindow.GetCursorPos(out var cursor))
            screen = NativeWindow.MonitorFromPoint(cursor, NativeWindow.NearestMonitor);
        return TryMonitorArea(screen,out work);
    }

    private static bool TryMonitorArea(nint monitor, out NativeWindow.Bounds work)
    {
        var info = new NativeWindow.MonitorInfo { Size = Marshal.SizeOf<NativeWindow.MonitorInfo>() };
        bool found = monitor != nint.Zero && NativeWindow.GetMonitorInfo(monitor,ref info);
        work = info.Work;
        return found;
    }

    private static class NativeWindow
    {
        internal const uint NearestMonitor = 2;
        internal const uint NoZOrder = 4;
        internal const uint NoActivate = 16;

        [StructLayout(LayoutKind.Sequential)]
        internal readonly record struct Bounds(int Left, int Top, int Right, int Bottom)
        {
            internal int Width => Right-Left;
            internal int Height => Bottom-Top;
            internal bool Contains(Bounds inner) => inner.Left >= Left && inner.Right <= Right &&
                inner.Top >= Top && inner.Bottom <= Bottom;
        }

        [StructLayout(LayoutKind.Sequential)]
        internal struct CursorPoint { public int X, Y; }

        [StructLayout(LayoutKind.Sequential)]
        internal struct MonitorInfo
        {
            public int Size;
            public Bounds Monitor, Work;
            public int Flags;
        }

        [DllImport("user32.dll", ExactSpelling = true)]
        internal static extern bool GetCursorPos(out CursorPoint cursor);
        [DllImport("user32.dll", ExactSpelling = true)]
        internal static extern nint MonitorFromPoint(CursorPoint point, uint flags);
        [DllImport("user32.dll", ExactSpelling = true)]
        internal static extern nint MonitorFromWindow(nint window, uint flags);
        [DllImport("user32.dll", EntryPoint = "GetMonitorInfoW", ExactSpelling = true)]
        internal static extern bool GetMonitorInfo(nint monitor, ref MonitorInfo info);
        [DllImport("user32.dll", ExactSpelling = true)]
        internal static extern bool GetWindowRect(nint window, out Bounds rect);
        [DllImport("user32.dll", ExactSpelling = true)]
        internal static extern uint GetDpiForWindow(nint window);
        [DllImport("user32.dll", ExactSpelling = true)]
        internal static extern bool SetWindowPos(nint window, nint after, int x, int y, int width, int height, uint flags);
    }
}
