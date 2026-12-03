using System.Globalization;
using System.Windows;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;

namespace HandEyes;

internal readonly record struct PhotoPixel(int U, int V, byte R, byte G, byte B, string Caption);

public sealed class PhotoViewport : FrameworkElement
{
    private static readonly Brush Ink = new SolidColorBrush(Color.FromRgb(16, 34, 45));
    private static readonly Brush Measured = Brushes.MediumSpringGreen;
    private static readonly Brush Reprojected = Brushes.DeepSkyBlue;
    private static readonly Brush Predicted = Brushes.Orange;
    private BitmapSource? image, leftComparison, rightComparison;
    private BitmapSource? pixelSource, pixelBgra;
    private readonly byte[] pixelBytes = new byte[4];
    private double[]? measured, fit, predicted, axes;
    private Point? principal, comparisonPrincipal;
    private string leftLabel = "", rightLabel = "";
    private int selected = -1;
    private double scale = 1;
    private Vector pan;
    private bool fitToWindow = true;
    private Point? pressed, lastDrag;
    private bool dragging;

    internal event Action<int>? PointPicked;
    internal event Action<Point>? ImageClicked;
    internal event Action? ViewChanged;
    internal event Action? PixelPositionChanged;
    internal double PixelScale => scale * VisualTreeHelper.GetDpi(this).DpiScaleX;
    internal int SelectedPoint => selected;

    public PhotoViewport()
    {
        ClipToBounds = true;
        Focusable = true;
    }

    internal void ShowImage(BitmapSource? source)
    {
        if (ReferenceEquals(image, source)) return;
        image = source;
        (pixelSource,pixelBgra) = (null,null);
        Fit();
    }

    internal void Compare(BitmapSource? left, BitmapSource? right, string leftCaption = "", string rightCaption = "")
    {
        bool resize = (rightComparison == null) != (right == null);
        (leftComparison, rightComparison, leftLabel, rightLabel) = (left, right, leftCaption, rightCaption);
        if (resize) Fit();
        else
        {
            InvalidateVisual();
            PixelPositionChanged?.Invoke();
        }
    }

    internal void ShowOverlays(double[]? observed, double[]? pnp, double[]? chain, double[]? boardAxes,
        int point, Point? principalPoint, Point? rightPrincipalPoint = null)
    {
        (measured, fit, predicted, axes, selected, principal) = (observed, pnp, chain, boardAxes, point, principalPoint);
        comparisonPrincipal = rightPrincipalPoint;
        InvalidateVisual();
    }

    internal void Fit()
    {
        fitToWindow = true;
        pan = default;
        scale = FitScale();
        Changed();
    }

    internal void ActualPixels() => ZoomAt(PaneCenter(0),
        1 / VisualTreeHelper.GetDpi(this).DpiScaleX);

    internal void ZoomFromCenter(int delta) => ScrollZoom(PaneCenter(0), delta);

    protected override void OnRenderSizeChanged(SizeChangedInfo sizeInfo)
    {
        base.OnRenderSizeChanged(sizeInfo);
        if (fitToWindow) Fit();
        else { ClampPan(); Changed(); }
    }

    protected override void OnDpiChanged(DpiScale oldDpi, DpiScale newDpi)
    {
        base.OnDpiChanged(oldDpi, newDpi);
        if (fitToWindow) Fit();
        else
        {
            scale *= oldDpi.DpiScaleX / newDpi.DpiScaleX;
            ClampPan();
            Changed();
        }
    }

    private double PaneWidth => RenderSize.Width / (rightComparison is null ? 1 : 2);

    private double FitScale() => image is not {} bitmap || PaneWidth <= 0 || RenderSize.Height <= 0
        ? 1 : Math.Min(PaneWidth / bitmap.PixelWidth, RenderSize.Height / bitmap.PixelHeight);

    private Point PaneCenter(double x) => new((rightComparison is not null && x >= PaneWidth ? 1.5 : .5) * PaneWidth,
        RenderSize.Height/2);

    private Point ImageAt(Point cursor)
    {
        if (image is not {} bitmap) return default;
        Vector centered = cursor - PaneCenter(cursor.X) - pan;
        return new(centered.X/scale + (bitmap.PixelWidth-1)/2.0, centered.Y/scale + (bitmap.PixelHeight-1)/2.0);
    }

    private Point ViewAt(Point uv, Point center)
    {
        if (image is not {} bitmap) return default;
        return center + pan + new Vector((uv.X-(bitmap.PixelWidth-1)/2.0)*scale,
            (uv.Y-(bitmap.PixelHeight-1)/2.0)*scale);
    }

    private void ZoomAt(Point cursor, double newScale)
    {
        if (image == null) return;
        var anchor = ImageAt(cursor);
        fitToWindow = false;
        scale = newScale;
        pan += cursor - ViewAt(anchor, PaneCenter(cursor.X));
        ClampPan();
        Changed();
    }

    private void ClampPan()
    {
        if (image is not {} bitmap) return;
        // 至少保留部分图像在视口内，避免拖动后找不到图像。
        double x = Math.Max(0, (PaneWidth + bitmap.PixelWidth*scale)/2 - Math.Min(32, PaneWidth/2));
        double y = Math.Max(0, (RenderSize.Height + bitmap.PixelHeight*scale)/2 - Math.Min(32, RenderSize.Height/2));
        pan = new Vector(Math.Clamp(pan.X, -x, x), Math.Clamp(pan.Y, -y, y));
    }

    private void Changed()
    {
        // 比例用屏幕物理像素判断。对所有 DrawImage（含并排比较）统一选择采样器。
        RenderOptions.SetBitmapScalingMode(this, PixelScale >= 1
            ? BitmapScalingMode.NearestNeighbor : BitmapScalingMode.HighQuality);
        InvalidateVisual();
        ViewChanged?.Invoke();
        PixelPositionChanged?.Invoke();
    }

    protected override void OnMouseWheel(MouseWheelEventArgs e)
    {
        base.OnMouseWheel(e);
        if (image == null) return;
        ScrollZoom(e.GetPosition(this), e.Delta);
        e.Handled = true;
    }

    internal void ScrollZoom(Point cursor, int wheelDelta) => ZoomAt(cursor,
        Math.Clamp(scale * Math.Pow(1.2, wheelDelta/120.0), Math.Min(FitScale(), .1), Math.Max(FitScale(), 12)));

    protected override void OnMouseLeftButtonDown(MouseButtonEventArgs e)
    {
        base.OnMouseLeftButtonDown(e);
        if (image == null) return;
        Focus();
        if (e.ClickCount == 2)
        {
            Fit();
            e.Handled = true;
            return;
        }
        pressed = lastDrag = e.GetPosition(this);
        dragging = false;
        CaptureMouse();
        e.Handled = true;
    }

    protected override void OnMouseMove(MouseEventArgs e)
    {
        base.OnMouseMove(e);
        Point next = e.GetPosition(this);
        if (pressed is not {} start || lastDrag is not {} last)
        {
            PixelPositionChanged?.Invoke();
            return;
        }
        dragging |= (next-start).Length >= SystemParameters.MinimumHorizontalDragDistance;
        if (!dragging)
        {
            PixelPositionChanged?.Invoke();
            return;
        }
        PanBy(next-last);
        lastDrag = next;
    }

    internal void PanBy(Vector delta)
    {
        fitToWindow = false;
        pan += delta;
        ClampPan();
        Changed();
    }

    protected override void OnMouseLeftButtonUp(MouseButtonEventArgs e)
    {
        base.OnMouseLeftButtonUp(e);
        if (pressed == null) return;
        if (!dragging)
        {
            var cursor = e.GetPosition(this);
            Pick(cursor);
            PickImage(cursor);
        }
        ReleaseMouseCapture();
        e.Handled = true;
    }

    internal void PickImage(Point cursor)
    {
        if (image == null || rightComparison != null || ImageClicked == null) return;
        var uv = ImageAt(cursor);
        if (uv.X >= 0 && uv.Y >= 0 && uv.X <= image.PixelWidth-1 && uv.Y <= image.PixelHeight-1)
            ImageClicked(uv);
    }

    protected override void OnLostMouseCapture(MouseEventArgs e)
    {
        base.OnLostMouseCapture(e);
        pressed = lastDrag = null;
        dragging = false;
    }

    internal bool Pick(Point cursor)
    {
        if (rightComparison != null) return false;
        Point uv = ImageAt(cursor);
        double nearest = 100 / (scale*scale);
        int index = -1;
        foreach (var points in new[] { measured, fit, predicted }.OfType<double[]>())
        {
            for (int i = 0; i < points.Length/2; i++)
            {
                double distance = (Pixel(points, i)-uv).LengthSquared;
                if (distance > nearest) continue;
                nearest = distance;
                index = i;
            }
        }
        if (index < 0) return false;
        PointPicked?.Invoke(index);
        return true;
    }

    internal Point DisplayPosition(Point uv) => ViewAt(uv, PaneCenter(0));
    internal Point ImagePosition(Point cursor) => ImageAt(cursor);

    internal PhotoPixel? ReadPixel(Point cursor)
    {
        if (!new Rect(RenderSize).Contains(cursor)) return null;
        bool isRight = rightComparison != null && cursor.X >= PaneWidth;
        var source = isRight ? rightComparison : leftComparison ?? image;
        if (source == null) return null;
        var point = ImageAt(cursor);
        // 显示变换以像素中心为整数，取当前像素的格子范围，排除视口留白。
        int u = (int)Math.Floor(point.X+.5), v = (int)Math.Floor(point.Y+.5);
        if ((uint)u >= (uint)source.PixelWidth || (uint)v >= (uint)source.PixelHeight) return null;
        if (!ReferenceEquals(source,pixelSource))
        {
            pixelBgra = source.Format == PixelFormats.Bgra32 ? source :
                new FormatConvertedBitmap(source,PixelFormats.Bgra32,null,0);
            pixelSource = source;
        }
        // 只读取一个像素。采样来源是该侧图像本身，不包含缩放插值和叠加标记。
        pixelBgra!.CopyPixels(new Int32Rect(u,v,1,1),pixelBytes,4,0);
        string caption = isRight ? rightLabel : rightComparison == null ? "原图" : leftLabel;
        return new(u,v,pixelBytes[2],pixelBytes[1],pixelBytes[0],caption);
    }

    private static Point Pixel(double[] xy, int index) => new(xy[2*index], xy[2*index+1]);

    protected override void OnRender(DrawingContext dc)
    {
        var bounds = new Rect(RenderSize);
        dc.DrawRectangle(Ink, null, bounds);
        dc.PushClip(new RectangleGeometry(bounds));
        if (image == null)
        {
            DrawText(dc, "加载样例或导入照片", new Point(18, 14));
        }
        else
        {
            DrawPane(dc, leftComparison ?? image, 0, leftLabel, principal);
            if (rightComparison is {} right)
            {
                DrawPane(dc, right, PaneWidth, rightLabel, comparisonPrincipal);
                dc.DrawLine(new Pen(Brushes.White, 1), new(PaneWidth,0), new(PaneWidth,RenderSize.Height));
            }
            else DrawOverlays(dc);
        }
        dc.Pop();
    }

    private void DrawPane(DrawingContext dc, BitmapSource bitmap, double start, string label, Point? principalPoint)
    {
        dc.PushClip(new RectangleGeometry(new Rect(start,0,PaneWidth,RenderSize.Height)));
        var center = new Point(start + PaneWidth/2, RenderSize.Height/2);
        Point corner = ViewAt(new(-.5,-.5), center);
        dc.DrawImage(bitmap, new Rect(corner, new Size(bitmap.PixelWidth*scale, bitmap.PixelHeight*scale)));
        if (principalPoint is {} origin) Cross(dc, ViewAt(origin, center), Brushes.Gold, 10);
        if (label.Length > 0) DrawText(dc, label, new(start+8, 8));
        dc.Pop();
    }

    private void DrawOverlays(DrawingContext dc)
    {
        Point At(double[] values, int index) => DisplayPosition(Pixel(values,index));
        if (measured is {} green)
            for (int i = 0; i < green.Length/2; i++)
                dc.DrawEllipse(Measured, new Pen(Ink, 1), At(green,i), 3, 3);
        if (fit is {} blue)
            for (int i = 0; i < blue.Length/2; i++)
                Cross(dc, At(blue,i), Reprojected, 5);
        if (predicted is {} orange)
            for (int i = 0; i < orange.Length/2; i++)
                dc.DrawEllipse(null, new Pen(Predicted, 1.7), At(orange,i), 6, 6);
        if (axes is {} basis)
        {
            Brush[] colors = [Brushes.OrangeRed, Brushes.LimeGreen, Brushes.CornflowerBlue];
            string[] names = ["X", "Y", "Z"];
            for (int i = 0; i < 3; i++)
            {
                dc.DrawLine(new Pen(colors[i], 2), At(basis,0), At(basis,i+1));
                DrawText(dc, names[i], At(basis,i+1) + new Vector(3,-8));
            }
        }
        if (selected < 0 || (measured ?? fit ?? predicted) is not {} points || selected >= points.Length/2) return;
        Point p = At(points, selected);
        var compare = predicted ?? fit;
        if (measured != null && compare != null)
            dc.DrawLine(new Pen(predicted != null ? Predicted : Reprojected, 2), p, At(compare,selected));
        dc.DrawEllipse(null, new Pen(Brushes.White, 1.5), p, 9, 9);
        DrawText(dc, $"#{selected+1}", p + new Vector(10,-10));
    }

    private static void Cross(DrawingContext dc, Point p, Brush brush, double length)
    {
        var pen = new Pen(brush, 1.7);
        dc.DrawLine(pen, p-new Vector(length,0), p+new Vector(length,0));
        dc.DrawLine(pen, p-new Vector(0,length), p+new Vector(0,length));
    }

    private void DrawText(DrawingContext dc, string label, Point location)
    {
        var text = new FormattedText(label, CultureInfo.CurrentCulture, FlowDirection.LeftToRight,
            new Typeface("Microsoft YaHei UI"), 12, Brushes.White, VisualTreeHelper.GetDpi(this).PixelsPerDip);
        dc.DrawRoundedRectangle(Ink, null, new Rect(location, new Size(text.Width+10,text.Height+4)), 3, 3);
        dc.DrawText(text, location+new Vector(5,2));
    }
}
