using System.Diagnostics;
using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media.Imaging;
using System.Windows.Threading;
using Microsoft.Win32;

namespace HandEyes;

public partial class MainWindow
{
    private readonly Stopwatch elapsed = new();
    private readonly Dictionary<string, double> stageTimes = new();

    private async Task<T> Timed<T>(string stage, Func<T> action, CancellationToken token)
    {
        var timer = Stopwatch.StartNew();
        try { return await Task.Run(action, token); }
        finally { stageTimes[stage] = timer.Elapsed.TotalMilliseconds; }
    }
    private bool cameraPanelReady;
    private CopyText? frameRms;
    private int enlarged;
    private readonly DispatcherTimer heartbeat = new() { Interval = TimeSpan.FromSeconds(1) };

    private void SetupWorkspace()
    {
        Scope.ItemsSource = new[] { "全部帧", "标定组", "验证组", "异常 / 待查", "已停用" };
        Scope.SelectedIndex = 0;
        Scope.SelectionChanged += (_, _) => FilterFrames();
        Analysis.ItemsSource = new[] { "角点覆盖", "逐帧误差", "畸变分布" };
        Analysis.SelectedIndex = 0;
        Analysis.SelectionChanged += (_, _) => RefreshSceneVisibility();
        Metric.ItemsSource = new[] { "像素 px", "位置 mm", "旋转 °" };
        Metric.SelectedIndex = 0;
        Metric.SelectionChanged += (_, _) => { chartVisible = true; RefreshSceneVisibility(); };
        Teaching.Click += (_, _) => StepChanged(Steps, null!);
        Heat.Click += (_, _) => { heatMap = !heatMap; Heat.Content = heatMap ? "散点图" : "密度图"; RenderScene(); };
        Thumbs.Click += (_, _) =>
        {
            bool show = Thumbs.IsChecked == true;
            FrameTable.Columns[6].Visibility = show ? Visibility.Visible : Visibility.Collapsed;
            FrameTable.Columns[6].DisplayIndex = show ? 0 : 6;
            FrameTable.RowHeight = show ? 46 : 31;
        };
        PreviewKeyDown += (_, e) =>
        {
            if (busy) return;
            if (e.Key == Key.F11) Enlarge(1);
            else if (e.Key == Key.Escape && enlarged != 0) Enlarge(0);
            else if (e.Key is Key.PageDown or Key.PageUp && FrameTable.Items.Count > 0)
                SelectFrame((Observation)FrameTable.Items[Math.Clamp(FrameTable.SelectedIndex + (e.Key == Key.PageDown ? 1 : -1), 0, FrameTable.Items.Count - 1)]);
            else if (Photo.IsKeyboardFocusWithin && e.Key == Key.F) Photo.Fit();
            else if (Photo.IsKeyboardFocusWithin && e.Key is Key.D1 or Key.D2 or Key.D3)
            {
                var layer = new[] { DetectedLayer, PnpLayer, PredictionLayer }[(int)e.Key - (int)Key.D1];
                if (layer.IsEnabled) { layer.IsChecked = layer.IsChecked != true; RenderOverlays(); }
            }
            else return;
            e.Handled = true;
        };
        heartbeat.Tick += (_, _) => UpdateResources();
        UpdateResources();
        heartbeat.Start();
        Closed += (_, _) => { heartbeat.Stop(); operation?.Cancel(); ClearPreviews(); };
    }

    private void UpdateResources()
    {
        string size = detections is { } d ? $"{d.Width} × {d.Height}    " : "";
        ResourcesText.Text = $"{size}{elapsed.Elapsed.TotalSeconds:F1} s    工作集 {Environment.WorkingSet / 1048576} MiB";
    }

    private void ProgressText(string message)
    {
        string[] tokens = message.Split(' ');
        if (tokens.Length == 4 && int.TryParse(tokens[1], out int i) && int.TryParse(tokens[3], out int n) && i > 0 && i < n)
            message += $"    预计剩余 {elapsed.Elapsed.TotalSeconds * (n - i) / i:F1} 秒";
        Status.Text = message;
    }

    private static void MenuFor(object sender, params (string Title, Action Run)[] actions)
    {
        var menu = new ContextMenu { PlacementTarget = (Button)sender, Placement = System.Windows.Controls.Primitives.PlacementMode.Bottom };
        foreach (var action in actions)
        {
            var item = new MenuItem { Header = action.Title };
            item.Click += (_, _) => action.Run();
            menu.Items.Add(item);
        }
        menu.IsOpen = true;
    }

    private void LayoutClicked(object sender, RoutedEventArgs e) => MenuFor(sender,
        ("切换数据栏", () => Side(0, FrameColumn.Width.Value == 0)), ("切换结果栏", () => Side(4, InspectorColumn.Width.Value == 0)),
        ("恢复默认布局", () => Enlarge(0)));
    private void Side(int i, bool show)
    {
        var column = Workspace.ColumnDefinitions[i];
        int splitter = i == 0 ? 1 : 3;
        column.MinWidth = show ? (i == 0 ? 116 : 248) : 0;
        column.Width = new GridLength(show ? (i == 0 ? 18 : 32) : 0, GridUnitType.Star);
        Workspace.ColumnDefinitions[splitter].Width = new GridLength(show ? 9 : 0);
        foreach (UIElement child in Workspace.Children)
            if (Grid.GetColumn(child) == i || Grid.GetColumn(child) == splitter) child.Visibility = show ? Visibility.Visible : Visibility.Collapsed;
    }
    private void ExpandPhoto(object sender, RoutedEventArgs e) => Enlarge(1);
    private void ExpandScene(object sender, RoutedEventArgs e) => Enlarge(2);
    private void Enlarge(int mode)
    {
        enlarged = enlarged == mode ? 0 : mode;
        Side(0, enlarged == 0); Side(4, enlarged == 0);
        Workspace.ColumnDefinitions[2].Width = new GridLength(50, GridUnitType.Star);
        for (int i = 0; i < 3; i++)
        {
            bool show = enlarged == 0 || i == (enlarged - 1) * 2;
            var row = Views.RowDefinitions[i];
            row.MinHeight = show ? (i == 0 ? 96 : i == 2 ? 66 : 0) : 0;
            row.Height = i == 1 ? new GridLength(show ? 9 : 0) : new GridLength(show ? (i == 0 ? 3 : 2) : 0, GridUnitType.Star);
            Views.Children[i].Visibility = show ? Visibility.Visible : Visibility.Collapsed;
        }
    }

    private void FilterFrames()
    {
        if (FrameTable.ItemsSource == null) return;
        var previous = Selected;
        FrameTable.Items.Filter = item => item is Observation f && Scope.SelectedIndex switch
        {
            1 => !f.HeldOut && !f.Excluded,
            2 => f.HeldOut,
            3 => f.Detected == null || f.Quality is null or { EdgeWidth: <= 0 or > 4 }
                || observed && f.CameraFromBoard == null || result != null && f.Pixels == null,
            4 => f.Excluded,
            _ => true
        };
        if (previous != null && FrameTable.Items.Contains(previous)) SelectFrame(previous);
        else FrameTable.SelectedIndex = FrameTable.Items.Count == 0 ? -1 : 0;
        RefreshLesson();
    }

    private void UpdateFrameDetails()
    {
        ToggleFrame.IsEnabled = !busy && detections != null && Selected is { HeldOut: false, Detected: not null };
        ToggleFrame.Content = Selected?.Excluded == true ? "恢复训练帧" : "停用训练帧";
        FrameTitle.Text = $"数据帧  {FrameTable.Items.Count}";
        if (frameRms != null)
            frameRms.Text = Selected is { } current && intrinsicsFit?.FrameRms.TryGetValue(current.Frame.Id, out double v) == true ?
                $"当前帧 {current.Frame.Id}  ·  {v:F3} px" : "当前帧未参与估计";
    }

    private void ToggleClicked(object sender, RoutedEventArgs e)
    {
        if (busy || Selected is not { HeldOut: false } frame || detections == null) return;
        if (result is { } run) priorValidation = Snapshot(run);
        frame.Excluded = !frame.Excluded;
        changes.Add($"{DateTime.Now:HH:mm:ss} · {frame.Frame.Id} · {(frame.Excluded ? "停用" : "恢复")}");
        ResetSolution();
    }

    private readonly List<string> changes = new();
    private void ResetSolution()
    {
        var found = detections!;
        foreach (var f in found.Frames)
        {
            f.CameraFromBoard = f.Predicted = f.PredictedPose = f.Reprojected = f.RotationVector = null;
            f.Pixels = f.Millimetres = f.Degrees = null;
            if (f.Detected != null) f.Status = f.Excluded ? "已停用" : "已检测";
        }
        detections = found with { Quality = CameraImageQuality.Check(found.Frames, found.Width, found.Height) };
        observed = reveal = false;
        handEye = null; result = null; cameraReview = null; comparison = 0;
        stability = null;
        accuracyResults.Clear();
        ResetComparisonCache();
        Steps.SelectedIndex = 0;
        FrameTable.Items.Refresh();
        FilterFrames();
        Issues.Text = string.Join(Environment.NewLine, data!.Issues.Concat(changes));
        Status.Text = "训练样本已更改，留出组保持不变。请重新计算。";
    }

    private double Score(Observation o) => Metric.SelectedIndex switch { 1 => o.Millimetres!.Value, 2 => o.Degrees!.Value, _ => o.Pixels!.Value };
    private void Locate(Observation? obs)
    {
        if (obs == null || busy) return;
        Steps.SelectedIndex = 4;
        SelectFrame(obs);
        reveal = true; DetectedLayer.IsChecked = true;
        RefreshLesson();
    }
    // 仅在有效验证帧完全相同时展示差值，避免把验证集变动当成精度改善。
    private sealed record ValidationSnapshot(string[] Ids, double Pixels, double Mm, double Degrees);
    private ValidationSnapshot? priorValidation;
    private static ValidationSnapshot Snapshot(Run run)
    {
        var held = run.Holdout.ToArray();
        return new(held.Select(f => f.Frame.Id).ToArray(), Reports.Summary(held, f => f.Pixels).Rms,
            Reports.Summary(held, f => f.Millimetres).Rms, Reports.Summary(held, f => f.Degrees).Rms);
    }

    private void Overview(Run run)
    {
        var held = run.Holdout.ToArray();
        Section("验证总览   /   RMS");
        var counts = new WrapPanel { Margin = new Thickness(0, 3, 0, 4) };
        foreach (var text in new[]{$"训练 {detections!.Training.Count(o=>o.CameraFromBoard!=null)} 帧",
            $"验证 {held.Length} / {run.Frames.Count(f=>f.HeldOut)} 帧",$"检出 {run.Frames.Count(f=>f.Detected!=null)} / {run.Frames.Count}"})
            counts.Children.Add(new TextBlock { Text = text, Foreground = Muted, Margin = new Thickness(0, 0, 12, 1) });
        SectionBody.Children.Add(counts);
        foreach (var (title, unit, get) in new (string, string, Func<Observation, double?>)[]{
            ("像素","px",f=>f.Pixels),("位置","mm",f=>f.Millimetres),("旋转","°",f=>f.Degrees)})
        {
            var m = Reports.Summary(held, get);
            var button = new Button
            {
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Margin = new Thickness(0, 2, 0, 3),
                ToolTip = $"定位最大{title}误差 · 帧 {m.WorstFrame}"
            };
            var line = new WrapPanel();
            line.Children.Add(new TextBlock { Text = $"{title}   {m.Rms:F3} {unit}   ", MinWidth = 118, FontWeight = FontWeights.SemiBold });
            line.Children.Add(new TextBlock { Text = $"最大 {m.Max:F3} · 帧 {m.WorstFrame}  ↗", TextWrapping = TextWrapping.Wrap, Foreground = Muted });
            button.Content = line;
            button.Click += (_, _) => { Metric.SelectedIndex = Array.IndexOf(new[] { "px", "mm", "°" }, unit); Locate(held.First(f => f.Frame.Id == m.WorstFrame)); };
            SectionBody.Children.Add(button);
        }
        if (priorValidation is { } before)
        {
            var after = Snapshot(run);
            Body(SectionBody, before.Ids.SequenceEqual(after.Ids) ?
                $"相对调整前 Δ RMS（负值表示降低）\n{after.Pixels - before.Pixels:+0.000;-0.000;0.000} px · {after.Mm - before.Mm:+0.000;-0.000;0.000} mm · {after.Degrees - before.Degrees:+0.000;-0.000;0.000}°" :
                "有效验证帧已变化，不计算前后差值。", Muted);
        }
        Body(SectionBody, (detections.Quality.Passed ? "采集检查通过" : "采集有提醒，请复核第一步") + " · 现场精度待独立验收", Tea);
    }

    private readonly SemaphoreSlim thumbGate = new(2);
    private void ThumbChanged(object sender, DependencyPropertyChangedEventArgs e) => LoadThumb(sender, null!);
    private async void LoadThumb(object sender, RoutedEventArgs e)
    {
        if (sender is not Image image || !image.IsLoaded) return;
        image.Source = null;
        if (image.DataContext is not Observation f) return;
        image.ToolTip = null;
        await thumbGate.WaitAsync();
        try
        {
            if (!image.IsLoaded || image.DataContext != f) return;
            var source = await Task.Run(() =>
            {
                using var stream = File.OpenRead(f.Frame.Image);
                var b = new BitmapImage(); b.BeginInit(); b.StreamSource = stream;
                b.DecodePixelWidth = 90; b.CacheOption = BitmapCacheOption.OnLoad; b.EndInit(); b.Freeze(); return b;
            });
            if (image.DataContext == f) image.Source = source;
        }
        catch (Exception ex) when (ex is IOException or NotSupportedException or FileFormatException or UnauthorizedAccessException or ArgumentException) { if (image.DataContext == f) image.ToolTip = ex.Message; }
        finally { thumbGate.Release(); }
    }
}
