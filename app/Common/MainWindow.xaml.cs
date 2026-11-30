using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Shapes;
using Microsoft.Win32;

namespace HandEyes;

public partial class MainWindow : Window
{
    private enum Lesson { Intrinsics, Pnp, Robot, HandEye, Validation }
    private readonly Setup setup;
    private Dataset? data;
    private Detections? detections;
    private IntrinsicsReview? cameraReview;
    private IntrinsicsFit? intrinsicsFit => cameraReview?.Selected;
    private bool observed;
    private HandEyeFit? handEye;
    private Run? result;
    private readonly Dictionary<AccuracyTrial, AccuracyComparison> accuracyResults = new();
    private bool busy, reveal;
    private int point;
    private BitmapSource? photoBitmap;
    private string? photoPath;
    private Point? lastDrag;
    private double yaw = -.65, pitch = .62;
    private Lesson Current => (Lesson)Math.Max(0, Steps.SelectedIndex);
    private Observation? Selected => FrameTable.SelectedItem as Observation;
    private Camera? FormalCamera => data?.Camera ?? intrinsicsFit?.Camera;

    internal MainWindow(Setup setup)
    {
        this.setup = setup;
        InitializeComponent();
        Loaded += FitStartupWindow;
        string mode = setup == Setup.EyeInHand ? "眼在手上" : "眼在手外";
        Heading.Text = Title = mode + " · 标定工作台";
        Direction.Text = setup == Setup.EyeInHand ? "手眼结果   相机 → 机器人末端" : "手眼结果   相机 → 机器人基座";
        Photo.PointPicked += index => { point = index; RefreshPoint(); };
        Photo.ViewChanged += () => ZoomLevel.Text = $"{Photo.PixelScale:P0}";
        RefreshLesson();
    }

    internal void LoadSample() => SetData(Datasets.Sample(setup));

    private void SampleClicked(object sender, RoutedEventArgs e)
    {
        try { LoadSample(); }
        catch (Exception error) { ShowError(error); }
    }

    private void ImportClicked(object sender, RoutedEventArgs e)
    {
        var dialog = new ImportWindow { Owner = this };
        try
        {
            if (dialog.ShowDialog() == true)
                SetData(Datasets.Import(dialog.Folder, dialog.PoseFile, dialog.Options));
        }
        catch (Exception error) { ShowError(error); }
    }

    private void SetData(Dataset dataset)
    {
        data = dataset;
        detections = null;
        observed = reveal = false;
        cameraReview = null;
        handEye = null;
        result = null;
        accuracyResults.Clear();
        point = 0;
        pairSecond = null;
        comparison = 0;
        coverageZoom = sceneZoom = 1;
        coveragePan = scenePan = default;
        (yaw,pitch) = (-.65,.62);
        chartVisible = false;
        Steps.SelectedIndex = 0;
        DatasetTitle.Text = $"{dataset.Name}  ·  {dataset.Frames.Count} 组配对";
        Issues.Text = dataset.Issues.Count == 0 ? "配对完整。" : string.Join(Environment.NewLine, dataset.Issues);
        ImportNotes.IsExpanded = dataset.Issues.Count > 0;
        Status.Text = $"已载入 {dataset.Frames.Count} 组实拍图与机器人位姿";
        LoadFrames(dataset.Frames.Select(f => new Observation(f, false) { Status = "待检测" }).ToList());
        SetLayers();
        RefreshLesson();
    }

    private async void RunClicked(object sender, RoutedEventArgs e)
    {
        try { await RunNow(); }
        catch (Exception error) { ShowError(error); }
    }

    internal Task RunNow() => Work(async p =>
    {
        await EnsureHandEye(p);
        await EnsureVerification();
        Steps.SelectedIndex = (int)Lesson.Validation;
        SelectFrame(result!.Holdout.First());
    });

    private async Task EnsureDetected(IProgress<string> progress)
    {
        if (detections != null) return;
        var dataset = data ?? throw new InvalidOperationException("请先加载数据。");
        detections = await Task.Run(() => Calibration.Detect(dataset, progress));
        LoadFrames(detections.Frames);
    }

    private async Task EstimateCamera(IProgress<string> progress)
    {
        await EnsureDetected(progress);
        if (intrinsicsFit != null) return;
        Status.Text = "正在用标定组联合估计内参、畸变和每帧板位姿";
        var board = data!.Board;
        var detected = detections!;
        var reference = data.Camera;
        cameraReview = await Task.Run(() => IntrinsicsReview.Calculate(board, detected, reference));
        Status.Text = $"相机参数试算完成 · {cameraReview.Selected.FrameRms.Count} 帧 · RMS {cameraReview.Selected.Rms:F3} px";
    }

    private async Task EnsureCamera(IProgress<string> progress)
    {
        await EnsureDetected(progress);
        if (FormalCamera == null) await EstimateCamera(progress);
    }

    private async Task EnsurePnp(IProgress<string> progress)
    {
        if (observed) return;
        await EnsureCamera(progress);
        Status.Text = "正在为每张有效照片求板位姿";
        var (board, detected, camera) = (data!.Board, detections!, FormalCamera!);
        await Task.Run(() => Calibration.Observe(board, detected, camera));
        observed = true;
        FrameTable.Items.Refresh();
        if (Selected?.CameraFromBoard == null)
            SelectFrame(detected.Frames.FirstOrDefault(f => f.CameraFromBoard != null));
        Status.Text = "已完成单帧 PnP";
    }

    private async Task EnsureHandEye(IProgress<string> progress)
    {
        if (handEye != null) return;
        await EnsurePnp(progress);
        Status.Text = "正在用有效标定帧求解手眼刚体变换";
        var detected = detections!;
        handEye = await Task.Run(() => Calibration.Fit(setup, detected));
        Status.Text = "已求出手眼变换与板安装关系";
    }

    private async Task EnsureVerification()
    {
        if (result != null) return;
        Status.Text = "正在用冻结的手眼变换预测各帧";
        var (dataset, detected, camera, fit) = (data!, detections!, FormalCamera!, handEye!);
        result = await Task.Run(() => Calibration.Verify(dataset, setup, detected, camera, fit));
        FrameTable.Items.Refresh();
        Status.Text = "已完成留出验证，可先观察橙圈，再显示实测";
    }

    private async Task Work(Func<IProgress<string>, Task> action)
    {
        if (busy) return;
        busy = true;
        Actions.IsEnabled = Steps.IsEnabled = FrameTable.IsEnabled = InspectorTabs.IsEnabled = false;
        NextButton.IsEnabled = false;
        BusyBar.Visibility = Visibility.Visible;
        try { await action(new Progress<string>(message => { if (busy) Status.Text = message; })); }
        finally
        {
            busy = false;
            Actions.IsEnabled = Steps.IsEnabled = FrameTable.IsEnabled = InspectorTabs.IsEnabled = true;
            BusyBar.Visibility = Visibility.Collapsed;
            RefreshLesson();
        }
    }

    private async void NextClicked(object sender, RoutedEventArgs e)
    {
        try
        {
            switch (Current)
            {
                case Lesson.Intrinsics:
                    await Work(async p => { await EnsureCamera(p); Steps.SelectedIndex++; });
                    break;
                case Lesson.Pnp:
                    if (observed) Steps.SelectedIndex++;
                    else await Work(EnsurePnp);
                    break;
                case Lesson.Robot:
                    Steps.SelectedIndex++;
                    break;
                case Lesson.HandEye:
                    if (handEye != null) Steps.SelectedIndex++;
                    else await Work(EnsureHandEye);
                    break;
                case Lesson.Validation:
                    if (result == null)
                    {
                        await Work(async p => { await EnsureHandEye(p); await EnsureVerification(); });
                        SelectFrame(result!.Holdout.First());
                    }
                    else
                    {
                        reveal = !reveal;
                        DetectedLayer.IsChecked = reveal;
                        RefreshLesson();
                    }
                    break;
            }
        }
        catch (Exception error) { ShowError(error); }
    }

    private void StepChanged(object sender, SelectionChangedEventArgs e)
    {
        if (Inspector == null) return;
        matrixChoice = 0;
        reveal = false;
        chartVisible = false;
        SetLayers();
        InspectorScroll.ScrollToTop();
        MethodScroll.ScrollToTop();
        RefreshLesson();
    }

    private void LoadFrames(List<Observation> frames)
    {
        string? previous = Selected?.Frame.Id;
        FrameTable.ItemsSource = frames;
        SelectFrame(frames.FirstOrDefault(f => f.Frame.Id == previous) ?? frames.FirstOrDefault());
        if (frames.Count == 0) FrameChanged(FrameTable, null!);
    }

    private void SelectFrame(Observation? obs)
    {
        if (obs == null) return;
        FrameTable.SelectedItem = obs;
        FrameTable.ScrollIntoView(obs);
    }

    private void FrameChanged(object sender, SelectionChangedEventArgs e)
    {
        if (Photo is null) return;
        reveal = false;
        if (Current == Lesson.Validation) DetectedLayer.IsChecked = false;
        var obs = Selected;
        string? path = obs?.Frame.Image;
        if (path != photoPath)
        {
            photoBitmap = null;
            photoPath = path;
            try { if (path != null) photoBitmap = Datasets.Image(path); }
            catch (Exception err) when (err is IOException or NotSupportedException or FileFormatException) { }
            Photo.ShowImage(photoBitmap);
            ResetComparisonCache();
        }
        if (!busy) RefreshLesson();
    }

    private void SetLayers()
    {
        DetectedLayer.IsChecked = Current != Lesson.Validation;
        PnpLayer.IsChecked = Current == Lesson.Pnp;
        PredictionLayer.IsChecked = Current == Lesson.Validation;
    }

    private void FitClicked(object sender, RoutedEventArgs e) => Photo.Fit();
    private void ActualPixelsClicked(object sender, RoutedEventArgs e) => Photo.ActualPixels();
    private void ZoomInClicked(object sender, RoutedEventArgs e) => Photo.ZoomFromCenter(120);
    private void ZoomOutClicked(object sender, RoutedEventArgs e) => Photo.ZoomFromCenter(-120);
    private void LayerClicked(object sender, RoutedEventArgs e) => RenderOverlays();
    private void ChartToggleClicked(object sender, RoutedEventArgs e)
    {
        chartVisible = ShowChart.IsChecked == true;
        RefreshSceneVisibility();
    }

    internal void ExportTo(string folder)
    {
        Reports.Export(result ?? throw new InvalidOperationException("请先完成标定。"), folder);
        Status.Text = "已导出到 " + folder;
    }

    internal void SavePreview(string path)
    {
        UpdateLayout();
        var bitmap = new RenderTargetBitmap((int)Math.Ceiling(ActualWidth), (int)Math.Ceiling(ActualHeight),
            96, 96, PixelFormats.Pbgra32);
        bitmap.Render(this);
        var encoder = new PngBitmapEncoder();
        encoder.Frames.Add(BitmapFrame.Create(bitmap));
        using var stream = File.Create(path);
        encoder.Save(stream);
    }

    private void ExportClicked(object sender, RoutedEventArgs e)
    {
        var dialog = new OpenFolderDialog { Title = "选择结果目录" };
        try
        {
            if (dialog.ShowDialog(this) == true)
                ExportTo(System.IO.Path.Combine(dialog.FolderName,
                    (setup == Setup.EyeInHand ? "眼在手上-" : "眼在手外-") + DateTime.Now.ToString("yyyyMMdd-HHmmss-fff")));
        }
        catch (Exception error) { ShowError(error); }
    }

    private void ShowError(Exception error)
    {
        Status.Text = error.Message;
        MessageBox.Show(this, error.Message, "手眼标定", MessageBoxButton.OK, MessageBoxImage.Warning);
    }

    private void WorstClicked(object sender, RoutedEventArgs e)
    {
        Steps.SelectedIndex = (int)Lesson.Validation;
        SelectFrame(result?.Holdout.MaxBy(f => f.Pixels));
    }

    private void ChartResized(object sender, SizeChangedEventArgs e) => RenderChart();

    private void RenderChart()
    {
        if (Chart is null) return;
        Chart.Children.Clear();
        var values = result?.Holdout.ToArray();
        if (values is not { Length: > 0 } || Chart.ActualWidth < 100 || Chart.ActualHeight < 65) return;
        var max = Math.Max(.01, values.Max(f => f.Pixels!.Value));
        var width = Chart.ActualWidth - 62;
        var height = Chart.ActualHeight - 49;
        AddLine(Chart, new(39,18), new(39,height+18), Brushes.LightSlateGray, 1);
        AddLine(Chart, new(39,height+18), new(width+39,height+18), Brushes.LightSlateGray, 1);
        AddText(Chart, $"{max:F1}", new(2,12));
        AddText(Chart, "0", new(14,height+10));
        AddText(Chart, "留出帧 · 像素 RMS · 点击柱形查看照片", new(42,height+22));
        for (int i = 0; i < values.Length; i++)
        {
            var f = values[i];
            double bar = width / values.Length;
            double h = Math.Max(1, height*f.Pixels!.Value/max);
            var rectangle = new Rectangle { Width = Math.Max(1,bar-2), Height=h,
                Fill = f == Selected ? Brushes.DarkOrange : Brushes.Teal,
                ToolTip = $"帧 {f.Frame.Id} · {f.Pixels:F2} px", Tag=f };
            Canvas.SetLeft(rectangle, 40+i*bar);
            Canvas.SetTop(rectangle, 18+height-h);
            Chart.Children.Add(rectangle);
        }
    }

    private void ChartClicked(object sender, MouseButtonEventArgs e)
    {
        if (e.OriginalSource is Rectangle { Tag: Observation obs }) SelectFrame(obs);
    }

    private static void AddText(Canvas canvas, string text, Point p, Brush? color = null)
    {
        var label = new TextBlock { Text=text, Foreground=color ?? Brushes.DarkSlateGray, FontSize=11 };
        Canvas.SetLeft(label,p.X); Canvas.SetTop(label,p.Y);
        canvas.Children.Add(label);
    }

    private static void AddLine(Canvas canvas, Point a, Point b, Brush color, double thickness, bool dashed = false)
    {
        var line = new Line { X1=a.X,Y1=a.Y,X2=b.X,Y2=b.Y,Stroke=color,StrokeThickness=thickness };
        if (dashed) line.StrokeDashArray = [3,2];
        canvas.Children.Add(line);
    }
}

