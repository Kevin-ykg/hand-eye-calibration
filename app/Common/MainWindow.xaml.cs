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
    private int radialChoice, tangentialChoice = 1;
    private DistortionFit? RequestedFit => radialChoice == 0 ? null : new(radialChoice-1,tangentialChoice*2);
    private IntrinsicsFit? intrinsicsFit => cameraReview?.Selected;
    private bool observed;
    private HandEyeFit? handEye;
    private Run? result;
    private readonly Dictionary<AccuracyTrial, AccuracyComparison> accuracyResults = new();
    private bool busy, reveal;
    private CancellationTokenSource? operation;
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
        SetupWorkspace();
        Loaded += FitStartupWindow;
        string mode = setup == Setup.EyeInHand ? "眼在手上" : "眼在手外";
        Heading.Text = Title = mode + " · 标定工作台";
        Direction.Text = setup == Setup.EyeInHand ? "手眼结果   相机 → 机器人末端" : "手眼结果   相机 → 机器人基座";
        Photo.PointPicked += index => { point = index; RefreshPoint(); };
        Photo.ViewChanged += () => ZoomLevel.Text = $"{Photo.PixelScale:P0}";
        Photo.PixelPositionChanged += RefreshPixelReadout;
        Photo.MouseLeave += (_,_) => SetPixelReadout(null);
        Deactivated += (_,_) => SetPixelReadout(null);
        AddHandler(Keyboard.PreviewKeyDownEvent,new KeyEventHandler(PixelKeyChanged),handledEventsToo:true);
        AddHandler(Keyboard.PreviewKeyUpEvent,new KeyEventHandler(PixelKeyChanged),handledEventsToo:true);
        RefreshLesson();
    }

    private void PixelKeyChanged(object sender, KeyEventArgs e)
    {
        if (e.Key is Key.LeftCtrl or Key.RightCtrl) RefreshPixelReadout();
    }

    private void RefreshPixelReadout() => SetPixelReadout(
        Photo.IsMouseOver && (Keyboard.Modifiers & ModifierKeys.Control) != 0
            ? Photo.ReadPixel(Mouse.GetPosition(Photo)) : null);

    private void SetPixelReadout(PhotoPixel? pixel)
    {
        string value = pixel is {} p ? $"{p.Caption}  ({p.U}, {p.V})   RGB ({p.R}, {p.G}, {p.B})" : "";
        if (PixelReadout.Text == value) return;
        PixelReadout.Text = value;
        PixelReadout.Visibility = pixel.HasValue ? Visibility.Visible : Visibility.Collapsed;
        PhotoHint.Visibility = pixel.HasValue || ActualWidth < 1150 ? Visibility.Collapsed : Visibility.Visible;
    }

    internal void LoadSample() => SetData(Datasets.Sample(setup));

    private void WorkcellClicked(object sender, RoutedEventArgs e)
    {
        try
        {
            var window = new WorkcellWindow(setup,result==null ? null : CalibrationArtifact.FromRun(result)) { Owner = this };
            window.ShowDialog();
        }
        catch (Exception error) { ShowError(error); }
    }

    private async void SampleClicked(object sender, RoutedEventArgs e)
    {
        try { await OpenDataset(() => Datasets.Sample(setup)); }
        catch (Exception error) { ShowError(error); }
    }

    private async void ImportClicked(object sender, RoutedEventArgs e)
    {
        var dialog = new ImportWindow { Owner = this };
        try
        {
            if (dialog.ShowDialog() == true)
            {
                var (folder,csv,options) = (dialog.Folder,dialog.PoseFile,dialog.Options);
                await OpenDataset(() => Datasets.Import(folder,csv,options));
                source=new(folder,csv,options);
            }
        }
        catch (Exception error) { ShowError(error); }
    }

    private Task OpenDataset(Func<Dataset> read) => Work(async progress =>
    {
        var token = operation!.Token;
        var next = await Timed("read",read,token);
        Detections found;
        try { found = await Timed("detect",() => Calibration.Detect(next,progress,token),token); }
        catch (InvalidDataException error) when (next.Issues.Count > 0)
        {
            throw new InvalidDataException(error.Message + "\n\n" +
                string.Join("\n",next.Issues.Take(12)),error);
        }
        token.ThrowIfCancellationRequested();
        SetData(next);
        detections = found;
        LoadFrames(found.Frames);
        await CheckImages(progress);
    });

    private void SetData(Dataset dataset)
    {
        FrameTable.ItemsSource=null;
        priorValidation=null;
        fkDemo=false;
        changes.Clear();
        source=null;
        Analysis.SelectedIndex=0;
        ClearPreviews();
        data = dataset;
        detections = null;
        observed = reveal = false;
        cameraReview = null;
        radialChoice = 0;
        tangentialChoice = 1;
        handEye = null;
        result = null;
        accuracyResults.Clear();
        stability=null;
        point = 0;
        pairSecond = null;
        comparison = dataset.ImagesOnly && dataset.Camera != null ? 1 : 0;
        ResetComparisonCache();
        coverageZoom = sceneZoom = 1;
        coveragePan = scenePan = default;
        (yaw,pitch) = (-.65,.62);
        chartVisible = false;
        Steps.SelectedIndex = 0;
        foreach (var step in Steps.Items.OfType<ListBoxItem>().Skip(1)) step.IsEnabled = !dataset.ImagesOnly;
        string count = dataset.ImagesOnly ? $"{dataset.Frames.Count} 张图像" : $"{dataset.Frames.Count} 组配对";
        DatasetTitle.Text = $"{dataset.Name}  ·  {count}";
        Direction.Text = dataset.ImagesOnly ? "仅相机标定 · 原图像素" :
            setup == Setup.EyeInHand ? $"手眼结果   相机 → {dataset.EndName}" : "手眼结果   相机 → 基座";
        Issues.Text = dataset.Issues.Count == 0 ? (dataset.ImagesOnly ? "按文件名读取图像。" : "配对完整。") : string.Join(Environment.NewLine, dataset.Issues);
        ImportNotes.IsExpanded = dataset.Issues.Count > 0;
        Status.Text = "已载入 " + count;
        var frames = dataset.Frames.Select(f => new Observation(f, f.CameraHoldout) { Status = "待检测" }).ToList();
        LoadFrames(frames);
        SelectFrame(frames.FirstOrDefault(f => f.HeldOut));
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
        if (data?.ImagesOnly == true)
        {
            await EnsureCamera(p);
            comparison = 1;
            Status.Text = "已显示原图与去畸变对照";
            return;
        }
        await EnsureHandEye(p);
        await EnsureVerification();
        Steps.SelectedIndex = (int)Lesson.Validation;
        SelectFrame(result!.Holdout.First());
    });

    private async Task EnsureDetected(IProgress<string> progress)
    {
        if (detections != null) return;
        var dataset = data ?? throw new InvalidOperationException("请先加载数据。");
        var token = operation?.Token ?? default;
        var found = await Timed("detect",() => Calibration.Detect(dataset,progress,token),token);
        token.ThrowIfCancellationRequested();
        detections = found;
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
        var model = RequestedFit;
        var token = operation?.Token ?? default;
        var review = await Timed("intrinsics",() => IntrinsicsReview.Calculate(board,detected,reference,model),token);
        token.ThrowIfCancellationRequested();
        cameraReview = review;
        Status.Text = $"相机参数估计完成 · {cameraReview.Selected.FrameRms.Count} 帧 · RMS {cameraReview.Selected.Rms:F3} px" +
            (detected.Quality.Passed ? "" : " · 请查看采集质量提示");
    }

    private async Task CheckImages(IProgress<string> progress)
    {
        await EnsureDetected(progress);
        Status.Text = detections!.Quality.Passed ? "图像质量检查通过，可以估计内参" :
            "图像质量有待改进，仍可估计内参。补拍建议见第一步";
    }

    private void ChangeFit(int radial, int tangential)
    {
        if ((radial,tangential) == (radialChoice,tangentialChoice)) return;
        (radialChoice,tangentialChoice) = (radial,tangential);
        comparison = 0;
        cameraReview = null;
        ResetComparisonCache();
        if (data?.Camera == null && detections != null)
        {
            observed = reveal = false;
            handEye = null;
            result = null;
            accuracyResults.Clear();
            stability=null;
            priorValidation=null;
            foreach (var obs in detections.Frames)
            {
                obs.CameraFromBoard = obs.RotationVector = obs.Reprojected = obs.Predicted = obs.PredictedPose = null;
                obs.Millimetres = obs.Degrees = obs.Pixels = null;
                if (obs.Detected != null) obs.Status = obs.Excluded?"已停用":"已检测";
            }
            FrameTable.Items.Refresh();
        }
        Status.Text = "已选择新的试算模型";
        RefreshLesson();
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
        var token = operation?.Token ?? default;
        var working = detected with { Frames = detected.Frames.Select(frame => frame.Copy()).ToList() };
        await Timed("pnp",() => { Calibration.Observe(board,working,camera,token); return working; },token);
        token.ThrowIfCancellationRequested();
        detections = working;
        observed = true;
        LoadFrames(working.Frames);
        if (Selected?.CameraFromBoard == null)
            SelectFrame(working.Frames.FirstOrDefault(f => f.CameraFromBoard != null));
        Status.Text = "已完成单帧 PnP";
    }

    private async Task EnsureHandEye(IProgress<string> progress)
    {
        if (data?.ImagesOnly == true) throw new InvalidOperationException("手眼求解需要配对的机器人位姿。");
        if (handEye != null) return;
        await EnsurePnp(progress);
        Status.Text = "正在用有效标定帧求解手眼刚体变换";
        var detected = detections!;
        var token = operation?.Token ?? default;
        var fit = await Timed("park",() => Calibration.Fit(setup,detected),token);
        token.ThrowIfCancellationRequested();
        handEye = fit;
        Status.Text = "已求出手眼变换与板安装关系";
    }

    private async Task EnsureVerification()
    {
        if (result != null) return;
        Status.Text = "正在用冻结的手眼变换预测各帧";
        var (dataset, detected, camera, fit) = (data!, detections!, FormalCamera!, handEye!);
        var token = operation?.Token ?? default;
        var working = detected with { Frames = detected.Frames.Select(frame => frame.Copy()).ToList() };
        var verified = await Timed("validation",() => Calibration.Verify(dataset,setup,working,camera,fit,token),token);
        token.ThrowIfCancellationRequested();
        result = verified;
        detections = working;
        LoadFrames(working.Frames);
        Status.Text = Teaching.IsChecked==true ? "已完成留出验证，可先观察橙圈，再显示实测" :
            "留出验证完成 · 点击误差柱或右侧指标定位对应帧";
    }

    private async Task Work(Func<IProgress<string>, Task> action)
    {
        if (busy) return;
        busy = true;
        elapsed.Restart();
        Scope.IsEnabled=ToggleFrame.IsEnabled=Teaching.IsEnabled=false;
        using var cancellation = new CancellationTokenSource();
        operation = cancellation;
        Actions.IsEnabled = Steps.IsEnabled = FrameTable.IsEnabled = InspectorTabs.IsEnabled = false;
        NextButton.IsEnabled = false;
        BusyBar.Visibility = Visibility.Visible;
        CancelWorkButton.IsEnabled = true;
        CancelWorkButton.Visibility = Visibility.Visible;
        try { await action(new Progress<string>(message =>
            { if (operation == cancellation && !cancellation.IsCancellationRequested) ProgressText(message); })); }
        finally
        {
            operation = null;
            busy = false;
            elapsed.Stop();
            UpdateResources();
            Scope.IsEnabled=Teaching.IsEnabled=true;
            Actions.IsEnabled = Steps.IsEnabled = FrameTable.IsEnabled = InspectorTabs.IsEnabled = true;
            BusyBar.Visibility = Visibility.Collapsed;
            CancelWorkButton.Visibility = Visibility.Collapsed;
            RefreshLesson();
        }
    }

    private void CancelWorkClicked(object sender, RoutedEventArgs e)
    {
        CancelWorkButton.IsEnabled = false;
        operation?.Cancel();
        Status.Text = "已请求取消，等待当前计算返回";
    }

    private async void NextClicked(object sender, RoutedEventArgs e)
    {
        try
        {
            switch (Current)
            {
                case Lesson.Intrinsics:
                    if (data?.ImagesOnly == true)
                    {
                        await Work(async p => { await EnsureCamera(p); comparison = comparison == 1 ? 0 : 1; });
                        break;
                    }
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
        reveal = Current==Lesson.Validation && Teaching.IsChecked!=true;
        chartVisible = reveal;
        SetLayers();
        InspectorScroll.ScrollToTop();
        MethodScroll.ScrollToTop();
        RefreshLesson();
    }

    private void LoadFrames(List<Observation> frames)
    {
        string? previous = Selected?.Frame.Id;
        Scope.SelectedIndex=0;
        FrameTable.ItemsSource = frames;
        SelectFrame(frames.FirstOrDefault(f => f.Frame.Id == previous) ?? frames.FirstOrDefault());
        if (frames.Count == 0) FrameChanged(FrameTable, null!);
    }

    private void SelectFrame(Observation? obs)
    {
        if (obs == null) return;
        if (!FrameTable.Items.Contains(obs)) Scope.SelectedIndex=0;
        FrameTable.SelectedItem = obs;
        FrameTable.ScrollIntoView(obs);
    }

    private void FrameChanged(object sender, SelectionChangedEventArgs e)
    {
        if (Photo is null) return;
        reveal=Current==Lesson.Validation && Teaching.IsChecked!=true;
        if(Current==Lesson.Validation) DetectedLayer.IsChecked=reveal;
        var obs = Selected;
        string? path = obs?.Frame.Image;
        if (path != photoPath)
        {
            RequestImage(path);
        }
        if (!busy && !decodeTask.IsCompleted) { UpdateFrameDetails(); if(!cameraPanelReady || data?.ImagesOnly==true) Inspector.Children.Clear(); }
        else if (!busy) RefreshLesson();
    }

    private void SetLayers()
    {
        DetectedLayer.IsChecked = Current != Lesson.Validation || reveal;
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
        if (data?.ImagesOnly == true)
        {
            var camera = FormalCamera ?? throw new InvalidOperationException("请先取得相机参数。");
            Directory.CreateDirectory(folder);
            File.WriteAllText(System.IO.Path.Combine(folder,"camera.json"),System.Text.Json.JsonSerializer.Serialize(camera,
                new System.Text.Json.JsonSerializerOptions { WriteIndented = true }));
        }
        else
        {
            Reports.Export(result ?? throw new InvalidOperationException("请先完成标定。"),folder);
            if(accuracyResults.Count>0 || stability!=null)
                WorkcellFiles.Save(System.IO.Path.Combine(folder,"experiments.json"),new{
                    Official="Park", CalibrationVersion=CalibrationArtifact.FromRun(result).Version,
                    Trials=accuracyResults,Stability=stability?.Value });
        }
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
                    (data?.ImagesOnly == true ? "相机参数-" : setup == Setup.EyeInHand ? "眼在手上-" : "眼在手外-") + DateTime.Now.ToString("yyyyMMdd-HHmmss-fff")));
        }
        catch (Exception error) { ShowError(error); }
    }

    private void ShowError(Exception error)
    {
        if (error is OperationCanceledException) { Status.Text = "已取消处理"; return; }
        Status.Text = error.Message;
        MessageBox.Show(this, error.Message, "手眼标定", MessageBoxButton.OK, MessageBoxImage.Warning);
    }

    private void WorstClicked(object sender, RoutedEventArgs e)
    {
        Locate(result?.Holdout.MaxBy(Score));
    }

    private void ChartResized(object sender, SizeChangedEventArgs e) => RenderChart();

    private void RenderChart()
    {
        if (Chart is null) return;
        Chart.Children.Clear();
        if(!chartVisible)return;
        var values = result?.Holdout.ToArray();
        if (values is not { Length: > 0 } || Chart.ActualWidth < 100 || Chart.ActualHeight < 65) return;
        var max = Math.Max(.01, values.Max(Score));
        var width = Chart.ActualWidth - 62;
        var height = Chart.ActualHeight - 49;
        AddLine(Chart, new(39,18), new(39,height+18), Brushes.LightSlateGray, 1);
        AddLine(Chart, new(39,height+18), new(width+39,height+18), Brushes.LightSlateGray, 1);
        AddText(Chart, max<1?$"{max:F3}":$"{max:F1}", new(0,6));
        AddText(Chart, "0", new(14,height+10));
        AddText(Chart, $"留出帧 · {Metric.Text} · 点击定位", new(42,height+22));
        for (int i = 0; i < values.Length; i++)
        {
            var f = values[i];
            double bar = width / values.Length;
            double h = Math.Max(1, height*Score(f)/max);
            var rectangle = new Rectangle { Width = Math.Max(1,bar-2), Height=h,
                Fill = f == Selected ? Brushes.DarkOrange : Brushes.Teal,
                ToolTip = $"帧 {f.Frame.Id} · {Score(f):F3} {Metric.Text}", Tag=f };
            Canvas.SetLeft(rectangle, 40+i*bar);
            Canvas.SetTop(rectangle, 18+height-h);
            Chart.Children.Add(rectangle);
            string label=bar>=72?$"{f.Frame.Id}  {Score(f):F2}":f.Frame.Id;
            if(bar>=label.Length*8+4) AddText(Chart,label,new(41+i*bar,height-h));
        }
    }

    private void ChartClicked(object sender, MouseButtonEventArgs e)
    {
        if (e.OriginalSource is Rectangle { Tag: Observation obs }) Locate(obs);
    }

    private static void AddText(Canvas canvas, string text, Point p, Brush? color = null)
    {
        var label = new TextBlock { Text=text, Foreground=color ?? Brushes.DarkSlateGray, FontSize=13, IsHitTestVisible=false };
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

