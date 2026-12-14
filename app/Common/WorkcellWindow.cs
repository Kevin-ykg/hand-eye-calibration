using System.Globalization;
using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using Microsoft.Win32;

namespace HandEyes;

internal sealed partial class WorkcellWindow : Window
{
    private readonly Setup mode;
    private Workcell? cell;
    private ExposurePose? exposure;
    private SpatialTarget? spatial;
    private GraspCandidate? candidate;
    private BitmapSource? image;
    private string? imageId;
    private bool updating;
    private readonly PhotoViewport photo = new() { MinHeight = 280 };
    private readonly TabControl tabs = new();
    private readonly CopyText header = Readout(), notice = Readout(), poseInfo = Readout(),
        positions = Readout(), matrices = Readout(), changeInfo = Readout(), graspError = Readout();
    private readonly TextBox name = new(), baseId = new(), captureTool = new(), graspTool = new(),
        cameraId = new(), lens = new(), focus = new(), roi = new(),
        grasp = new(), flange = new(), approach = new(), retreat = new(), rectK = new(), frame = new();
    private readonly ComboBox end = Choices("请选择", "flange", "tool"), domain = Choices("原图 · raw", "校正图 · rectified");
    private readonly Button exportGrasp = new() { Content = "导出候选 JSON", IsEnabled = false };
    private readonly Button checkCalibration = new() { Content = "用当前标定试跑", IsEnabled = false };
    private readonly CopyText inputStatus = Caption("先加载标定结果，或运行教学样例。");

    internal WorkcellWindow(Setup mode, CalibrationArtifact? current)
    {
        this.mode = mode;
        Title = mode == Setup.EyeInHand ? "工位应用 · 眼在手上" : "工位应用 · 眼在手外";
        Width = Math.Min(1240,SystemParameters.WorkArea.Width); Height = Math.Min(880,SystemParameters.WorkArea.Height); MinWidth = Math.Min(760,Width); MinHeight = Math.Min(490,Height); FontSize = 14;
        WindowStartupLocation = WindowStartupLocation.CenterOwner;
        Background = new SolidColorBrush(Color.FromRgb(238,245,249));
        FontFamily = new FontFamily("Microsoft YaHei UI");
        UseLayoutRounding = true;
        Loaded += (_,_) =>
        {
            foreach (var type in new[] {typeof(Button),typeof(GridSplitter),typeof(TextBlock)})
                if (Owner?.TryFindResource(type) is Style style) Resources[type] = style;
        };

        var root = new DockPanel { Margin = new Thickness(12) };
        var top = new StackPanel();
        header.FontSize = 16;
        header.FontWeight = FontWeights.SemiBold;
        header.Foreground=Brushes.White;
        top.Children.Add(new Border{Background=new SolidColorBrush(Color.FromRgb(15,49,68)),Child=header,
            Padding=new Thickness(14,5,14,5),CornerRadius=new CornerRadius(6)});
        var calibrationStep = new StackPanel();
        calibrationStep.Children.Add(Row(Button("1  加载标定结果…",() => PickFile("标定结果 JSON|*.json",LoadCalibration)),
            Button("运行教学样例",LoadTeaching),checkCalibration,Button("工位配置",ShowConfiguration),
            Button("打开工位…",()=>PickFile("工位 JSON|*.json",OpenStation)),
            Button("保存配置…",()=>SaveFile("workcell.json",SaveStation))));
        checkCalibration.Click += (_,_) => Act(RunCalibrationCheck);
        calibrationStep.Children.Add(notice);
        top.Children.Add(StepCard(calibrationStep));
        DockPanel.SetDock(top,Dock.Top);
        root.Children.Add(top);
        root.Children.Add(tabs);
        tabs.BorderThickness=new Thickness(0);
        tabs.Items.Add(new TabItem { Header = "工位配置", Content = Configuration() });
        tabs.Items.Add(new TabItem { Header = "抓取换算", Content = GraspView() });
        tabs.Items.Add(new TabItem { Header = "三维运动演示", Content = MotionView() });
        tabs.Items.Add(new TabItem { Header="工作平面",Content=PlaneView() });
        tabs.Items.Add(new TabItem { Header="现场验收",Content=AcceptanceView() });
        tabs.SelectionChanged+=(_,_)=>{if(tabs.SelectedIndex!=2)playback.Stop();};
        tabs.SelectedIndex = 1;
        Closed += (_,_) => playback.Stop();
        Content = root;
        photo.ImageClicked += ChoosePixel;
        foreach (var field in new[] {name,baseId,captureTool,graspTool,cameraId,lens,focus,roi,grasp,
            flange,approach,retreat,rectK,frame})
            field.TextChanged += (_,_) => InvalidateOutputs();
        foreach (var field in new[] {baseId,captureTool,cameraId,lens,focus,roi,frame})
            field.TextChanged += (_,_) => ClearBasePoint();
        foreach(var field in new[]{baseId,captureTool,graspTool,cameraId,lens,focus,roi,flange,grasp,rectK})
            field.TextChanged+=(_,_)=>DiscardTrials();
        end.SelectionChanged += (_,_) => { ClearBasePoint(); InvalidateOutputs(); DiscardTrials(); };
        domain.SelectionChanged += (_,_) =>
        {
            if (!updating)
            {
                ResetFeaturePixels();
                InvalidateOutputs();
                DrawPixels();
            }
        };
        exportGrasp.Click += (_,_) => Act(() => SaveFile("grasp-candidate.json",ExportCandidate));
        if (current != null) UseCalibration(current.Validate(mode));
        else header.Text = "加载导出的标定结果，或运行 UR5 教学样例";
        UpdateInputStatus();
    }

    private UIElement Configuration()
    {
        var panel = new StackPanel { Margin = new Thickness(18,12,20,16), MaxWidth = 780,
            HorizontalAlignment = HorizontalAlignment.Left };
        Add(panel,"工位名称",name); Add(panel,"基座 ID",baseId);
        Add(panel,"相机 ID",cameraId); Add(panel,"镜头",lens); Add(panel,"焦点",focus); Add(panel,"ROI（x y 宽 高 px）",roi);
        if (mode == Setup.EyeInHand)
        {
            Add(panel,"标定用末端坐标系",end); Add(panel,"标定用 TCP ID",captureTool);
        }
        Add(panel,"实际抓取 TCP ID",graspTool);
        panel.Children.Add(changeInfo);
        panel.Children.Add(Row(Button("更新工位配置",() => ApplyEditor()),
            Button("记录相机重装",() => Flag(extrinsics:true)),
            Button("记录工具更换",() => Flag(tool:true)),
            Button("确认已复核",() => { ApplyEditor(confirm:true); InvalidateOutputs(); })));
        panel.Children.Add(new Separator());
        panel.Children.Add(Caption("可选矩阵输入。均按 4×4 行优先填写，平移使用 mm。使用六参数输入时，可直接在抓取换算步骤 3 设置。"));
        Add(panel,"抓取 TCP → 工件",grasp,4);
        Add(panel,"抓取 TCP → 法兰（可选）",flange,4);
        Add(panel,"预抓取距离 (mm)",approach);
        Add(panel,"撤离距离 (mm)",retreat);
        Add(panel,"校正图 K（可选 3×3）",rectK,3);
        panel.Children.Add(Caption("在「抓取换算」选择撤离方向。校正图须保持标定相机的坐标轴和图像尺寸。默认使用原 K；外部校正如改变 K，请填写实际值。"));
        return Scroll(panel);
    }

    private void Load(Workcell value)
    {
        var validated = value.Validate(mode);
        updating = true;
        cell = validated;
        ResetTeaching();
        ClearStationInputs(validated);
        (exposure,spatial,image,imageId) = (null,null,null,null);
        ClearBasePoint();
        photo.ShowImage(null);
        photo.ShowOverlays(null,null,null,null,-1,null);
        poseInfo.Text = frame.Text = "";
        domain.SelectedIndex = 0;
        PopulateEditor();
        updating = false;
        InvalidateOutputs();
        notice.Text = cell.Calibration.Demo ? "演示工位 · 样例结果用于核对计算与操作流程" : "";
    }

    private void PopulateEditor()
    {
        var s = cell!;
        (name.Text,baseId.Text,captureTool.Text,graspTool.Text) = (s.Name,s.BaseId,s.CaptureToolId,s.GraspToolId);
        (cameraId.Text,lens.Text,focus.Text,roi.Text) = (s.CameraId,s.Lens,s.Focus,s.Roi == null ? "" : string.Join(" ",s.Roi));
        end.SelectedIndex = (s.Calibration.EndFrame.Length > 0 ? s.Calibration.EndFrame : s.CaptureEndFrame) switch
        { "flange" => 1, "tool" => 2, _ => 0 };
        end.IsEnabled = s.Calibration.EndFrame.Length == 0;
        (grasp.Text,flange.Text) = (MatrixText(s.WorkpieceFromGraspTcp),MatrixText(s.FlangeFromGraspTcp));
        (approach.Text,retreat.Text) = (N(s.ApproachMm),N(s.RetreatMm));
        rectK.Text = MatrixText(s.RectifiedK,3);
        UpdateHeader();
    }

    private Workcell ApplyEditor(bool confirm = false)
    {
        var previous = cell ?? throw new InvalidDataException("请先加载标定结果或运行教学样例。");
        int[]? bounds = string.IsNullOrWhiteSpace(roi.Text) ? null : VectorValues(roi.Text,4,"ROI").Select(x =>
            x == Math.Truncate(x) ? checked((int)x) : throw new InvalidDataException("ROI 须为整数像素。")).ToArray();
        var edited = previous with
        {
            Name = name.Text.Trim(), BaseId = baseId.Text.Trim(), CameraId = cameraId.Text.Trim(),
            Lens = lens.Text.Trim(), Focus = focus.Text.Trim(), Roi = bounds,
            CaptureEndFrame = end.SelectedIndex < 1 ? "" : (string)end.SelectedItem,
            CaptureToolId = captureTool.Text.Trim(), GraspToolId = graspTool.Text.Trim(),
            WorkpieceFromGraspTcp = VectorValues(grasp.Text,16,"抓取 TCP → 工件"),
            FlangeFromGraspTcp = OptionalMatrix(flange), ApproachMm = WorkcellFiles.Number(approach.Text,"预抓取距离"),
            RetreatMm = WorkcellFiles.Number(retreat.Text,"撤离距离"),
            RectifiedK = string.IsNullOrWhiteSpace(rectK.Text) ? null : VectorValues(rectK.Text,9,"校正图 K")
        };
        bool Changed(string oldValue,string newValue) => !string.IsNullOrEmpty(oldValue) && oldValue != newValue;
        int[] fullImage = [0,0,previous.Calibration.Camera.Width,previous.Calibration.Camera.Height];
        bool roiChanged = !(previous.Roi ?? fullImage).SequenceEqual(edited.Roi ?? fullImage);
        edited = edited with
        {
            ReviewIntrinsics = !confirm && (previous.ReviewIntrinsics ||
                Changed(previous.CameraId,edited.CameraId) || Changed(previous.Lens,edited.Lens) ||
                Changed(previous.Focus,edited.Focus) || roiChanged),
            ReviewExtrinsics = !confirm && (previous.ReviewExtrinsics || Changed(previous.CameraId,edited.CameraId) ||
                Changed(previous.BaseId,edited.BaseId) || Changed(previous.CaptureEndFrame,edited.CaptureEndFrame) ||
                Changed(previous.CaptureToolId,edited.CaptureToolId)),
            ReviewTool = !confirm && (previous.ReviewTool || Changed(previous.GraspToolId,edited.GraspToolId) ||
                previous.FlangeFromGraspTcp != null && !(edited.FlangeFromGraspTcp ?? []).SequenceEqual(previous.FlangeFromGraspTcp))
        };
        cell = edited.Validate(mode);
        UpdateHeader();
        UpdateInputStatus();
        return cell;
    }

    private void Flag(bool extrinsics = false, bool tool = false)
    {
        var value = ApplyEditor();
        cell = value with { ReviewExtrinsics = value.ReviewExtrinsics || extrinsics, ReviewTool = value.ReviewTool || tool };
        DiscardTrials();
        if (extrinsics) ClearBasePoint();
        InvalidateOutputs();
        UpdateHeader();
    }

    private void UpdateHeader()
    {
        var s = cell!;
        header.Text = $"{s.Name}  ·  标定 {s.Calibration.Version}  ·  {s.Calibration.Camera.Width} × {s.Calibration.Camera.Height} px";
        var review = new List<string>();
        if (s.ReviewIntrinsics) review.Add("相机内参");
        if (s.ReviewExtrinsics) review.Add("手眼外参");
        if (s.ReviewTool) review.Add("工具关系");
        changeInfo.Text = review.Count == 0
            ? $"标定数据 {s.Calibration.Dataset}  ·  靶板实测间距 {s.Calibration.SpacingMm:G} mm"
            : "待复核 " + string.Join("、",review);
    }

    private static double[]? OptionalMatrix(TextBox field) => string.IsNullOrWhiteSpace(field.Text) ? null :
        VectorValues(field.Text,16,"矩阵");
    private static double[] VectorValues(string input, int count, string label)
    {
        var values = Datasets.Numbers(input.Replace('\r',' ').Replace('\n',' ')).ToArray();
        if (values.Length != count || values.Any(v => !double.IsFinite(v)))
            throw new InvalidDataException($"{label}须填写 {count} 个有限数值。");
        return values;
    }
    private static string N(double? n) => n?.ToString("G17",CultureInfo.InvariantCulture) ?? "";
    private static string MatrixText(double[]? m, int width = 4) => m == null ? "" :
        string.Join(Environment.NewLine,m.Chunk(width).Select(row => string.Join(" ",row.Select(v => N(v)))));
    private static CopyText Readout() => new() { Margin = new Thickness(0,5,0,5), TextWrapping = TextWrapping.Wrap };
    private static CopyText Caption(string text) { var label = Readout(); label.Text = text; return label; }
    private static ComboBox Choices(params string[] values) => new() { ItemsSource = values, SelectedIndex = 0 };
    private static ScrollViewer Scroll(UIElement element) => new() { Content = element, VerticalScrollBarVisibility = ScrollBarVisibility.Auto };
    private static WrapPanel Row(params UIElement[] controls)
    {
        var row = new WrapPanel();
        foreach (var control in controls) row.Children.Add(control);
        return row;
    }
    private static void Add(Panel p,string label,FrameworkElement value,int lines = 1)
    {
        var row = new DockPanel { Margin = new Thickness(0,3,0,3) };
        var caption = Caption(label); caption.Width = 161;
        DockPanel.SetDock(caption,Dock.Left);
        row.Children.Add(caption);
        if (value is TextBox text) { text.AcceptsReturn = lines > 1; text.MinLines = lines; }
        value.MinWidth = 120;
        row.Children.Add(value);
        p.Children.Add(row);
    }
    private Button Button(string label,Action run,CopyText? errors = null)
    {
        var button = new Button { Content = label, Padding = new Thickness(8,4,8,4), Margin = new Thickness(0,2,6,2) };
        button.Click += (_,_) => Act(run,errors);
        return button;
    }
    private void Act(Action run,CopyText? errors = null)
    {
        var feedback = errors ?? notice;
        try { feedback.Text = ""; run(); }
        catch (Exception error) { feedback.Text = error.Message; }
    }
    private void PickFile(string filter,Action<string> read)
    {
        var dialog = new OpenFileDialog { Filter = filter };
        if (dialog.ShowDialog(this) == true) read(dialog.FileName);
    }
    private void SaveFile(string filename, Action<string> save,string filter = "JSON|*.json")
    {
        var dialog = new SaveFileDialog { FileName = filename, Filter = filter };
        if (dialog.ShowDialog(this) == true) { save(dialog.FileName); notice.Text = $"已保存 {dialog.FileName}"; }
    }
}
