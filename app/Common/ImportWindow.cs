using System.Globalization;
using System.IO;
using System.Windows;
using System.Windows.Controls;
using Microsoft.Win32;

namespace HandEyes;

internal sealed partial class ImportWindow : Window
{
    private readonly TextBox folder = new();
    private readonly TextBox validationFolder = new();
    private readonly TextBox poseFile = new();
    private readonly TextBox cameraPath = new();
    private readonly TextBox cameraId = new(), lens = new(), focus = new(), roi = new(),
        baseId = new(), toolId = new(), skew = new() { Text = "20" };
    private readonly ComboBox importMode = Choices("手眼标定 · 图像与位姿", "仅相机标定 · 图像");
    private readonly ComboBox recordedEnd = Choices("按原记录末端", "法兰", "工具 TCP");
    private readonly TextBox toolMatrix = new() { AcceptsReturn = true, MinLines = 2, MaxLines = 5,
        FontFamily = new System.Windows.Media.FontFamily("Consolas"), VerticalScrollBarVisibility = ScrollBarVisibility.Auto };
    private readonly TextBox columns = new() { Text = "4" };
    private readonly TextBox rows = new() { Text = "3" };
    private readonly TextBox spacing = new() { Text = "50" };
    private readonly CopyText spacingLabel = new();
    private readonly ComboBox format = Choices("4×4 齐次矩阵（行优先）", "XYZ 与欧拉角", "XYZ 与旋转向量");
    private readonly ComboBox units = Choices("毫米 (mm)", "米 (m)");
    private readonly ComboBox angle = Choices("度 (°)", "弧度 (rad)");
    private readonly ComboBox direction = Choices("末端 → 基座", "基座 → 末端（导入时取逆）");
    private readonly ComboBox order = Choices("XYZ", "XZY", "YXZ", "YZX", "ZXY", "ZYX");
    private readonly ComboBox euler = Choices("固定轴（外旋）", "移动轴（内旋）");
    private readonly ComboBox pattern = Choices("棋盘格", "非对称圆点阵列", "ChArUco（ROS-Industrial 样例板）");
    private readonly ComboBox preset = Choices("自定义尺寸", "METRIC 棋盘 · 4 × 3 · 50 mm",
        "Koide 非对称圆点 · 4 × 11 · 32 mm", "Cal2 棋盘 · 4 × 7 · 33 mm", "Udacity 棋盘 · 9 × 6 · 格长未提供",
        "ROS-Industrial ChArUco · 4 × 6 · 36.195 mm","KUKA-1 棋盘 · 28 × 17 · 20 mm");
    private readonly CopyText boardHint = new() { TextWrapping = TextWrapping.Wrap, Margin = new Thickness(145,0,0,8) };
    private readonly CopyText error = new() { Foreground = System.Windows.Media.Brushes.Firebrick, TextWrapping = TextWrapping.Wrap };

    public string Folder => folder.Text.Trim();
    public string PoseFile => poseFile.Text.Trim();
    public ImportOptions Options { get; private set; } = null!;

    public ImportWindow()
    {
        Title = "导入实拍图像与机器人位姿";
        Width = Math.Min(750,SystemParameters.WorkArea.Width);
        Background=System.Windows.Media.Brushes.White;
        FontFamily=new System.Windows.Media.FontFamily("Microsoft YaHei UI");
        FontSize = 15;
        Height = Math.Min(840,SystemParameters.WorkArea.Height);
        MinHeight = 490;
        WindowStartupLocation = WindowStartupLocation.CenterOwner;
        var root=new DockPanel();
        var pane = new StackPanel { Margin = new Thickness(20), };
        pane.Children.Add(new CopyText
        {
            Text = "手眼模式按照片文件名与 CSV 的 id 配对。仅相机模式直接读取图像目录。内参留空时由标定组估计。",
            TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0,0,0,12)
        });
        void Band(string title)=>pane.Children.Add(new TextBlock{Text=title,FontWeight=FontWeights.SemiBold,
            Padding=new Thickness(10,6,10,6),Margin=new Thickness(0,5,0,9),
            Background=new System.Windows.Media.SolidColorBrush(System.Windows.Media.Color.FromRgb(226,240,244)),
            Foreground=System.Windows.Media.Brushes.DarkSlateGray});
        void Add(string name, FrameworkElement element, Action? browse = null, CopyText? fieldLabel = null)
        {
            var line = new DockPanel { Margin = new Thickness(0,0,0,7) };
            var label = fieldLabel ?? new CopyText();
            label.Text = name;
            label.Width = 145;
            label.VerticalAlignment = VerticalAlignment.Center;
            DockPanel.SetDock(label, Dock.Left);
            line.Children.Add(label);
            if (browse != null)
            {
                var button = new Button { Content = "浏览…", Width = 65, Margin = new Thickness(6,0,0,0) };
                button.Click += (_, _) => browse();
                DockPanel.SetDock(button, Dock.Right);
                line.Children.Add(button);
            }
            element.MinHeight = 27;
            line.Children.Add(element);
            pane.Children.Add(line);
        }
        Band("01    数据来源");
        Add("导入用途",importMode);
        void BrowseImages(TextBox target,string title)
        {
            var picker = new OpenFolderDialog { Title = title };
            if (picker.ShowDialog(this) == true) target.Text = picker.FolderName;
        }
        Add("图像目录",folder,() => BrowseImages(folder,"选择标定图像目录"));
        Add("留出图目录（可选）",validationFolder,() => BrowseImages(validationFolder,"选择独立验证图像目录"));
        Add("位姿 CSV", poseFile, () => Browse(poseFile, "位姿 CSV|*.csv"));
        Add("内参（可选）", cameraPath, () => Browse(cameraPath, "相机参数|*.json;*.yaml;*.yml"));
        Band("02    位姿与单位");
        var poseBand=pane.Children[pane.Children.Count-1];
        Add("位姿格式",format); Add("平移单位",units); Add("姿态方向",direction);
        Add("角度单位",angle); Add("欧拉角顺序",order); Add("欧拉角轴定义",euler);
        Add("CSV 的末端坐标系",recordedEnd);
        Add("TCP → 法兰（可选）",toolMatrix);
        var toolHint = new CopyText
        {
            Text = "按行填 4 × 4 矩阵，共 16 个数。用空格、逗号或换行分隔，小数用点。左上 3 × 3 是旋转，最后一列前三个数是 TCP 原点在法兰中的 XYZ，固定用 mm。请使用实际工具偏置。",
            Margin = new Thickness(145,0,0,7)
        };
        const string sampleMatrix = "1 0 0 20\n0 1 0 -10\n0 0 1 100\n0 0 0 1";
        var example = new Expander
        {
            Header = "查看填写示例 · 同向，偏移 (20, −10, 100) mm",
            Content = new CopyText
            {
                Text = sampleMatrix,
                FontFamily = new System.Windows.Media.FontFamily("Consolas"),
                Margin = new Thickness(18,5,0,4)
            },
            Margin = new Thickness(145,0,0,9)
        };
        pane.Children.Add(toolHint);
        pane.Children.Add(example);
        void UpdatePoseFields()
        {
            bool robot = importMode.SelectedIndex == 0;
            poseBand.Visibility=robot ? Visibility.Visible : Visibility.Collapsed;
            ((FrameworkElement)validationFolder.Parent).Visibility = robot ? Visibility.Collapsed : Visibility.Visible;
            foreach (var control in new FrameworkElement[] {poseFile,format,units,direction,angle,order,euler,recordedEnd})
                ((FrameworkElement)control.Parent).Visibility = robot ? Visibility.Visible : Visibility.Collapsed;
            example.Visibility = toolHint.Visibility = ((FrameworkElement)toolMatrix.Parent).Visibility = robot && recordedEnd.SelectedIndex != 0
                ? Visibility.Visible : Visibility.Collapsed;
        }
        importMode.SelectionChanged += (_,_) => { UpdatePoseFields(); ExplainBoard(); };
        recordedEnd.SelectionChanged += (_,_) => UpdatePoseFields();
        UpdatePoseFields();
        Band("标定板与采集条件");
        Add("板规格预设",preset); Add("板类型",pattern);
        Add("每排点数（列）",columns); Add("点的排数（行）",rows); Add("方格边长（mm）",spacing,fieldLabel:spacingLabel);
        pane.Children.Add(boardHint);
        int captureStart = pane.Children.Count;
        pane.Children.Add(new CopyText { Text = "核对靶板平整度、实测间距、安装、对焦及曝光。机器人停稳后成对采集，覆盖工作距离、画面边缘和多条转轴。", TextWrapping = TextWrapping.Wrap });
        Add("相机型号／序列号",cameraId); Add("镜头",lens); Add("焦点／锁定位置",focus);
        Add("ROI x y 宽 高 (px)",roi); Add("机器人基座 ID",baseId); Add("当前工具 ID",toolId);
        Add("同步时间容差 (ms)",skew);
        var captureFields = new StackPanel { Margin = new Thickness(8) };
        while (pane.Children.Count > captureStart)
        {
            var field = pane.Children[captureStart];
            pane.Children.RemoveAt(captureStart);
            captureFields.Children.Add(field);
        }
        captureFields.Children.Add(new CopyText { Text = "位姿 CSV 可附 image_trigger/pose_trigger 或同一时基的 exposure_ms/pose_ms。空白记录显示时间未核验。实际分辨率由解码读取。", TextWrapping = TextWrapping.Wrap });
        pane.Children.Add(new Expander { Header = "工位采集记录与同步要求", Content = captureFields, Margin = new Thickness(0,6,0,10) });
        format.SelectionChanged += (_,_) => UpdateFormat();
        bool applying = false;
        void BoardEdited()
        {
            if (applying) return;
            preset.SelectedIndex = 0;
            ExplainBoard();
        }
        pattern.SelectionChanged += (_,_) =>
        {
            if (applying) return;
            if (pattern.SelectedIndex == 2) preset.SelectedIndex = 5;
            else BoardEdited();
        };
        columns.TextChanged += (_,_) => BoardEdited();
        rows.TextChanged += (_,_) => BoardEdited();
        spacing.TextChanged += (_,_) => BoardEdited();
        preset.SelectionChanged += (_,_) =>
        {
            if (preset.SelectedIndex <= 0)
            {
                if (pattern.SelectedIndex == 2) pattern.SelectedIndex = 0;
                return;
            }
            applying = true;
            var board = preset.SelectedIndex switch
            {
                1 => new Board(4,3,50,false), 2 => new Board(4,11,32,true), 3 => new Board(4,7,33,false),
                4 => new Board(9,6,1,false,true), 5 => Board.RosIndustrial,
                _ => Board.Kuka
            };
            pattern.SelectedIndex = board.Charuco != null ? 2 : board.Circles ? 1 : 0;
            columns.Text = board.Columns.ToString();
            rows.Text = board.Rows.ToString();
            spacing.Text = board.UnitSquares ? "" : board.SpacingMm.ToString(CultureInfo.InvariantCulture);
            applying = false;
            ExplainBoard();
        };
        ExplainBoard();
        UpdateFormat();
        var footer=new StackPanel{Margin=new Thickness(20,4,20,12)};
        error.MaxHeight=110;
        error.VerticalScrollBarVisibility=ScrollBarVisibility.Auto;
        footer.Children.Add(error);
        DockPanel.SetDock(footer,Dock.Bottom);
        root.Children.Add(footer);
        var buttons = new StackPanel { Orientation = Orientation.Horizontal, HorizontalAlignment = HorizontalAlignment.Right,
            Margin = new Thickness(0,8,0,0) };
        var cancel = new Button { Content = "取消", IsCancel = true, MinWidth = 78, Margin = new Thickness(0,0,8,0) };
        var load = new Button { Content = "加载", IsDefault = true, MinWidth = 78 };
        var preview=new Button{ Content="预检配对",Margin=new Thickness(0,0,8,0)};
        preview.Click+=async (_,_)=>await Accept(true);
        load.Click += async (_, _) => await Accept(false);
        buttons.Children.Add(preview);
        buttons.Children.Add(cancel);
        buttons.Children.Add(load);
        footer.Children.Add(buttons);
        root.Children.Add(new ScrollViewer { Content = pane, VerticalScrollBarVisibility = ScrollBarVisibility.Auto });
        Content=root;
    }

    private static ComboBox Choices(params string[] texts) => new() { ItemsSource = texts, SelectedIndex = 0 };

    private void Browse(TextBox target, string filter)
    {
        var picker = new OpenFileDialog { Filter = filter };
        if (picker.ShowDialog(this) == true) target.Text = picker.FileName;
    }

    private void UpdateFormat()
    {
        angle.IsEnabled = format.SelectedIndex != 0;
        order.IsEnabled = euler.IsEnabled = format.SelectedIndex == 1;
    }

    private void ExplainBoard()
    {
        bool circles = pattern.SelectedIndex == 1;
        bool charuco = pattern.SelectedIndex == 2;
        columns.IsReadOnly = rows.IsReadOnly = spacing.IsReadOnly = charuco;
        spacingLabel.Text = circles ? "同排圆心距（mm）" : "方格边长（mm）";
        if (charuco)
        {
            boardHint.Text = "固定样例板 · 5 × 7 个方格，格长 36.195 mm，标记边长 18.256 mm，字典 DICT_6X6_250。方格与标记共同确定物理点号。";
            return;
        }
        string count = int.TryParse(columns.Text, out var c) && c is >= 3 and <= 40 &&
            int.TryParse(rows.Text, out var r) && r is >= 3 and <= 40 ? $"共 {c*r} 个点。" : "";
        boardHint.Text = count + (circles
            ? "量同一排相邻两圆中心的距离 d。模板的相邻排间距和横向错开量均为 d/2。例如同排 32 mm 时填 32。"
            : "在板面上沿行或列，量相邻两个内角点的直线距离，即一个方格的边长。" + (importMode.SelectedIndex == 1
                ? "格长未知时可留空，按一格为单位估计 K、D。" : "手眼模式要求内角点行列一奇一偶，以统一板原点。"));
    }

    private async Task Accept(bool preview)
    {
        error.Foreground=System.Windows.Media.Brushes.Firebrick;
        error.Text="";
        var camera = cameraPath.Text.Trim();
        bool imagesOnly = importMode.SelectedIndex == 1;
        string validation = imagesOnly ? validationFolder.Text.Trim() : "";
        if (validation.Length > 0 && !Directory.Exists(validation))
        { error.Text = "所选的留出图目录不存在。"; return; }
        if (!Directory.Exists(Folder) || (!imagesOnly && !File.Exists(PoseFile)) || (camera.Length > 0 && !File.Exists(camera)))
        { error.Text = "请检查图像目录、位姿 CSV 和内参文件。"; return; }
        bool unitSquares = imagesOnly && pattern.SelectedIndex == 0 && string.IsNullOrWhiteSpace(spacing.Text);
        if (!int.TryParse(columns.Text, out int cols) || !int.TryParse(rows.Text, out int height) ||
            !double.TryParse(unitSquares ? "1" : spacing.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double mm) ||
            cols is < 3 or > 40 || height is < 3 or > 40 || !double.IsFinite(mm) || mm <= 0)
        { error.Text = "点行列数需介于 3 和 40，间距须为正数。"; return; }
        if (!imagesOnly && pattern.SelectedIndex == 0 && (cols+height)%2 == 0)
        { error.Text = "棋盘内角点行列需一奇一偶，以固定棋盘方向。"; return; }
        RobotFrames? frames = null;
        if (!imagesOnly && recordedEnd.SelectedIndex != 0)
        {
            double[]? offset = null;
            if (!string.IsNullOrWhiteSpace(toolMatrix.Text))
            {
                try
                {
                    offset = Datasets.Numbers(toolMatrix.Text.Replace('\r',' ').Replace('\n',' ')).ToArray();
                    Geometry.CheckPose(offset);
                }
                catch (Exception ex) when (ex is FormatException or InvalidDataException or OverflowException)
                { error.Text = $"工具 → 法兰矩阵无效。{ex.Message}"; return; }
            }
            frames = new((RecordedEnd)recordedEnd.SelectedIndex,offset);
        }
        var board = pattern.SelectedIndex == 2 ? Board.RosIndustrial : new Board(cols,height,mm,pattern.SelectedIndex==1,unitSquares);
        CaptureProfile capture;
        try
        {
            int[]? bounds = string.IsNullOrWhiteSpace(roi.Text) ? null :
                Datasets.Numbers(roi.Text).Select(value => value == Math.Truncate(value) ? checked((int)value) :
                    throw new FormatException("ROI 须为整数像素。")).ToArray();
            if (!double.TryParse(skew.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out var maxSkew))
                throw new FormatException("同步时间容差请填写毫秒数，小数点用点。");
            capture = new(cameraId.Text.Trim(), lens.Text.Trim(), focus.Text.Trim(), bounds,
                baseId.Text.Trim(), toolId.Text.Trim(), maxSkew);
            capture.Validate();
        }
        catch (Exception ex) when (ex is FormatException or InvalidDataException or OverflowException)
        { error.Text = ex.Message; return; }
        Options = new(board, (PoseFormat)format.SelectedIndex,
            units.SelectedIndex==1, angle.SelectedIndex==0, direction.SelectedIndex==1,
            (string)order.SelectedItem, euler.SelectedIndex==1, camera.Length==0 ? null : camera,imagesOnly,frames,
            validation.Length == 0 ? null : validation, capture);
        if(!preview){ DialogResult = true; return; }
        try
        {
            var (folderPath,posePath,options)=(Folder,PoseFile,Options);
            IsEnabled=false;
            var summary=await Task.Run(()=>
            {
                var input=Datasets.Import(folderPath,posePath,options);
                var rows=new List<string>();
                if(!input.ImagesOnly)
                {
                    try
                    {
                        var groups=Calibration.Split(input.Frames);
                        rows.Add($"标定 {groups.Count(o=>!o.HeldOut)} 帧，验证 {groups.Count(o=>o.HeldOut)} 帧。");
                    }
                    catch(InvalidDataException e){input.Issues.Add(e.Message);}
                }
                rows.Insert(0,$"读取 {input.Frames.Count} 帧 · 配对问题 {input.Issues.Count} 项 · 尚未检测板点");
                rows.AddRange(input.Issues.Take(30));
                rows.AddRange(input.Frames.Take(5).Select(f=>$"{f.Id}   {System.IO.Path.GetFileName(f.Image)}   {f.Input?.Sync}"));
                return (string.Join(Environment.NewLine,rows),input.Issues.Count==0);
            });
            error.Foreground=summary.Item2?System.Windows.Media.Brushes.Teal:System.Windows.Media.Brushes.Firebrick;
            error.Text=summary.Item1;
        }
        catch(Exception ex){error.Text=ex.Message;}
        finally{IsEnabled=true;}
    }
}

