using System.Globalization;
using System.IO;
using System.Windows;
using System.Windows.Controls;
using Microsoft.Win32;

namespace HandEyes;

internal sealed class ImportWindow : Window
{
    private readonly TextBox folder = new();
    private readonly TextBox poseFile = new();
    private readonly TextBox cameraPath = new();
    private readonly TextBox columns = new() { Text = "4" };
    private readonly TextBox rows = new() { Text = "3" };
    private readonly TextBox spacing = new() { Text = "50" };
    private readonly ComboBox format = Choices("4×4 齐次矩阵（行优先）", "XYZ 与欧拉角", "XYZ 与旋转向量");
    private readonly ComboBox units = Choices("毫米 (mm)", "米 (m)");
    private readonly ComboBox angle = Choices("度 (°)", "弧度 (rad)");
    private readonly ComboBox direction = Choices("末端 → 基座", "基座 → 末端（导入时取逆）");
    private readonly ComboBox order = Choices("XYZ", "XZY", "YXZ", "YZX", "ZXY", "ZYX");
    private readonly ComboBox euler = Choices("固定轴（外旋）", "移动轴（内旋）");
    private readonly ComboBox pattern = Choices("棋盘格", "非对称圆点阵列");
    private readonly ComboBox preset = Choices("自定义尺寸", "METRIC 棋盘 · 4 × 3 · 50 mm",
        "Koide 非对称圆点 · 4 × 11 · 32 mm", "Cal2 棋盘 · 4 × 7 · 33 mm");
    private readonly TextBlock boardHint = new() { TextWrapping = TextWrapping.Wrap, Margin = new Thickness(145,0,0,8) };
    private readonly TextBlock error = new() { Foreground = System.Windows.Media.Brushes.Firebrick, TextWrapping = TextWrapping.Wrap };

    public string Folder => folder.Text.Trim();
    public string PoseFile => poseFile.Text.Trim();
    public ImportOptions Options { get; private set; } = null!;

    public ImportWindow()
    {
        Title = "导入实拍图像与机器人位姿";
        Width = 580;
        Height = 760;
        MinHeight = 490;
        WindowStartupLocation = WindowStartupLocation.CenterOwner;
        var pane = new StackPanel { Margin = new Thickness(20), };
        pane.Children.Add(new TextBlock
        {
            Text = "图片文件名（去扩展名）须与位姿 CSV 的 id 一致。内参留空时使用标定组估计。",
            TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0,0,0,12)
        });
        void Add(string name, FrameworkElement element, Action? browse = null)
        {
            var line = new DockPanel { Margin = new Thickness(0,0,0,7) };
            var label = new TextBlock { Text = name, Width = 145, VerticalAlignment = VerticalAlignment.Center };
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
        Add("图像目录", folder, () =>
        {
            var picker = new OpenFolderDialog { Title = "选择图像目录" };
            if (picker.ShowDialog(this) == true) folder.Text = picker.FolderName;
        });
        Add("位姿 CSV", poseFile, () => Browse(poseFile, "位姿 CSV|*.csv"));
        Add("内参（可选）", cameraPath, () => Browse(cameraPath, "相机参数|*.json;*.yaml;*.yml"));
        Add("位姿格式",format); Add("平移单位",units); Add("姿态方向",direction);
        Add("角度单位",angle); Add("欧拉角顺序",order); Add("欧拉角轴定义",euler);
        Add("板规格预设",preset); Add("板类型",pattern);
        Add("每排点数（列）",columns); Add("点的排数（行）",rows); Add("实际间距（mm）",spacing);
        pane.Children.Add(boardHint);
        format.SelectionChanged += (_,_) => UpdateFormat();
        bool applying = false;
        void BoardEdited()
        {
            if (applying) return;
            preset.SelectedIndex = 0;
            ExplainBoard();
        }
        pattern.SelectionChanged += (_,_) => BoardEdited();
        columns.TextChanged += (_,_) => BoardEdited();
        rows.TextChanged += (_,_) => BoardEdited();
        spacing.TextChanged += (_,_) => BoardEdited();
        preset.SelectionChanged += (_,_) =>
        {
            if (preset.SelectedIndex <= 0) return;
            applying = true;
            var board = preset.SelectedIndex switch
            {
                1 => new Board(4,3,50,false), 2 => new Board(4,11,32,true), _ => new Board(4,7,33,false)
            };
            pattern.SelectedIndex = board.Circles ? 1 : 0;
            columns.Text = board.Columns.ToString();
            rows.Text = board.Rows.ToString();
            spacing.Text = board.SpacingMm.ToString(CultureInfo.InvariantCulture);
            applying = false;
            ExplainBoard();
        };
        ExplainBoard();
        UpdateFormat();
        pane.Children.Add(error);
        var buttons = new StackPanel { Orientation = Orientation.Horizontal, HorizontalAlignment = HorizontalAlignment.Right,
            Margin = new Thickness(0,8,0,0) };
        var cancel = new Button { Content = "取消", IsCancel = true, MinWidth = 78, Margin = new Thickness(0,0,8,0) };
        var load = new Button { Content = "加载", IsDefault = true, MinWidth = 78 };
        load.Click += (_, _) => Accept();
        buttons.Children.Add(cancel);
        buttons.Children.Add(load);
        pane.Children.Add(buttons);
        Content = new ScrollViewer { Content = pane, VerticalScrollBarVisibility = ScrollBarVisibility.Auto };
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
        string count = int.TryParse(columns.Text, out var c) && c is >= 3 and <= 40 &&
            int.TryParse(rows.Text, out var r) && r is >= 3 and <= 40 ? $"共 {c*r} 个点。" : "";
        boardHint.Text = count + (pattern.SelectedIndex == 1
            ? "沿同一排数圆心并量中心距；相邻排横向错开半个间距。"
            : "数棋盘内部黑白交叉点，间距填单格边长。当前检测器要求内角点行列一奇一偶。");
    }

    private void Accept()
    {
        var camera = cameraPath.Text.Trim();
        if (!Directory.Exists(Folder) || !File.Exists(PoseFile) || (camera.Length > 0 && !File.Exists(camera)))
        { error.Text = "请检查图像目录、位姿 CSV 和内参文件。"; return; }
        if (!int.TryParse(columns.Text, out int cols) || !int.TryParse(rows.Text, out int height) ||
            !double.TryParse(spacing.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double mm) ||
            cols is < 3 or > 40 || height is < 3 or > 40 || !double.IsFinite(mm) || mm <= 0)
        { error.Text = "点行列数需介于 3 和 40，间距须为正数。"; return; }
        if (pattern.SelectedIndex == 0 && (cols+height)%2 == 0)
        { error.Text = "棋盘内角点行列需一奇一偶，以固定棋盘方向。"; return; }
        Options = new(new(cols,height,mm,pattern.SelectedIndex==1), (PoseFormat)format.SelectedIndex,
            units.SelectedIndex==1, angle.SelectedIndex==0, direction.SelectedIndex==1,
            (string)order.SelectedItem, euler.SelectedIndex==1, camera.Length==0 ? null : camera);
        DialogResult = true;
    }
}

