using System.Globalization;
using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Controls.Primitives;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Media.Media3D;

namespace HandEyes;

public partial class MainWindow
{
    private static readonly (string Title, string Intro)[] Lessons =
    [
        ("相机内参与畸变", "多张照片共用一套焦距、主点和畸变系数。相机标定同时为每张照片估计一套板位姿。"),
        ("单帧 solvePnP", "已知板点的三维坐标、照片里的检测位置和相机参数，求这一帧的板 → 相机变换。"),
        ("机器人正运动学", "实拍记录提供末端位姿。用 UR5 教学模型查看关节角怎样逐节累积为工具位姿。"),
        ("手眼刚体变换", "手眼求解把机器人运动与板在图像中的运动联系起来。相机原点和三根轴都能用矩阵变换。"),
        ("留出帧验证", "先看机器人链预测的橙圈，再显示照片检测的绿点。比较同一个板点落在原图的哪里。")
    ];
    private static readonly Brush Tea = new SolidColorBrush(Color.FromRgb(3, 111, 115));
    private static readonly Brush Muted = new SolidColorBrush(Color.FromRgb(68, 98, 117));
    private static readonly Brush Panel = new SolidColorBrush(Color.FromRgb(240, 246, 249));
    private int comparison, matrixChoice, linkChoice = 6;
    private bool chartVisible, fkDemo, transformPoint;
    private string? pairSecond;
    private BitmapSource? formalUndistorted, trialUndistorted;
    private Camera? formalCacheCamera, trialCacheCamera;
    private CopyText? pointDetails;
    private StackPanel? projectionDetails;
    private bool pnpStepsExpanded, predictionStepsExpanded, parametersExpanded, qualityDetailsExpanded;
    private bool modelExpanded;
    private StackPanel? fkDetails;
    private readonly double[] angles = [0, -65, 105, -45, 60, 0];
    private readonly double[] toolOffset = [0, 0, 100];

    private void RefreshLesson()
    {
        if (Inspector == null || Photo == null) return;
        var (title, intro) = Lessons[(int)Current];
        LessonTitle.Text = title;
        LessonIntro.Text = intro;
        var obs = Selected;
        PreviewInfo.Text = obs == null ? "实拍图像" : $"帧 {obs.Frame.Id} · {obs.Status}";
        if (obs != null && photoBitmap == null) PreviewInfo.Text += " · 图像无法读取";
        PreviewInfo.ToolTip = obs?.Frame.Image;
        RunButton.IsEnabled = data?.Frames.Count > 0;
        bool onlyCamera = data?.ImagesOnly == true;
        RunButton.Content = onlyCamera ? (FormalCamera == null ? "估计相机内参" : "查看去畸变") : "一键标定";
        RunButton.ToolTip = onlyCamera ? "检查相机参数并显示原图和校正对照" : "完成五步计算并定位首张有效留出帧";
        ExportButton.Content = onlyCamera ? "导出相机参数" : "导出结果";
        WorstButton.Visibility = onlyCamera ? Visibility.Collapsed : Visibility.Visible;
        WorstButton.IsEnabled = result != null;
        ExportButton.IsEnabled = onlyCamera ? FormalCamera != null : result != null;
        NextButton.IsEnabled = !busy && (data?.Frames.Count > 0 || Current == Lesson.Robot);
        NextButton.Content = Current switch
        {
            Lesson.Intrinsics when onlyCamera => FormalCamera == null ? "估计并查看去畸变" : comparison == 1 ? "查看原图" : "查看校正对照",
            Lesson.Intrinsics => FormalCamera == null && data != null ? "估计内参并继续" : "进入单帧 PnP",
            Lesson.Pnp => observed ? "进入机器人运动学" : "求解板位姿",
            Lesson.Robot => "进入手眼求解",
            Lesson.HandEye => handEye == null ? "求解手眼变换" : "进入留出验证",
            _ => result == null ? "计算预测" : reveal ? "隐藏实测" : "显示实测"
        };
        Inspector.Children.Clear();
        sectionBody = null;
        pointDetails = null;
        projectionDetails = null;
        fkDetails = null;
        switch (Current)
        {
            case Lesson.Intrinsics: BuildIntrinsics(); break;
            case Lesson.Pnp: BuildPnp(obs); break;
            case Lesson.Robot: BuildRobot(obs); break;
            case Lesson.HandEye: BuildHandEye(obs); break;
            case Lesson.Validation: BuildVerification(obs); break;
        }
        RefreshPoint();
        RefreshMethodGuide();
        RefreshSceneVisibility();
    }

    private void BuildIntrinsics()
    {
        if (data == null)
        {
            Body(SectionBody, "点击「加载实拍样例」查看板点和相机参数，或选择「方法与精度」先看拍摄要求和计算步骤。");
            return;
        }
        BuildQualityCheck();
        var loaded = data.Camera;
        bool supplied = loaded != null;
        if (data.ImagesOnly && data.Frames.Any(f => f.CameraHoldout)) BuildCameraHoldout();
        Section(supplied ? "正式使用 · 已加载参数" : "正式使用 · 由标定组估计");
        string origin = data.Source == "用户导入" ? "导入文件" : "数据集作者提供";
        Body(SectionBody, supplied
            ? $"{origin}  {Path.GetFileName(data.CameraFile)}"
            : "用标定组各帧的板点与检测像素联合估计 K 和 D。");
        if (loaded != null) TextBlockPath(SectionBody, data.CameraFile);
        Body(SectionBody, data.Board.Description);
        if (data.Board.Circles) Body(SectionBody, $"相邻排错开半个中心距，交错后横向有 {2*data.Board.Columns} 个位置。");
        var options = new StackPanel { Margin = new Thickness(8,4,6,4) };
        Choose(options, "径向畸变 k", ["自动选择","0 项","1 项 · k1","2 项 · k1、k2","3 项 · k1～k3"], radialChoice,
            index => ChangeFit(index,tangentialChoice));
        Choose(options, "切向畸变 p", ["0 项","2 项 · p1、p2"], tangentialChoice,
            index => ChangeFit(radialChoice,index)).IsEnabled = radialChoice != 0;
        if (radialChoice == 0) Body(options, "自动从 3 个径向项、2 个切向项开始，径向折返时尝试仅保留 k1。");
        var modelBox = new Expander { Header = "畸变模型 · " + (RequestedFit?.Label ?? "自动选择"),
            Content = options, IsExpanded = modelExpanded, Margin = new Thickness(0,4,0,6) };
        modelBox.Expanded += (_,_) => modelExpanded = true;
        modelBox.Collapsed += (_,_) => modelExpanded = false;
        SectionBody.Children.Add(modelBox);
        if (intrinsicsFit == null)
            ButtonIn(SectionBody, supplied ? "用标定组重算" : "联合估计内参与畸变", EstimateClicked,
                enabled: data.Frames.Count > 0);
        if (FormalCamera is {} camera)
        {
            var choices = new List<string> { "原图与主点", "原图 ↔ 正式去畸变" };
            if (supplied && cameraReview != null) choices.Add("正式去畸变 ↔ 试算去畸变");
            if (cameraReview?.Reduced == true) choices.Add("正式去畸变 ↔ 原五参数（折返）");
            comparison = Math.Clamp(comparison, 0, choices.Count-1);
            Choose(SectionBody, "图像", choices.ToArray(), comparison,
                index => { comparison = index; RefreshLesson(); });
            Body(SectionBody, "黄色十字标出各图对应的主点。并排图同步缩放和平移。");
            if (cameraReview is {} review)
            {
                Body(SectionBody, review.Coverage);
                if (review.Reduced)
                {
                    Body(SectionBody, $"五参数在画幅内出现径向折返（k3 = {review.FiveTerms.Camera.D[4]:G4}）。已用相同标定帧独立重估 K 和 k1，其余畸变项固定为零。训练 RMS {review.FiveTerms.Rms:F3} → {review.Selected.Rms:F3} px。", Tea);
                    if (review.OriginalEdgeRms is {} before && review.SelectedEdgeRms is {} after)
                        Body(SectionBody, $"画面四边与已加载参数的取样位置差（128 点 RMS） {before:F1} → {after:F1} px。这衡量两套校正的差异，实际边缘精度仍需边缘观测检验。");
                }
                else
                {
                    Body(SectionBody, (RequestedFit?.Label ?? "五参数") + "通过全幅径向单调性检查。");
                    if (review.SelectedEdgeRms is {} difference)
                        Body(SectionBody, $"画面四边与已加载参数的取样位置差（128 点 RMS）为 {difference:F1} px。没有板点的区域仍需独立验证。");
                }
            }
            var comparable = ShowingOriginalFit ? cameraReview!.FiveTerms.Camera : supplied ? intrinsicsFit?.Camera : null;
            ParameterTable(camera, comparable, supplied);
            Body(SectionBody, "fx、fy 把相机归一化坐标换成像素。cx、cy 是光轴落在图像上的主点。k 项表示径向畸变，p 项表示切向畸变。");
        }
        if (intrinsicsFit is {} estimate)
        {
            Section(supplied ? "教学试算 · 标定组重投影" : "联合估计 · 标定组重投影");
            Body(SectionBody, $"{estimate.FrameRms.Count} 张标定图  ·  总体 RMS {estimate.Rms:F3} px。误差衡量拟合投影与检测像素的距离。");
            Body(SectionBody, "观察下方的角点覆盖。训练误差只由这些采样点计算，画面边缘的去畸变效果需要另行观察。");
            if (supplied) Body(SectionBody, data.ImagesOnly ? "导出相机参数时使用已加载的 K、D。" : "后续 PnP 与手眼计算继续使用上面的已加载参数。");
            if (Selected is {} current && estimate.FrameRms.TryGetValue(current.Frame.Id, out var error))
                Body(SectionBody, $"当前帧 {current.Frame.Id}  ·  {error:F3} px", Tea);
            var report = new TextBox
            {
                Text = string.Join(Environment.NewLine, estimate.FrameRms.Select(f => $"{f.Key}   {f.Value,8:F4} px")),
                IsReadOnly = true, MaxHeight = 155, VerticalScrollBarVisibility = ScrollBarVisibility.Auto,
                FontFamily = new FontFamily("Consolas"), Padding = new Thickness(6)
            };
            SectionBody.Children.Add(new Expander { Header = "查看参与试算的帧及各帧误差", Content = report, Margin = new Thickness(0,4,0,4) });
        }
    }

    private void BuildCameraHoldout()
    {
        Section("留出图 · 去畸变验证");
        Body(SectionBody,$"标定组 {data!.Frames.Count(f => !f.CameraHoldout)} 张，独立验证 {data.Frames.Count(f => f.CameraHoldout)} 张。只用标定组估计 K、D。");
        if (Selected is not { HeldOut: true } obs)
        {
            Body(SectionBody,"在帧列表选择「验证」图像，查看独立校正效果。");
            return;
        }
        if (FormalCamera is not {} camera)
        {
            Body(SectionBody,"估计相机内参后，可在本页比较留出图校正前后的效果。");
            return;
        }
        if (obs.Detected is not {} xy)
        {
            Body(SectionBody,$"当前验证帧 {obs.Frame.Id} · {obs.Status}。可用原图与去畸变图进行目视比较。");
            return;
        }
        if (Calibration.FitBoardPose(data.Board.Points,xy,camera) is { Pixels: {} projected })
            Body(SectionBody,$"{obs.Frame.Id} · 固定 K、D 的重投影 RMS {Calibration.PixelError(xy,projected):F3} px。只为本帧拟合板位姿。",Tea);
        if (!data.Board.Circles && Native.he_grid_straightness(xy,data.Board.Columns,data.Board.Rows,camera.K,camera.D,
                out var before,out var after) == 1)
        {
            Body(SectionBody,$"{obs.Frame.Id} · 棋盘直线偏差 RMS\n原图 {before:F3} px　→　校正后 {after:F3} px",Tea);
            Body(SectionBody,"沿棋盘每行、每列各拟合一条直线，统计检测角点到直线的垂距。数值越小，棋盘格线越直。");
        }
    }

    private void BuildQualityCheck()
    {
        Section("标定图像质量检查");
        if (detections == null)
        {
            ButtonIn(SectionBody,"检查图像",async (_,_) =>
            {
                try { await Work(CheckImages); }
                catch (Exception e) { ShowError(e); }
            });
            return;
        }
        var q = detections.Quality;
        Body(SectionBody,q.Passed ? "通过 · 可以估计内参" : "采集质量提示 · 仍可估计内参",
            q.Passed ? Tea : Brushes.Firebrick);
        foreach (var item in q.Items.Where(i => !i.Passed))
            Body(SectionBody,$"{item.Name}　{item.Advice}");
        if (!q.Passed && data?.Camera != null)
            Body(SectionBody,data.ImagesOnly ? "可以使用已加载的参考内参观察校正效果。" : "已加载的独立内参仍可用于下一步 PnP 和手眼验证。",Tea);
        var detail = new StackPanel { Margin = new Thickness(9,4,5,6) };
        foreach (var item in q.Items)
            Body(detail,$"{(item.Passed ? "通过" : "未通过")} · {item.Name}\n{item.Reading}");
        Body(detail,"门槛仅统计标定组。下方同时列出留出帧供复查。倾角、板中心深度由近似焦距粗估，用于判断采样变化。");
        var lines = detections.Frames.Select(f =>
            $"{f.Group} · {f.Frame.Id}　" + (f.Quality is {} v ?
            $"{(v.EdgeWidth is > 0 and <= 4 ? "清晰" : "待重拍")}　{(v.EdgeWidth > 0 ? $"边宽 {v.EdgeWidth:F1} px" : "无法测量边宽")}　倾斜 {v.TiltX:F0}° / {v.TiltY:F0}°　估计深度 {v.Depth:F1} {(data?.Board.UnitSquares == true ? "格" : "mm")}" :
            f.Detected == null ? f.Status : "板面质量无法测量"));
        Body(detail,string.Join(Environment.NewLine,lines));
        var more = new Expander { Header = "查看判定依据与逐帧读数", Content = detail, IsExpanded = qualityDetailsExpanded };
        more.Expanded += (_,_) => qualityDetailsExpanded = true;
        more.Collapsed += (_,_) => qualityDetailsExpanded = false;
        SectionBody.Children.Add(more);
    }

    private async void EstimateClicked(object sender, RoutedEventArgs e)
    {
        try { await Work(async progress =>
        {
            await EstimateCamera(progress);
            if (data?.ImagesOnly == true && data.Camera == null) comparison = 1;
        }); }
        catch (Exception error) { ShowError(error); }
    }

    private void ParameterTable(Camera camera, Camera? trial, bool supplied)
    {
        var grid = new Grid { Background = Panel, Margin = new Thickness(0,2,0,5) };
        grid.ColumnDefinitions.Add(new() { Width = new GridLength(70) });
        grid.ColumnDefinitions.Add(new());
        grid.ColumnDefinitions.Add(new() { Width = new GridLength(trial == null ? 0 : 1, GridUnitType.Star) });
        void Row(string name, string value, string? other)
        {
            int row = grid.RowDefinitions.Count;
            grid.RowDefinitions.Add(new() { Height = GridLength.Auto });
            foreach (var (column, label) in new[] { name, value, other }.Select((item, i) => (i, item)))
            {
                if (label == null) continue;
                var cell = new CopyText { Text = label, Padding = new Thickness(6,2,3,2), Foreground = column == 2 ? Tea : Muted };
                Grid.SetRow(cell, row); Grid.SetColumn(cell, column);
                grid.Children.Add(cell);
            }
        }
        Row("参数", supplied ? "已加载" : "正式估计", trial == null ? null : ShowingOriginalFit ? "原五参数" : "教学试算");
        string[] names = ["fx (px)", "fy (px)", "cx (px)", "cy (px)", "k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6"];
        double[] Values(Camera c) => new[] { c.K[0],c.K[4],c.K[2],c.K[5] }.Concat(c.D).ToArray();
        var values = Values(camera);
        var comparisonValues = trial is {} candidate ? Values(candidate) : null;
        for (int i = 0; i < names.Length; i++)
            Row(names[i], values[i].ToString("G7"), comparisonValues?[i].ToString("G7"));
        var details = new Expander { Header = $"查看内参与畸变系数 · {camera.Width} × {camera.Height}", Content = grid, IsExpanded = parametersExpanded, Margin = new Thickness(0,6,0,6) };
        details.Expanded += (_,_) => parametersExpanded = true;
        details.Collapsed += (_,_) => parametersExpanded = false;
        SectionBody.Children.Add(details);
    }

    private void BuildPnp(Observation? obs)
    {
        Section("本帧相机参数");
        var camera = FormalCamera;
        if (camera != null)
            Body(SectionBody, $"使用{(data!.Camera != null ? "已加载" : "联合估计")}的 K 与 D · {camera.Width} × {camera.Height} px");
        if (obs?.CameraFromBoard is not {} pose)
        {
            Body(SectionBody, observed && obs != null ? obs.Status : "点击「求解板位姿」后，选择一张检测成功的照片。");
            return;
        }
        AddPointDetails(obs);
        Section("solvePnP 的输出");
        Body(SectionBody, $"rvec（旋转向量，rad）  {VectorText(obs.RotationVector!)}\ntvec（mm）  {VectorText([pose[3],pose[7],pose[11]])}", Tea);
        Body(SectionBody, "rvec 的方向是旋转轴，长度是转角。用 Rodrigues 公式转为 R，再与 tvec 组成刚体矩阵。");
        MatrixCard(SectionBody, new("PnP 板","相机",pose), check: false);
        if (obs.Reprojected != null)
            Body(SectionBody, $"本帧 PnP 重投影 RMS  {Calibration.PixelError(obs.Detected!,obs.Reprojected):F3} px。");
        AddPnpDiagnostics(obs,camera!);
    }

    private void BuildRobot(Observation? obs)
    {
        Section("位姿来源");
        Choose(SectionBody, "位姿来源", ["实拍记录", "UR5 教学关节角"], fkDemo ? 1 : 0,
            index => { fkDemo = index == 1; RefreshLesson(); });
        if (!fkDemo)
        {
            if (obs == null) { Body(SectionBody, "加载数据并选择实拍帧，查看对应的机器人位姿。"); return; }
            if (obs.Frame.Input is {} input)
            {
                Section("原始机器人记录");
                TextBlockPath(SectionBody, input.File);
                Body(SectionBody, input.Convention);
                Body(SectionBody, input.Sync);
                SectionBody.Children.Add(new Expander
                {
                    Header = "查看原始数值", Margin = new Thickness(0,4,0,8),
                    Content = new TextBox
                    {
                        Text = input.Record, IsReadOnly = true, FontFamily = new FontFamily("Consolas"),
                        HorizontalScrollBarVisibility = ScrollBarVisibility.Auto, MaxHeight = 115, Padding = new Thickness(5)
                    }
                });
            }
            var frameName = data!.EndName;
            Section($"求解使用的位姿 · {frameName} → 基座");
            MatrixCard(SectionBody, new(frameName,"基座",obs.Frame.Robot),check:true);
            if (data.ToolFrames is {} frames)
            {
                Body(SectionBody, frames.Recorded == RecordedEnd.Tcp ? "控制器记录的是工具 TCP 在基座中的位姿。" : "控制器记录的是法兰在基座中的位姿。");
                if (frames.FlangeFromTool is {} offset)
                {
                    Section("工具安装关系");
                    Body(SectionBody,frames.Recorded == RecordedEnd.Tcp ?
                        "T_基座_法兰 = T_基座_TCP × inv(T_法兰_TCP)。下方同时列出工具偏置和本帧 TCP 位姿。" :
                        "T_基座_TCP = T_基座_法兰 × T_法兰_TCP。");
                    MatrixCard(SectionBody,new("TCP","法兰",offset),false);
                    MatrixCard(SectionBody,new("TCP","基座",Geometry.Multiply(obs.Frame.Robot,offset)),false);
                }
            }
            Body(SectionBody, "平移列给出末端原点在基座中的位置，R 的列是末端 X、Y、Z 轴在基座中的方向。");
            return;
        }
        Section("驱动六个关节");
        Body(SectionBody, "使用 UR5 官方标称标准 DH 参数和教学关节角。改变关节，观察后续坐标轴和工具的变化。");
        for (int i = 0; i < angles.Length; i++)
            SliderIn(SectionBody, $"J{i+1}", angles, i, -180, 180, "°");
        Section("工具偏置 · 沿法兰坐标轴平移");
        string[] coordinates = ["X", "Y", "Z"];
        for (int i = 0; i < toolOffset.Length; i++)
            SliderIn(SectionBody, coordinates[i], toolOffset, i, -250, 250, "mm");
        Choose(SectionBody, "检查坐标链", ["第 1 节","第 2 节","第 3 节","第 4 节","第 5 节","第 6 节","法兰与工具"],
            linkChoice, index => { linkChoice = index; ShowFk(); });
        fkDetails = new StackPanel();
        SectionBody.Children.Add(fkDetails);
        ShowFk();
    }

    private void SliderIn(Panel parent, string label, double[] values, int i, double min, double max, string unit)
    {
        var row = new DockPanel { Margin = new Thickness(0,3,0,2) };
        var title = new CopyText { Text = label, Width = 26, VerticalAlignment = VerticalAlignment.Center };
        var value = new CopyText { Text = $"{values[i]:F0} {unit}", Width = 64, TextAlignment = TextAlignment.Right, VerticalAlignment = VerticalAlignment.Center };
        DockPanel.SetDock(title, Dock.Left); DockPanel.SetDock(value, Dock.Right);
        row.Children.Add(title); row.Children.Add(value);
        var slider = new Slider { Name = "Teaching" + (ReferenceEquals(values, angles) ? "Joint" : "Tool") + i,
            Minimum = min, Maximum = max, Value = values[i], SmallChange = 1, LargeChange = 10, TickFrequency = 1, IsSnapToTickEnabled = true };
        System.Windows.Automation.AutomationProperties.SetName(slider,
            ReferenceEquals(values, angles) ? $"关节 {i+1}" : $"工具偏置 {label}");
        slider.ValueChanged += (_,e) => { values[i] = e.NewValue; value.Text = $"{e.NewValue:F0} {unit}"; ShowFk(); };
        row.Children.Add(slider);
        parent.Children.Add(row);
    }

    private void ShowFk()
    {
        if (fkDetails == null) return;
        fkDetails.Children.Clear();
        var chain = LessonGeometry.ForwardKinematics(angles, toolOffset);
        if (linkChoice < 6)
        {
            int i = linkChoice;
            var joint = LessonGeometry.Ur5[i];
            Body(fkDetails, $"q = {angles[i]:F0}°   a = {joint.A:G} mm   d = {joint.D:G} mm   α = {joint.AlphaDegrees:G}°");
            Body(fkDetails, "局部矩阵 = Rz(q) · Tz(d) · Tx(a) · Rx(α)");
            MatrixCard(fkDetails, new($"关节 {i+1}", i == 0 ? "基座" : $"关节 {i}", chain.Local[i]), check: false);
            Body(fkDetails, "累计矩阵 = 上一节累计矩阵 × 本节局部矩阵");
            MatrixCard(fkDetails, new($"关节 {i+1}", "基座", chain.Cumulative[i+1]), check: false);
        }
        else
        {
            Body(fkDetails, "从 A₁ × A₂ × … × A₆ 得到法兰位姿，再乘固定工具偏置。");
            MatrixCard(fkDetails, new("法兰","基座",chain.Cumulative[6]), check: false);
            MatrixCard(fkDetails, new("工具","法兰",chain.ToolOffset), check: false);
            MatrixCard(fkDetails, new("工具","基座",chain.BaseFromTool), check: true);
        }
        RenderScene();
    }

    private void BuildHandEye(Observation? obs)
    {
        AddMotionDiagnostics();
        bool onHand = setup == Setup.EyeInHand;
        if (handEye is {} fit && data?.ToolFrames is {} frames)
        {
            var installed = onHand ? fit.Extrinsic : fit.BoardMount;
            var inTool = frames.ToolFromMounted(installed);
            if (inTool != null)
            {
                string name = onHand ? "相机" : "标定板";
                Section("TCP 安装结果");
                MatrixCard(SectionBody,new(name,"TCP",inTool),check:false);
                Body(SectionBody,frames.FlangeFromTool == null ? "机器人记录以 TCP 为末端，矩阵直接由手眼求解得到。" :
                    $"T_TCP_{name} = inv(T_法兰_TCP) × T_法兰_{name}。平移列给出{name}原点在 TCP 系中的位置（mm）。");
            }
        }
        Section("每张标定图都满足的坐标链");
        Body(SectionBody, onHand
            ? "板 → 相机 → 末端 → 基座\nY = Gᵢ X Cᵢ。板相对基座固定。"
            : "板 → 相机 → 基座 → 末端\nY = Gᵢ⁻¹ X Cᵢ。板相对末端固定。", Tea);
        Body(SectionBody, "Gᵢ 为末端 → 基座，Cᵢ 为板 → 相机。X 是手眼变换，Y 是固定的板安装关系。");
        Body(SectionBody,$"本组计算中的末端坐标系为「{data?.EndName ?? "末端"}」。");
        var matrices = HandEyeMatrices(obs);
        if (matrices.Count > 0)
        {
            matrixChoice = Math.Min(matrixChoice, matrices.Count-1);
            Choose(SectionBody, "检查矩阵", matrices.Select(m => $"{m.From} → {m.To}").ToArray(), matrixChoice,
                index => { matrixChoice = index; RefreshLesson(); });
            var m = matrices[matrixChoice];
            MatrixCard(SectionBody, m, check: true);
            Choose(SectionBody, "用一个点验证", ["变换原点 (0, 0, 0)", "变换轴上点 (0, 0, 100) mm"],
                transformPoint ? 1 : 0, index => { transformPoint = index == 1; RefreshLesson(); });
            var p = LessonGeometry.Transform(m.Matrix,new(0,0,transformPoint ? 100 : 0));
            Body(SectionBody, transformPoint
                ? $"R · p + t = 100 × R 的第三列 + t\n在{m.To}中的坐标  {PointText(p)} mm"
                : $"{m.From}原点在{m.To}中的坐标等于平移列 t\n{PointText(p)} mm", Tea);
            if (transformPoint)
            {
                var matrix = m.Matrix;
                string[] terms = Enumerable.Range(0,3)
                    .Select(r => $"100 × {matrix[4*r+2]:F5} + ({matrix[4*r+3]:F3}) = {new[] {p.X,p.Y,p.Z}[r]:F3}").ToArray();
                Body(SectionBody, string.Join(Environment.NewLine, terms), Muted);
            }
        }
        else Body(SectionBody, "求解手眼变换后可查看相机和末端或基座之间的旋转与平移。");
        BuildMotionPair(obs);
    }

    private List<DirectedPose> HandEyeMatrices(Observation? obs)
    {
        bool onHand = setup == Setup.EyeInHand;
        var matrices = new List<DirectedPose>();
        if (handEye is {} fit)
        {
            matrices.Add(new("相机",onHand ? data!.EndName : "基座",fit.Extrinsic));
            matrices.Add(new("固定板",onHand ? "基座" : data!.EndName,fit.BoardMount));
            if (data?.ToolFrames?.ToolFromMounted(onHand ? fit.Extrinsic : fit.BoardMount) is {} inTool)
                matrices.Add(new(onHand ? "相机" : "固定板","TCP",inTool));
        }
        if (obs != null) matrices.Add(new(data!.EndName,"基座",obs.Frame.Robot));
        if (obs?.CameraFromBoard is {} board) matrices.Add(new("PnP 板","相机",board));
        return matrices;
    }

    private void BuildMotionPair(Observation? obs)
    {
        Section("两帧怎样得到 AX = XB");
        var possible = detections?.Frames.Where(f => !f.HeldOut && f.CameraFromBoard != null && f != obs).ToArray() ?? [];
        if (obs?.CameraFromBoard == null || obs.HeldOut || possible.Length == 0)
        {
            Body(SectionBody, "完成 PnP 后，在左侧选一张有效标定帧作为 i，再在这里选择 j。");
            return;
        }
        int index = Math.Max(0, Array.FindIndex(possible,f => f.Frame.Id == pairSecond));
        Choose(SectionBody, $"i = {obs.Frame.Id}，选择 j", possible.Select(f => f.Frame.Id).ToArray(), index,
            i => { pairSecond = possible[i].Frame.Id; RefreshLesson(); });
        var j = possible[index];
        bool onHand = setup == Setup.EyeInHand;
        string factor = onHand ? "Q = G。" : "Q = G⁻¹。";
        Body(SectionBody, $"Y = Qᵢ X Cᵢ = Qⱼ X Cⱼ，{factor}\n整理得到 A = Qⱼ⁻¹ Qᵢ，B = Cⱼ Cᵢ⁻¹。");
        var (a,b) = LessonGeometry.RelativeMotion(setup, obs,j);
        MatrixCard(SectionBody, new(onHand ? $"A · 末端 i ({obs.Frame.Id})" : "A · 基座表达的相对运动 i",
            onHand ? $"末端 j ({j.Frame.Id})" : "j",a), check: false);
        MatrixCard(SectionBody, new(onHand ? $"B · 相机 i ({obs.Frame.Id})" : "B · 相机表达的板运动 i",
            onHand ? $"相机 j ({j.Frame.Id})" : "j",b), check: false);
        if (handEye is {} fitted)
        {
            var (mm,deg) = Geometry.Difference(Geometry.Multiply(a,fitted.Extrinsic), Geometry.Multiply(fitted.Extrinsic,b));
            Body(SectionBody, $"这两帧的 AX 与 XB 差异  {mm:F2} mm · {deg:F2}°。正式 X 用全部有效标定帧估计。", Tea);
        }
    }

    private void BuildVerification(Observation? obs)
    {
        Section("同一个点的两种位置");
        Body(SectionBody, "先用机器人位姿把已知板点变到相机坐标系，再算它落在原图的像素位置。绿点来自这张照片。");
        if (result == null) { Body(SectionBody, "点击「计算预测」完成手眼求解并生成留出帧投影。"); return; }
        var holdout = result.Holdout.ToArray();
        ButtonIn(SectionBody, "选首张有效留出帧", (_,_) => SelectFrame(holdout.FirstOrDefault()));
        if (obs != null)
        {
            Body(SectionBody, obs.HeldOut ? $"帧 {obs.Frame.Id} 属于留出验证组。" : $"帧 {obs.Frame.Id} 属于标定组。选择留出帧可检查未参与求解的姿态。", Tea);
            if (obs.Predicted != null) AddPointDetails(obs);
        }
        if (!reveal)
        {
            Body(SectionBody, "先观察橙圈。点击「显示实测」后会叠加绿点，并在三维视图中同时画出两套板轴。");
            return;
        }
        if (obs?.Pixels is {} px)
        {
            Section("该帧的误差");
            Body(SectionBody, $"板原点间距  {obs.Millimetres:F2} mm\n板轴的相对旋转角  {obs.Degrees:F2}°\n逐点预测像素 RMS  {px:F2} px", Tea);
            Body(SectionBody, "板原点间距和旋转角来自预测板与单帧 PnP 板的比较。像素 RMS 直接比较照片检测点与橙圈。");
        }
        else if (obs != null)
            Body(SectionBody, $"该帧缺少可比较的观测或预测。{obs.Status}");
        Section("留出组汇总");
        Body(SectionBody, $"有效 {holdout.Length} / {result.Frames.Count(f => f.HeldOut)} 帧\n" +
            $"RMS  {Reports.Summary(holdout,f => f.Millimetres).Rms:F2} mm · {Reports.Summary(holdout,f => f.Degrees).Rms:F2}° · {Reports.Summary(holdout,f => f.Pixels).Rms:F2} px", Tea);
        if (result.PlaneMm is {} plane) Body(SectionBody,$"独立四视图平面度  {plane:F2} mm");
        if (result.Reference is {} reference) Body(SectionBody,$"作者参考外参差  {reference.Mm:F2} mm · {reference.Deg:F2}°");
        if (result.IndependentIssue is {} issue) Body(SectionBody,issue);
        AddValidationDiagnostics(holdout);
    }

    private void AddPointDetails(Observation obs)
    {
        Section("检查一个板点");
        var available = obs.Detected ?? obs.Predicted;
        if (available == null) return;
        point = Math.Clamp(point,0,available.Length/2-1);
        var list = Choose(SectionBody, "点号", Enumerable.Range(1,available.Length/2).Select(i => $"#{i}").ToArray(),
            point, index => { point = index; RefreshPoint(); });
        pointPicker = list;
        pointDetails = Body(SectionBody, "", Tea);
        bool pnp = Current == Lesson.Pnp;
        var explanation = new StackPanel { Margin = new Thickness(9,3,8,7) };
        projectionDetails = explanation;
        var expander = new Expander
        {
            Header = pnp ? "蓝十字怎样算出来" : "橙圈怎样算出来",
            IsExpanded = pnp ? pnpStepsExpanded : predictionStepsExpanded,
            Content = explanation, Background = Panel, Padding = new Thickness(4),
            Margin = new Thickness(0,4,0,7)
        };
        expander.Expanded += (_,_) => SetExpanded(true);
        expander.Collapsed += (_,_) => SetExpanded(false);
        void SetExpanded(bool value)
        {
            if (pnp) pnpStepsExpanded = value;
            else predictionStepsExpanded = value;
        }
        SectionBody.Children.Add(expander);
    }

    private ComboBox? pointPicker;

    private void RefreshPoint()
    {
        if (Photo == null) return;
        var obs = Selected;
        if (pointDetails != null && obs != null)
        {
            if (pointPicker != null && pointPicker.SelectedIndex != point)
                pointPicker.SelectedIndex = point;
            var xyz = data!.Board.Points;
            var board = new Point3D(xyz[3*point],xyz[3*point+1],xyz[3*point+2]);
            string text = $"#{point+1}   板坐标 {PointText(board)} mm";
            if (Current != Lesson.Validation || reveal)
                text += PixelLine("照片检测", obs.Detected);
            if (Current == Lesson.Pnp) text += PixelLine("PnP 重投影", obs.Reprojected) + ErrorLine(obs.Detected,obs.Reprojected);
            if (Current == Lesson.Validation)
            {
                text += PixelLine("手眼预测", obs.Predicted);
                if (reveal) text += ErrorLine(obs.Detected,obs.Predicted);
            }
            pointDetails.Text = text;
            if (projectionDetails != null)
            {
                projectionDetails.Children.Clear();
                foreach (string step in DescribeProjection(obs,board).Split("\n\n",StringSplitOptions.RemoveEmptyEntries))
                {
                    if (projectionDetails.Children.Count > 0)
                        projectionDetails.Children.Add(new Separator { Margin = new Thickness(0,4,0,4) });
                    Body(projectionDetails,step);
                }
            }
        }
        RenderOverlays();
    }

    private string DescribeProjection(Observation obs, Point3D boardPoint)
    {
        if (FormalCamera is not {} camera) return "相机参数尚未取得。";
        if (Current == Lesson.Pnp && obs.CameraFromBoard is {} pose)
        {
            var cameraPoint = LessonGeometry.Transform(pose,boardPoint);
            return "1  用本帧全部检测点求板位姿。solvePnP 固定 K 和 D，调整 rvec 与 tvec，让投影接近检测点。用 Rodrigues 公式把 rvec 转为 R。\n\n" +
                $"2  板 → 相机。用 P相机 = R × P板 + t，得到\n{PointText(cameraPoint)} mm。\n\n" +
                "3  相机点直接投影。cv::projectPoints({P相机}, 零旋转向量, 零平移向量, K, D, uv) 得到原图蓝十字" + PixelLine("像素",obs.Reprojected) + "。此时 Z > 0，板到相机的 R、t 已经用过一次。\n\nOpenCV 在这一步内部进行以下计算。\n" + ProjectionMath(cameraPoint,camera,1);
        }
        if (handEye is not {} fit || obs.PredictedPose == null) return "该点没有有效的机器人链投影。";
        var path = RobotProjectionChain.Follow(setup,obs.Frame.Robot,fit,boardPoint);
        string motor = setup == Setup.EyeInHand ? "Gᵢ⁻¹（基座 → 末端）" : "Gᵢ（末端 → 基座）";
        return $"1  板 → {path.FirstFrame}。应用冻结的板安装关系 Y。\n{PointText(path.First)} mm。\n\n" +
            $"2  {path.FirstFrame} → {path.SecondFrame}。应用本帧机器人位姿 {motor}。\n{PointText(path.Second)} mm。\n\n" +
            $"3  {path.SecondFrame} → 相机。应用手眼变换的逆 X⁻¹，得到该点的相机坐标 P相机 = {PointText(path.CameraPoint)} mm。\n\n" +
            "现在可直接投影：projectPoints(P相机, rvec=0, tvec=0, K, D) 得到橙圈中心。下面展开这个调用的内部计算。\n\n" +
            ProjectionMath(path.CameraPoint,camera,4);
    }

    private static string ProjectionMath(Point3D cameraPoint, Camera camera, int step)
    {
        if (ProjectionSteps.FromCamera(cameraPoint,camera) is not {} t)
            return "这个三维点无法投到原图。";
        return $"{step}  除以深度 Z。x = X/Z，y = Y/Z。\n(x, y) = ({t.Normalized.X:F6}, {t.Normalized.Y:F6})。\n\n" +
            $"{step+1}  应用畸变 D。r² = {t.RadiusSquared:F6}，径向倍率 = {t.Radial:F6}，切向修正 = ({t.Tangential.X:F6}, {t.Tangential.Y:F6})。\n" +
            $"(x_d, y_d) = ({t.Distorted.X:F6}, {t.Distorted.Y:F6})，即归一化坐标 × 径向倍率 + 切向修正。\n\n" +
            $"{step+2}  用内参 K 换成原图像素。\n" +
            $"u = fx × x_d + cx = {camera.K[0]:F3} × {t.Distorted.X:F6} + {camera.K[2]:F3} = {t.Pixel.X:F2} px\n" +
            $"v = fy × y_d + cy = {camera.K[4]:F3} × {t.Distorted.Y:F6} + {camera.K[5]:F3} = {t.Pixel.Y:F2} px";
    }

    private string PixelLine(string label, double[]? xy) => xy == null ? "" :
        $"\n{label}  ({xy[2*point]:F2}, {xy[2*point+1]:F2}) px";
    private string ErrorLine(double[]? a, double[]? b)
    {
        if (a == null || b == null) return "";
        var delta = new Vector(a[2*point]-b[2*point],a[2*point+1]-b[2*point+1]);
        return $"\n检测点的距离  {delta.Length:F3} px";
    }

    private bool ShowingOriginalFit => cameraReview?.Reduced == true &&
        (comparison == 3 || (data?.Camera == null && comparison == 2));

    private void RenderOverlays()
    {
        var obs = Selected;
        var camera = FormalCamera;
        Point? center = null, rightCenter = null;
        bool compare = Current == Lesson.Intrinsics && comparison > 0 && camera != null && photoBitmap != null;
        if (Current == Lesson.Intrinsics && camera != null &&
            photoBitmap?.PixelWidth == camera.Width && photoBitmap.PixelHeight == camera.Height)
        {
            center = new(camera.K[2],camera.K[5]);
            rightCenter = center;
        }
        if (compare)
        {
            try
            {
                var nominal = GetUndistorted(camera!, ref formalCacheCamera, ref formalUndistorted);
                if (comparison >= 2 && cameraReview is {} review)
                {
                    var trial = ShowingOriginalFit ? review.FiveTerms : review.Selected;
                    var candidate = GetUndistorted(trial.Camera, ref trialCacheCamera, ref trialUndistorted);
                    if (nominal != null && candidate != null)
                    {
                        Photo.Compare(nominal,candidate,"正式参数去畸变",ShowingOriginalFit ? "原五参数（折返）" : "试算参数去畸变");
                        rightCenter = new(trial.Camera.K[2],trial.Camera.K[5]);
                    }
                    else Photo.Compare(null,null);
                }
                else Photo.Compare(null, nominal,"原图", "去畸变");
            }
            catch (InvalidDataException e) { Photo.Compare(null,null); Status.Text = e.Message; }
        }
        else Photo.Compare(null,null);
        bool canObserve = Current != Lesson.Validation || reveal;
        DetectedLayer.IsEnabled = canObserve && obs?.Detected != null;
        PnpLayer.IsEnabled = canObserve && obs?.Reprojected != null;
        PredictionLayer.IsEnabled = obs?.Predicted != null;
        Layers.Visibility = compare ? Visibility.Collapsed : Visibility.Visible;
        var measured = canObserve && DetectedLayer.IsChecked == true ? obs?.Detected : null;
        var reprojected = canObserve && PnpLayer.IsChecked == true ? obs?.Reprojected : null;
        var prediction = PredictionLayer.IsChecked == true ? obs?.Predicted : null;
        double[]? axes = null;
        if (Current == Lesson.Pnp && obs?.CameraFromBoard is {} m && camera != null)
        {
            double s = data!.Board.SpacingMm;
            var xy = new double[8];
            if (Native.he_project([0,0,0, s,0,0, 0,s,0, 0,0,s],4,m,camera.K,camera.D,xy) == 1 && xy.All(double.IsFinite))
                axes = xy;
        }
        Photo.ShowOverlays(measured,reprojected,prediction,axes,point,center,rightCenter);
    }

    private void ResetComparisonCache()
    {
        formalCacheCamera = trialCacheCamera = null;
        formalUndistorted = trialUndistorted = null;
    }

    private BitmapSource? GetUndistorted(Camera camera, ref Camera? key, ref BitmapSource? cache)
    {
        if (ReferenceEquals(camera,key)) return cache;
        if (photoBitmap is not {} img || img.PixelWidth != camera.Width || img.PixelHeight != camera.Height) return null;
        var converted = new FormatConvertedBitmap(img,PixelFormats.Bgra32,null,0);
        int stride = checked(camera.Width*4);
        int size = checked(stride*camera.Height);
        var corrected = new byte[size];
        var raw = System.Buffers.ArrayPool<byte>.Shared.Rent(size);
        try
        {
            converted.CopyPixels(raw,stride,0);
            if (Native.he_undistort(raw,camera.Width,camera.Height,camera.K,camera.D,corrected) != 1)
                throw new InvalidDataException("该组相机参数无法生成去畸变图。");
        }
        finally { System.Buffers.ArrayPool<byte>.Shared.Return(raw); }
        var bitmap = BitmapSource.Create(camera.Width,camera.Height,96,96,PixelFormats.Bgra32,null,corrected,stride);
        bitmap.Freeze();
        key = camera;
        return cache = bitmap;
    }

    private StackPanel? sectionBody;
    private Panel SectionBody => sectionBody ?? Inspector;
    private static readonly Brush BandTeal = new SolidColorBrush(Color.FromRgb(222,241,237));
    private static readonly Brush BandBlue = new SolidColorBrush(Color.FromRgb(226,237,247));

    private void Section(string title)
    {
        var group = new StackPanel();
        var header = new CopyText { Text = title, FontWeight = FontWeights.SemiBold, FontSize = 17,
            Foreground = Muted, Padding = new Thickness(9,5,9,5) };
        group.Children.Add(new Border { Background = Inspector.Children.Count % 2 == 0 ? BandTeal : BandBlue,
            CornerRadius = new CornerRadius(5,5,0,0), Child = header });
        sectionBody = new StackPanel { Margin = new Thickness(9,6,9,7) };
        group.Children.Add(sectionBody);
        Inspector.Children.Add(new Border { Child = group, BorderBrush = Brushes.LightSteelBlue,
            BorderThickness = new Thickness(1), CornerRadius = new CornerRadius(5), Margin = new Thickness(0,4,0,8) });
    }

    private static CopyText Body(Panel parent, string value, Brush? color = null)
    {
        var text = new CopyText { Text = value, TextWrapping = TextWrapping.Wrap,
            Foreground = color ?? Muted, Margin = new Thickness(0,2,0,4), FontSize = 16 };
        parent.Children.Add(text);
        return text;
    }

    private static void TextBlockPath(Panel parent, string? path)
    {
        if (string.IsNullOrEmpty(path)) return;
        var text = Body(parent, path);
        text.FontSize = 14;
        text.ToolTip = path;
    }

    private static void ButtonIn(Panel panel, string title, RoutedEventHandler click, bool enabled = true)
    {
        var button = new Button { Content = title, HorizontalAlignment = HorizontalAlignment.Left,
            IsEnabled = enabled, Margin = new Thickness(0,3,0,5) };
        button.Click += click;
        panel.Children.Add(button);
    }

    private static ComboBox Choose(Panel parent, string label, string[] choices, int value, Action<int> changed)
    {
        var row = new DockPanel { Margin = new Thickness(0,4,0,5) };
        var text = new CopyText { Text = label, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0,0,8,0) };
        DockPanel.SetDock(text,Dock.Left);
        row.Children.Add(text);
        var combo = new ComboBox { ItemsSource = choices, SelectedIndex = value, MinHeight = 25, MaxDropDownHeight = 230 };
        System.Windows.Automation.AutomationProperties.SetName(combo,label);
        combo.SelectionChanged += (_,e) => { if (combo.SelectedIndex >= 0) changed(combo.SelectedIndex); };
        row.Children.Add(combo);
        parent.Children.Add(row);
        return combo;
    }

    private static void MatrixCard(Panel parent, DirectedPose pose, bool check)
    {
        var block = new StackPanel { Margin = new Thickness(7,5,7,7) };
        block.Children.Add(new CopyText { Text = $"{pose.From} → {pose.To}", FontWeight = FontWeights.SemiBold,
            Foreground = Tea, TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0,0,0,3) });
        var grid = new Grid();
        for (int i = 0; i < 4; i++) grid.ColumnDefinitions.Add(new());
        for (int i = 0; i < 5; i++) grid.RowDefinitions.Add(new() { Height = GridLength.Auto });
        void Cell(string value, int row, int col, Brush background, int span = 1)
        {
            var cell = new CopyText { Text = value, Background = background, Foreground = Muted,
                FontFamily = new FontFamily("Consolas"), FontSize = 14, TextAlignment = TextAlignment.Right,
                Padding = new Thickness(2,3,5,3), Margin = new Thickness(0,0,1,1) };
            Grid.SetRow(cell,row); Grid.SetColumn(cell,col); Grid.SetColumnSpan(cell,span);
            grid.Children.Add(cell);
        }
        Cell("R · 旋转",0,0,Brushes.AliceBlue,3);
        Cell("t (mm)",0,3,Brushes.OldLace);
        for (int r=0; r<4; r++)
            for (int c=0; c<4; c++)
                Cell(pose.Matrix[4*r+c].ToString(r == 3 ? "0" : c == 3 ? "0.###" : "0.00000", CultureInfo.InvariantCulture),
                    r+1,c,r == 3 ? Brushes.WhiteSmoke : c == 3 ? Brushes.OldLace : Brushes.AliceBlue);
        block.Children.Add(grid);
        ButtonIn(block,"复制整个矩阵",(_,_) => Clipboard.SetText(Geometry.Show(pose.Matrix)));
        if (check)
        {
            var (gram,det) = LessonGeometry.RotationCheck(pose.Matrix);
            string rtR = string.Join(Environment.NewLine,Enumerable.Range(0,3).Select(r =>
                string.Join("  ",gram.Skip(3*r).Take(3).Select(x => x.ToString("0.000000",CultureInfo.InvariantCulture).PadLeft(9)))));
            block.Children.Add(new Expander
            {
                Header = $"刚体检查   det(R) = {det:F6}，查看 RᵀR", Margin = new Thickness(0,4,0,0),
                Content = new CopyText { Text = rtR, FontFamily = new FontFamily("Consolas"), Foreground = Muted, Margin = new Thickness(5,3,0,0) }
            });
        }
        parent.Children.Add(new Border { Background = Panel, CornerRadius = new CornerRadius(5),
            Child = block, Margin = new Thickness(0,3,0,6) });
    }

    private static string PointText(Point3D p) => $"({p.X:F3}, {p.Y:F3}, {p.Z:F3})";
    private static string VectorText(IEnumerable<double> p) => $"({string.Join(", ",p.Select(x => x.ToString("F5")))})";
}
