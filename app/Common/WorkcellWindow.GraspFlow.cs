using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Media.Media3D;

namespace HandEyes;

internal sealed partial class WorkcellWindow
{
    private readonly CopyText basePoint = Readout(), basePointError = Readout();
    private readonly CopyText toolSource = Readout();
    private readonly CopyText pointHelp = Readout();
    private readonly TextBox exposureEntry = new();
    private readonly Expander exposureEditor = new() { Header = "手动录入曝光位姿" };
    private readonly Expander observationOptions = new() { Header = "其他观测方式与文件导入" };
    private readonly StackPanel graspOrientation = new(), objectOffset = new();
    private readonly StackPanel basePointResult = new();
    private Point3D? currentBasePoint;

    private UIElement GraspView()
    {
        var flow = new StackPanel { MaxWidth = 1040, Margin = new Thickness(16,10,16,16) };
        var observation = StepPanel("2  将测点换算到机器人基座");
        var frameField = new StackPanel();
        Add(frameField,"帧 ID",frame);
        frame.ToolTip = "本次采集的编号。眼在手上时，测点与曝光位姿使用同一编号。";
        var unitField = new StackPanel();
        Add(unitField,"测点长度单位",pointUnit);
        observation.Children.Add(TwoColumns(frameField,unitField));
        Add(singleInputs,"抓取点 XYZ",xyz);
        singleInputs.Children.Add(pointHelp);
        observation.Children.Add(singleInputs);
        observationOptions.Content = OtherObservations();
        observation.Children.Add(observationOptions);
        if (mode == Setup.EyeInHand)
        {
            observation.Children.Add(Caption("眼在手上还需同帧的法兰位姿。如果标定用的是工具 TCP，则用该 TCP 位姿。"));
            observation.Children.Add(Row(Button("导入曝光 JSON…",() => PickFile("曝光位姿 JSON|*.json",
                p => SetExposure(WorkcellFiles.Read<ExposurePose>(p))),basePointError),
                Button("从导出帧表读取…",() => PickFile("导出的帧表 CSV|*.csv",LoadExposureFromReport),basePointError)));
            var entry = new StackPanel();
            Add(entry,"曝光末端 → 基座",exposureEntry,2);
            entry.Children.Add(Caption("填 X Y Z Rx Ry Rz（mm、°，固定轴 XYZ），或填 16 个行优先矩阵元素（mm）。以工位配置中的基座和标定末端为准。"));
            entry.Children.Add(Button("应用当前帧位姿",ApplyManualExposure,basePointError));
            exposureEditor.Content = entry;
            observation.Children.Add(exposureEditor);
            observation.Children.Add(poseInfo);
        }
        else observation.Children.Add(Caption("眼在手外用固定相机到基座的外参直接换算。"));
        basePointResult.Children.Add(Row(Button("换算基座坐标",CalculateBasePoint,basePointError)));
        basePointResult.Children.Add(basePoint);
        observation.Children.Add(basePointResult);
        basePointError.Foreground = Brushes.Firebrick;
        observation.Children.Add(basePointError);
        flow.Children.Add(StepCard(observation));

        var grip = StepPanel("3  设置抓取姿态和工具");
        Add(graspOrientation,"夹爪朝向 Rx Ry Rz (°)",angles);
        graspOrientation.Children.Add(Caption("从 TCP 三轴与基座对齐开始，依次绕基座固定 X、Y、Z 轴旋转。0 0 0 表示轴对齐，180 0 0 让夹爪的进入方向 +Z 朝下。"));
        grip.Children.Add(graspOrientation);
        Add(objectOffset,"抓取位姿（工件系）",graspSix);
        grip.Children.Add(objectOffset);
        Add(grip,"TCP 安装位姿（法兰系）",toolSix);
        grip.Children.Add(Caption("填写 TCP 原点和轴在法兰中的位置与朝向（mm、°）。例如 0 0 80 0 0 0 表示沿法兰 +Z 伸出 80 mm，三轴同向。"));
        grip.Children.Add(toolSource);

        var path = StepPanel("4  设置进入和撤离");
        Add(path,"预抓取距离 (mm)",preDistance);
        Add(path,"撤离距离 (mm)",exitDistance);
        Add(path,"撤离方向",withdraw);
        path.Children.Add(Caption("预抓取点从抓取点沿 TCP −Z 后退。夹爪随后沿 +Z 进入，闭合后按选定方向撤离。"));
        path.Children.Add(Caption("距离留空时使用工位配置，默认是 0 mm。"));
        flow.Children.Add(TwoColumns(StepCard(grip),StepCard(path)));

        var results = StepPanel("5  计算抓取目标并演示");
        var shell=new DockPanel();
        var actions=new StackPanel{ Margin=new Thickness(16,0,16,6) };
        var preview=Button("计算并预览",CalculateAndPreview,graspError);
        preview.Background=Brushes.Teal; preview.Foreground=Brushes.White;
        actions.Children.Add(Row(preview,Button("仅计算",CalculateSelected,graspError),exportGrasp));
        actions.Children.Add(inputStatus);
        graspError.Foreground=Brushes.Firebrick;
        actions.Children.Add(graspError);
        DockPanel.SetDock(actions,Dock.Bottom);
        shell.Children.Add(actions);
        results.Children.Add(positions);
        var details = new StackPanel();
        details.Children.Add(calculation);
        details.Children.Add(matrices);
        calculationDetails.Content = details;
        results.Children.Add(calculationDetails);
        flow.Children.Add(StepCard(results));
        WireGraspInputs();
        var scroll=Scroll(flow);
        shell.Children.Add(scroll);
        return shell;
    }

    private void CalculateAndPreview()
    {
        CalculateSelected();
        tabs.SelectedIndex = 2;
    }

    private UIElement OtherObservations()
    {
        var panel = new StackPanel();
        Add(panel,"视觉输入",route);
        panel.Children.Add(Button("导入三维数据…",ImportSpatial));
        planarInputs.Children.Add(Row(Button("打开工件图像…",() =>
            PickFile("图像|*.png;*.jpg;*.jpeg;*.bmp;*.tif;*.tiff",LoadImage)),
            Button("清除点选",() => { ResetFeaturePixels(); InvalidateOutputs(); })));
        Add(planarInputs,"像素所在图像域",domain);
        Add(planarInputs,"工件特征 XYZ (mm)",featureCoordinates,4);
        planarInputs.Children.Add(Caption("每行写 编号 X Y Z。先选编号，再在照片上点击对应特征。"));
        Add(planarInputs,"当前编号",featureRow);
        planarInputs.Children.Add(featureStatus);
        Add(planarInputs,"平面位姿候选",candidates);
        photo.Height = 320;
        planarInputs.Children.Add(photo);
        panel.Children.Add(planarInputs);
        return panel;
    }

    private static StackPanel StepPanel(string title)
    {
        var panel = new StackPanel();
        var heading = Caption(title);
        heading.FontSize = 16;
        heading.FontWeight = FontWeights.SemiBold;
        heading.Foreground = new SolidColorBrush(Color.FromRgb(13,75,85));
        panel.Children.Add(heading);
        return panel;
    }

    private static Border StepCard(Panel content) => new()
    {
        Child = content, Padding = new Thickness(14,7,14,9), Margin = new Thickness(0,0,0,9),
        CornerRadius = new CornerRadius(6), BorderThickness = new Thickness(1),
        BorderBrush = new SolidColorBrush(Color.FromRgb(211,226,232)), Background = Brushes.White
    };

    private static Grid TwoColumns(UIElement left,UIElement right)
    {
        var grid = new Grid();
        grid.ColumnDefinitions.Add(new() { Width = new GridLength(1,GridUnitType.Star) });
        grid.ColumnDefinitions.Add(new() { Width = new GridLength(14) });
        grid.ColumnDefinitions.Add(new() { Width = new GridLength(1,GridUnitType.Star) });
        grid.Children.Add(left);
        Grid.SetColumn(right,2);
        grid.Children.Add(right);
        return grid;
    }

    private SpatialPoint CurrentPoint(string id, double[] anglesDeg) => new(id,pointUnit.Text,
        importedPoint?.Frame ?? "camera",VectorValues(xyz.Text,3,"抓取点 XYZ"),anglesDeg,importedPoint?.CameraFromSensor);

    private void CalculateBasePoint()
    {
        ClearBasePoint();
        var settings = ApplyGrabIdentity();
        var point = GraspGeometry.PointInBase(settings,CurrentPoint(frame.Text.Trim(),[]),exposure);
        ShowBasePoint(point,settings);
    }

    private void ClearBasePoint()
    {
        currentBasePoint = null;
        basePoint.Text = basePointError.Text = "";
    }

    private void ShowBasePoint(Point3D point,Workcell settings)
    {
        currentBasePoint = point;
        basePoint.Text = $"基座 {settings.BaseId} 中的测点  X {point.X:F3}   Y {point.Y:F3}   Z {point.Z:F3} mm";
    }
}
