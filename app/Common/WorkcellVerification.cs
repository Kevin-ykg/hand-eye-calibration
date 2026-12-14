using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Media.Media3D;
using System.Text.Json;

namespace HandEyes;

internal sealed partial class WorkcellWindow
{
    internal void Verify(string examples,string imageFile,string output,CalibrationArtifact solved)
    {
        static void Require(bool condition,string message) => SelfCheck.Require(condition,message);
        var reportPath = Path.Combine(output,"extrinsic.json");
        var exported = WorkcellFiles.Read<CalibrationArtifact>(reportPath);
        var roundTrip = exported.Validate(mode);
        Require(roundTrip.Version == solved.Validate(mode).Version,
            "导出并回读后的安装方式、变换方向、外参、相机或采集参数与标定结果不同。");
        ExpectError(() => exported.Validate(mode == Setup.EyeInHand ? Setup.EyeToHand : Setup.EyeInHand),"安装方式");
        var cameraOnly = Path.Combine(output,"camera-only-test.json");
        WorkcellFiles.Save(cameraOnly,roundTrip.Camera);
        ExpectError(() => LoadCalibration(cameraOnly),"只含相机内参");
        LoadCalibration(reportPath);
        Require(cell?.Calibration.Version == roundTrip.Version && tabs.SelectedIndex == 1,"导出外参未通过工位加载入口。");
        ShowConfiguration();
        Require(tabs.Items.Count == 5 && tabs.SelectedIndex == 0 && route.Items.Count == 3,"工位入口未按当前流程精简。");
        VerifyExportedCalibration(examples,imageFile,output,roundTrip);
        Load(WorkcellFiles.Read<Workcell>(Path.Combine(examples,"workcell.json")));
        var settings = cell!;
        string version = settings.Calibration.Version;
        var pixels = WorkcellFiles.Read<PixelTarget>(Path.Combine(examples,"pixels.json"));
        var workpiece = WorkcellFiles.Read<SpatialTarget>(Path.Combine(examples,"spatial.json"));
        tabs.SelectedIndex = 1;
        LoadImage(imageFile);
        if (mode == Setup.EyeInHand)
        {
            ExpectError(() => GraspGeometry.Calculate(settings,pixels,null),"曝光");
            SetExposure(WorkcellFiles.Read<ExposurePose>(Path.Combine(examples,"exposure.json")));
        }
        var planar = GraspGeometry.Calculate(settings,pixels,exposure).BaseFromGraspTcp!;
        SetSpatial(workpiece);
        route.SelectedIndex = 2;
        CalculateSelected();
        Require(exportGrasp.IsEnabled,"三维抓取导出未启用。");
        var space = candidate?.BaseFromGraspTcp ?? throw new InvalidDataException("三维抓取结果未生成。");
        var difference = Geometry.Difference(planar,space);
        Require(difference.Mm < 1e-5 && difference.Deg < 1e-4,"真实样例背景中的二维和三维路径不一致。");
        Require(candidate!.BaseFromGraspFlange != null,"配置工具偏置后缺少法兰目标。");
        ExportCandidate(Path.Combine(output,"grasp-spatial.json"));
        CaptureWindow(Path.Combine(output,"grasp-ui.png"));

        // 校正图中以 K 的零畸变投影得到特征像素，再通过平面相交回到同一个已知工件。
        var model = settings.Calibration.Camera with { D = new double[8] };
        var origin = GraspGeometry.Origin(workpiece.Matrix);
        var xPoint = origin + 30*GraspGeometry.Axis(workpiece.Matrix,0);
        var a = ProjectionSteps.FromCamera(origin,model)!.Pixel;
        var b = ProjectionSteps.FromCamera(xPoint,model)!.Pixel;
        var rect = pixels with { Domain = "rectified", Center = [a.X,a.Y], Direction = [b.X,b.Y] };
        var rectified = GraspGeometry.Calculate(settings,rect,exposure);
        Require(Geometry.Difference(planar,rectified.BaseFromGraspTcp!).Mm < 1e-5,"校正像素域的结果不一致。");
        Require(GraspGeometry.Calculate(settings,rect with { Direction = null },exposure).BaseFromGraspTcp == null,
            "只有中心时产生了完整抓取姿态。");
        ExpectError(() => GraspGeometry.Calculate(settings,rect with { Direction = rect.Center },exposure),"重合");
        ExpectError(() => GraspGeometry.Calculate(settings,rect with { Center = [-1,10] },exposure),"像素");
        double[] mmSensor = Geometry.AxisAngle(0,0,1,.2);
        mmSensor[3] = 37;
        var sensor = workpiece with { Frame = "sensor", CameraFromSensor = mmSensor,
            Matrix = Geometry.Multiply(Geometry.Inverse(mmSensor),workpiece.Matrix) };
        Require(Geometry.Difference(space,GraspGeometry.Calculate(settings,sensor,exposure).BaseFromGraspTcp!).Mm < 1e-6,
            "外部传感器坐标链不一致。");
        VerifyKnownPlane(settings,exposure,pixels.FrameId);

        string saved = Path.Combine(output,"reopened-workcell.json");
        WorkcellFiles.Save(saved,ApplyEditor());
        var savedExposure = exposure;
        Load(WorkcellFiles.Read<Workcell>(saved));
        Require(cell!.Calibration.Version == version,"重开改变了冻结的标定版本。");
        if (savedExposure != null) SetExposure(savedExposure);
        Require(Geometry.Difference(planar,GraspGeometry.Calculate(cell,pixels,exposure).BaseFromGraspTcp!).Mm < 1e-9,
            "重读历史工位数据改变了坐标计算。");
        Flag(extrinsics:true);
        ExpectError(() => GraspGeometry.Calculate(cell!,pixels,exposure),"待复核");
        ApplyEditor(confirm:true);
        var trials = FieldAcceptance.Read(Path.Combine(examples,"measurements.csv"));
        tabs.SelectedIndex=4;
        ReadTrials(Path.Combine(examples,"measurements.csv"));
        EvaluateField();
        Require(fieldReport?.Status=="待现场验收","点检页面缺少演示状态。");
        CaptureWindow(Path.Combine(output,"acceptance-ui.png"));
        tabs.SelectedIndex=3;
        SetPixelInput(pixels);
        EvaluatePlane();
        Require(candidate?.BaseFromGraspTcp!=null && Geometry.Difference(candidate.BaseFromGraspTcp,planar).Mm<1e-5,"工作平面换算失败。");
        CaptureWindow(Path.Combine(output,"plane-ui.png"));
        SaveStation(saved);
        baseId.Text+="-changed";
        Require(this.trials.Length==0 && fieldReport==null && !exportField.IsEnabled,"变更基座后仍保留旧工位点检。");
        OpenStation(saved);
        Require(cell!.Calibration.Version==version,"工位页面回读错误。");
        var report = FieldAcceptance.Calculate(cell!,trials);
        Require(report is { Status: "待现场验收", PickAttempts: 12, SuccessfulPicks: 11 } &&
            report.Repeatability.Length == 6 && report.Arrival is { Count: 12 } &&
            Math.Abs(report.Vision!.RmsMm-Math.Sqrt(.25*.25+.35*.35+.45*.45)) < 1e-5,
            "现场点检演示统计与预期不符。");
        WorkcellFiles.Save(Path.Combine(output,"field-acceptance.json"),report);
        var qualified = (cell!.Calibration with { Demo = false, Source = "现场测试" });
        var noDemo = cell with { Calibration = qualified };
        var field = trials.Select(t => t with { Demo = false }).ToArray();
        Require(FieldAcceptance.Calculate(noDemo,field).Status == "通过","达标现场样本应通过。");
        Require(FieldAcceptance.Calculate(noDemo with {Limits = new(.1,null,null,null)},field).Status == "未通过","超差样本未标记。");
        Require(FieldAcceptance.Calculate(noDemo,field.Select(t => t with { ActualMethod = "controller_readback" }).ToArray())
            .Status == "待现场验收","控制器回读被当作实物到点结果。");
        VerifyTeaching(output);
    }

    private void VerifyExportedCalibration(string examples,string imageFile,string output,CalibrationArtifact artifact)
    {
        SelfCheck.Require(checkCalibration.IsEnabled && inputStatus.Text.Contains("帧 ID"),
            "载入外参后没有提示下一步。");
        baseId.Text = "demo-base";
        graspTool.Text = "demo-gripper";
        if (mode == Setup.EyeInHand && end.IsEnabled) end.SelectedIndex = 1;
        var settings = ApplyEditor();
        tabs.SelectedIndex = 1;
        LoadImage(imageFile);
        LoadSpatialFile(Path.Combine(examples,"spatial.json"));
        var observation = spatial!;
        if (mode == Setup.EyeInHand)
        {
            ExpectError(CalculateSelected,"曝光时刻");
            string frames = Path.Combine(output,"frames.csv");
            frame.Text = "不存在的帧";
            ExpectError(() => LoadExposureFromReport(frames),"没有帧");
            frame.Text = observation.FrameId;
            LoadExposureFromReport(frames);
            var expectedExposure = WorkcellFiles.Read<ExposurePose>(Path.Combine(examples,"exposure.json"));
            SelfCheck.Require(Geometry.Difference(exposure!.Matrix,expectedExposure.Matrix).Mm < .01,
                "从导出帧表恢复的曝光位置与配套样例不符。");
            var fromCsv = exposure!;
            exposureEntry.Text = "10 20 30 180 0 0";
            ApplyManualExposure();
            SelfCheck.Require(Geometry.Difference(exposure!.Matrix,GraspGeometry.PoseSix([10,20,30,180,0,0])).Mm < 1e-9 &&
                exposure.FrameId == observation.FrameId,"手工输入的曝光位姿未绑定当前帧。");
            exposureEntry.Text = MatrixText(fromCsv.Matrix);
            ApplyManualExposure();
            SelfCheck.Require(Geometry.Difference(exposure!.Matrix,fromCsv.Matrix).Mm < 1e-9,
                "手工输入的 4×4 曝光位姿与帧表不一致。");
        }
        route.SelectedIndex = 0;
        var observationPoint = GraspGeometry.Origin(observation.Matrix);
        xyz.Text = FormattableString.Invariant($"{observationPoint.X:G17} {observationPoint.Y:G17} {observationPoint.Z:G17}");
        SelfCheck.Require(string.IsNullOrWhiteSpace(angles.Text) && string.IsNullOrWhiteSpace(toolSix.Text),
            "基座换算测试必须从空白姿态、工具开始。");
        CalculateBasePoint();
        var expectedParent = mode == Setup.EyeInHand ? Geometry.Multiply(exposure!.Matrix,artifact.Matrix) : artifact.Matrix;
        var expectedPoint = LessonGeometry.Transform(expectedParent,observationPoint);
        SelfCheck.Require(planarInputs.Visibility == Visibility.Collapsed,
            "三维测点流程应收起选点照片。");
        SelfCheck.Require(currentBasePoint is {} basePosition && (basePosition-expectedPoint).Length < 1e-6,
            "独立换算没有使用本次导出的手眼矩阵与匹配的曝光位姿。");
        angles.Text = "180 0 0";
        SelfCheck.Require(currentBasePoint != null,"填写抓取姿态不应清除已换算的基座坐标。");
        frame.Text = "另一帧";
        SelfCheck.Require(currentBasePoint == null,"修改帧 ID 后仍显示旧坐标。");
        if (mode == Setup.EyeInHand) ExpectError(CalculateBasePoint,"曝光时刻");
        frame.Text = observation.FrameId;
        toolSix.Text = "0 0 80 0 0 0";
        preDistance.Text = "50";
        exitDistance.Text = "80";
        CalculateAndPreview();
        var fromPoint = candidate!;
        var vertical = new Vector3D(0,0,1);
        SelfCheck.Require((fromPoint.WorkpieceInBase-expectedPoint).Length < 1e-6 &&
            (GraspGeometry.Origin(fromPoint.BaseFromGraspTcp!)-expectedPoint).Length < 1e-6 &&
            (GraspGeometry.Origin(fromPoint.BaseFromGraspFlange!)-(expectedPoint+80*vertical)).Length < 1e-6 &&
            (GraspGeometry.Origin(fromPoint.BaseFromPreTcp!)-(expectedPoint+50*vertical)).Length < 1e-6 &&
            (GraspGeometry.Origin(fromPoint.BaseFromRetreatTcp!)-(expectedPoint+80*vertical)).Length < 1e-6,
            "主流程的抓取点、工具偏置或进退方向错误。");
        ExportCandidate(Path.Combine(output,"from-export-point.json"));
        SelfCheck.Require(tabs.SelectedIndex == 2 && motionMode.SelectedIndex == 0,
            "实拍数据应默认打开夹爪路径预览。");
        CheckToolPreview();
        if (mode == Setup.EyeInHand)
        {
            motionMode.SelectedIndex = 1;
            SelfCheck.Require(motion?.Issue?.Contains("超出教学 UR5 几何范围") == true &&
                playbackStatus.Text.Contains("夹爪路径预览"),"实拍 KUKA 的 UR5 范围提示不明确。");
            motionMode.SelectedIndex = 0;
            CheckToolPreview();
        }
        timeline.Value = timeline.Maximum;
        CaptureWindow(Path.Combine(output,"from-export-tool-preview.png"));
        tabs.SelectedIndex = 1;
        toolSix.Text = "";
        CalculateAndPreview();
        SelfCheck.Require(candidate?.BaseFromGraspFlange == null && motion is { Issue: null, Frames.Count: > 10 },
            "缺少安装偏置仍应能播放 TCP 路径。");
        tabs.SelectedIndex = 1;
        toolSix.Text = "0 0 80 0 0 0";
        route.SelectedIndex = 2;
        graspSix.Text = "0 0 0 180 0 0";
        CalculateSelected();
        var result = candidate ?? throw new InvalidDataException("从导出的外参未能计算配套观测。");
        var parent = mode == Setup.EyeInHand ? Geometry.Multiply(exposure!.Matrix,artifact.Matrix) : artifact.Matrix;
        var expected = Geometry.Multiply(Geometry.Multiply(parent,observation.Matrix),
            Geometry.AxisAngle(1,0,0,Math.PI));
        SelfCheck.Require(Geometry.Difference(result.BaseFromGraspTcp!,expected).Mm < .001 &&
            result.BaseFromGraspFlange != null && settings.Calibration.Version == artifact.Version,
            "使用导出外参的工件坐标链不符。");
        ExportCandidate(Path.Combine(output,"from-export-grasp.json"));
        CaptureWindow(Path.Combine(output,"from-export-grasp.png"));

        var preview = new WorkcellWindow(mode,null) { Owner = this };
        preview.Show();
        try
        {
            preview.PrepareCalibrationCheck(artifact);
            SelfCheck.Require(preview.cell!.Calibration.Version == artifact.Version &&
                preview.motion is { Issue: null, Frames.Count: > 10 } &&
                preview.motion.Frames.Any(f => f.Stage == "闭爪"),"载入的外参未通过完整试跑。");
            preview.timeline.Value = preview.timeline.Maximum;
            preview.CaptureWindow(Path.Combine(output,"from-export-motion.png"));
        }
        finally { preview.Close(); }

        void CheckToolPreview()
        {
            SelfCheck.Require(motion is { Issue: null, Frames.Count: > 10 } &&
                motion.Frames.All(f => f.Joints == null) &&
                motion.Frames.Any(f => f.Stage == "闭爪" && f.Closure == 1) &&
                Geometry.Difference(motion.Frames[0].Tcp,fromPoint.BaseFromPreTcp!).Mm < 1e-9 &&
                Geometry.Difference(motion.Frames[^1].Tcp,fromPoint.BaseFromRetreatTcp!).Mm < 1e-9,
                "夹爪预览没有使用原始预抓或撤离坐标。");
        }
    }

    private void VerifyTeaching(string output)
    {
        LoadTeaching();
        SelfCheck.Require(!observationOptions.IsExpanded && basePointResult.Visibility == Visibility.Visible,
            "教学样例应默认展示三维测点换算。");
        CaptureWindow(Path.Combine(output,"grasp-flow.png"));
        var expected = candidate!.BaseFromGraspTcp!;
        CheckMotion();
        route.SelectedIndex = 1;
        var pixels = sampleFeatures!.Features;
        var collinear = sampleFeatures with { Features = pixels.Select((f,i) => f with { Pixel = [100+10*i,100] }).ToArray() };
        ExpectError(() => GraspGeometry.SolvePlanar(cell!,collinear),"共线");
        ResetFeaturePixels();
        UpdateLayout();
        foreach (var f in pixels) photo.PickImage(photo.DisplayPosition(new(f.Pixel[0],f.Pixel[1])));
        CalculateSelected();
        SelfCheck.Require(candidate != null,"教学工件 PnP 未生成抓取目标。");
        var difference = Geometry.Difference(expected,candidate!.BaseFromGraspTcp!);
        SelfCheck.Require(difference.Mm < .02 && difference.Deg < .02,"教学两路抓取位姿不一致。");
        ExportCandidate(Path.Combine(output,"grasp-planar.json"));
        CheckMotion();
        var baseline = candidate.BaseFromGraspFlange!;
        toolSix.Text = "0 0 100 0 0 0";
        withdraw.SelectedIndex = 1;
        CalculateSelected();
        SelfCheck.Require(Geometry.Difference(expected,candidate!.BaseFromGraspTcp!).Mm < .02 &&
            Math.Abs(Geometry.Difference(baseline,candidate.BaseFromGraspFlange!).Mm-20) < .02,
            "工具加长未正确改变法兰目标。");
        var advance = GraspGeometry.Origin(candidate.BaseFromRetreatTcp!) - GraspGeometry.Origin(candidate.BaseFromGraspTcp!);
        SelfCheck.Require((advance-new Vector3D(0,0,80)).Length < .001,"基座竖直撤离位移错误。");
        toolSix.Text = "";
        CalculateSelected();
        CheckMotion();
        tabs.SelectedIndex = 2;
        timeline.Value = 0;
        AdvancePlayback();
        SelfCheck.Require(timeline.Value == 1 && motionFrameText.Text.Contains("采样 2/"),"播放推进未同步三维视口。");
        timeline.Value = timeline.Maximum;
        CaptureWindow(Path.Combine(output,"ur5-motion.png"));
        var blocked = new SceneBox("测试障碍",new(-1000,-1000,-1000),new(1000,1000,1000));
        var tool = calculatedSettings!.FlangeFromGraspTcp!;
        SelfCheck.Require(WorkcellMotion.Plan(candidate,tool,WorkcellMotion.Start,[blocked],null,default)
            .Issue?.Contains("干涉") == true,"场景碰撞未报告。");
        var far = GraspGeometry.PoseSix([2900,0,650,180,0,0]);
        var unreachable = GraspGeometry.Make(calculatedSettings!,candidate.FrameId,null,far);
        SelfCheck.Require(WorkcellMotion.Plan(unreachable,tool,WorkcellMotion.Start,[],null,default)
            .Issue?.Contains("几何范围") == true,"超出模型范围的抓取未报告。");

        void CheckMotion()
        {
            SelfCheck.Require(motion is { Issue: null, Frames.Count: > 10 },motion?.Issue ?? "没有生成整臂轨迹。");
            var end = motion!.Frames[^1];
            SelfCheck.Require(Geometry.Difference(end.Tcp,candidate!.BaseFromRetreatTcp!).Mm < .15 &&
                end.Closure == 1 && end.Part != null && motion.Frames.Any(f => f.Stage == "闭爪"),
                "夹爪闭合、撤离目标或工件随动不一致。");
        }
    }

    private static void VerifyKnownPlane(Workcell settings, ExposurePose? exposure, string frameId)
    {
        var cameraPose = settings.BaseFromCamera(frameId,exposure);
        var rotation = Geometry.AxisAngle(0,1,0,.25);
        rotation[3] = 40; rotation[7] = -20; rotation[11] = 430;
        var expectedPlane = Geometry.Multiply(cameraPose,rotation);
        var p = GraspGeometry.Origin(expectedPlane);
        var x = GraspGeometry.Axis(expectedPlane,0);
        var y = GraspGeometry.Axis(expectedPlane,1);
        var n = GraspGeometry.Axis(expectedPlane,2);
        var plane = GraspGeometry.Plane(p,p+60*x,p+30*y+10*x);
        var tilted = settings with { BaseFromPlane = plane };
        var target = p+15*x+20*y+19*n;
        var direction = target+40*x;
        var intoCamera = Geometry.Inverse(cameraPose);
        double[] Raw(Point3D point)
        {
            var uv = ProjectionSteps.FromCamera(LessonGeometry.Transform(intoCamera,point),settings.Calibration.Camera)!.Pixel;
            return [uv.X,uv.Y];
        }
        var pixel = new PixelTarget(frameId,"raw",Raw(target),Raw(direction),19);
        var calculated = GraspGeometry.Calculate(tilted,pixel,exposure);
        var expected = Geometry.Multiply(GraspGeometry.Pose(target,x,y,n),settings.WorkpieceFromGraspTcp);
        SelfCheck.Require(Geometry.Difference(calculated.BaseFromGraspTcp!,expected).Mm < 1e-5,"倾斜平面、高度及旋转抓取偏置合成验证失败。");
        var z = GraspGeometry.Axis(expected,2);
        SelfCheck.Require((GraspGeometry.Origin(calculated.BaseFromPreTcp!)-
            (GraspGeometry.Origin(expected)-settings.ApproachMm*z)).Length < 1e-6,"预抓取方向错误。");
        SelfCheck.Require(Geometry.Difference(Geometry.Multiply(calculated.BaseFromGraspFlange!,settings.FlangeFromGraspTcp!),
            calculated.BaseFromGraspTcp!).Mm < 1e-9,"法兰目标和实际 TCP 偏置的乘法顺序错误。");
        double[] vertical = Geometry.Multiply(cameraPose,Geometry.AxisAngle(0,1,0,Math.PI/2));
        var c = settings.Calibration.Camera.K;
        var primary = new PixelTarget(frameId,"rectified",[c[2],c[5]],null,0);
        ExpectError(() => GraspGeometry.Calculate(tilted with { BaseFromPlane = vertical },primary,exposure),"平行");
        double[] behind = Geometry.Identity();
        behind[11] = -50;
        ExpectError(() => GraspGeometry.Calculate(tilted with { BaseFromPlane = Geometry.Multiply(cameraPose,behind) },
            primary,exposure),"相机后方");
        ExpectError(() => GraspGeometry.Plane(p,p+x,p+2*x),"共线");
    }

    private static void ExpectError(Action run,string message)
    {
        try { run(); }
        catch (InvalidDataException e) when (e.Message.Contains(message,StringComparison.Ordinal)) { return; }
        throw new InvalidDataException($"预期错误没有出现 · {message}");
    }

    private void CaptureWindow(string file)
    {
        UpdateLayout();
        var bitmap = new RenderTargetBitmap((int)ActualWidth,(int)ActualHeight,96,96,PixelFormats.Pbgra32);
        bitmap.Render(this);
        var encoder = new PngBitmapEncoder();
        encoder.Frames.Add(BitmapFrame.Create(bitmap));
        using var stream = File.Create(file);
        encoder.Save(stream);
    }
}

public partial class MainWindow
{
    internal async Task VerifyWorkcell(string folder)
    {
        var run = result!;
        var dataRoot = new DirectoryInfo(Path.GetDirectoryName(run.Frames[0].Frame.Image)!);
        while (dataRoot != null && !Directory.Exists(Path.Combine(dataRoot.FullName,"workcell-examples")))
            dataRoot = dataRoot.Parent;
        string examples = Path.Combine(dataRoot?.FullName ?? throw new InvalidDataException("缺少工位演示数据。"),
            "workcell-examples",setup.ToString());
        var demo = WorkcellFiles.Read<PixelTarget>(Path.Combine(examples,"pixels.json"));
        var image = run.Frames.Single(o => o.Frame.Id == demo.FrameId).Frame.Image;
        var window = new WorkcellWindow(setup,null) { Owner = this };
        window.Show();
        try { window.Verify(examples,image,folder,CalibrationArtifact.FromRun(run)); }
        finally { window.Close(); }

        var baselineRms = setup == Setup.EyeInHand ? 2.443 : 2.540;
        var ids = setup == Setup.EyeInHand ? new[] {"03","08","13","18","23","28"} : ["02","07","12"];
        SelfCheck.Require(run.Frames.Count(o => o.Detected != null) == (setup == Setup.EyeInHand ? 30 : 16) &&
            run.Holdout.Select(o => o.Frame.Id).SequenceEqual(ids) &&
            Math.Abs(Reports.Summary(run.Holdout,o => o.Pixels).Rms-baselineRms) <= .01,"实拍标定精度或分组回归。");

        // 开始加载另一批数据后取消，旧结果与观测仍由原界面持有。
        try
        {
            await Work(async progress =>
            {
                var operationToken = operation!.Token;
                operation.Cancel();
                await Task.Run(() => Calibration.Detect(run.Dataset,progress,operationToken),operationToken);
            });
        }
        catch (OperationCanceledException) { }
        SelfCheck.Require(ReferenceEquals(result,run),"取消操作覆盖了上一份结果。");

        var tcpRun = run with { Dataset = run.Dataset with { ToolFrames = new(RecordedEnd.Tcp,null) } };
        string tcpDir = Path.Combine(folder,"tcp-direct");
        Reports.Export(tcpRun,tcpDir);
        using var json = JsonDocument.Parse(File.ReadAllText(Path.Combine(tcpDir,"extrinsic.json")));
        var expected = setup == Setup.EyeInHand ? run.Extrinsic : run.BoardMount;
        SelfCheck.Require(json.RootElement.GetProperty("ToolMountMatrix").EnumerateArray().Select(x => x.GetDouble())
            .SequenceEqual(expected),"原始 TCP 记录的专用导出矩阵缺失。");
        var directTcp = WorkcellFiles.Read<CalibrationArtifact>(Path.Combine(tcpDir,"extrinsic.json")).Validate(setup);
        SelfCheck.Require(directTcp.Version == CalibrationArtifact.FromRun(tcpRun).Validate(setup).Version,
            "按 TCP 标定的外参无法正确回读。");
    }
}
