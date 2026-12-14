using System.Globalization;
using System.IO;
using Microsoft.VisualBasic.FileIO;

namespace HandEyes;

internal sealed partial class WorkcellWindow
{
    private void UpdateInputStatus()
    {
        pointHelp.Text = importedPoint?.Frame == "sensor" ?
            "已导入传感器系 XYZ，换算时使用文件里的「传感器 → 标定相机」。" :
            "输入夹爪要对准的点在标定相机中的 X Y Z。+X 向画面右，+Y 向画面下，+Z 朝镜头前方。";
        if (cell is not {} settings)
        {
            inputStatus.Text = "先加载标定结果，或运行教学样例。";
            toolSource.Text = "";
            return;
        }
        string id = frame.Text.Trim();
        string endFrame = end.SelectedItem as string ?? "";
        var missing = new List<string>();
        if (settings.ReviewIntrinsics || settings.ReviewExtrinsics || settings.ReviewTool)
            missing.Add("工位配置待复核");
        if (id.Length == 0) missing.Add("帧 ID");
        if (mode == Setup.EyeInHand)
        {
            if (baseId.Text.Trim().Length == 0 || end.SelectedIndex < 1 ||
                (endFrame == "tool" && captureTool.Text.Trim().Length == 0))
                missing.Add("工位配置中的基座／标定末端");
            if (exposure == null || exposure.FrameId != id)
                missing.Add("当前帧的曝光位姿");
            else if (exposure.BaseId != baseId.Text.Trim() || exposure.EndFrame != endFrame ||
                (endFrame == "tool" && exposure.ToolId != captureTool.Text.Trim()))
                missing.Add("与工位配置一致的曝光基座和末端");
        }
        if (route.SelectedIndex == 0)
        {
            if (string.IsNullOrWhiteSpace(xyz.Text)) missing.Add("步骤 2 的抓取点 XYZ");
            if (string.IsNullOrWhiteSpace(angles.Text)) missing.Add("步骤 3 的夹爪朝向");
        }
        else if (route.SelectedIndex == 1 && (image == null || featurePixels.Count < 4 || featurePixels.Count != FeatureLines().Length))
            missing.Add("工件图像和至少四个同名点");
        else if (route.SelectedIndex == 2 && (spatial == null || spatial.FrameId != id))
            missing.Add("当前帧的三维位姿 JSON");
        inputStatus.Text = missing.Count == 0 ? "可以计算抓取。修改输入后请重新计算。" :
            "待填写 · " + string.Join("、",missing);
        if (string.IsNullOrWhiteSpace(toolSix.Text) && settings.FlangeFromGraspTcp == null)
            inputStatus.Text += " 填写 TCP 安装位姿后可求法兰与检查 UR5。";
        toolSource.Text = string.IsNullOrWhiteSpace(toolSix.Text) && settings.FlangeFromGraspTcp is {} matrix ?
            $"使用工位工具矩阵 · 安装 XYZ ({matrix[3]:F3}, {matrix[7]:F3}, {matrix[11]:F3}) mm" : "";
    }

    private (string FrameId, string BaseId, string EndFrame, string? ToolId) CurrentExposureIdentity()
    {
        var settings = ApplyEditor();
        string id = frame.Text.Trim();
        if (id.Length == 0) throw new InvalidDataException("请先填写测点的帧 ID，再提供同帧的曝光位姿。");
        string endFrame = settings.Calibration.EndFrame.Length > 0 ? settings.Calibration.EndFrame : settings.CaptureEndFrame;
        if (string.IsNullOrWhiteSpace(settings.BaseId) || endFrame is not ("flange" or "tool") ||
            (endFrame == "tool" && string.IsNullOrWhiteSpace(settings.CaptureToolId)))
            throw new InvalidDataException("请先在「工位配置」填写基座 ID、标定使用的末端类型，以及使用 TCP 时的工具 ID。");
        return (id,settings.BaseId,endFrame,endFrame == "tool" ? settings.CaptureToolId : null);
    }

    private void ApplyManualExposure()
    {
        var identity = CurrentExposureIdentity();
        var values = Datasets.Numbers(exposureEntry.Text.Replace('\r',' ').Replace('\n',' ')).ToArray();
        var matrix = values.Length switch
        {
            6 => GraspGeometry.PoseSix(values),
            16 => values,
            _ => throw new InvalidDataException("曝光位姿须填写 6 个位姿参数或 16 个矩阵元素。")
        };
        SetExposure(new(identity.FrameId,identity.BaseId,identity.EndFrame,identity.ToolId,"mm",matrix));
        exposureEditor.IsExpanded = false;
    }

    private void LoadExposureFromReport(string path)
    {
        var identity = CurrentExposureIdentity();
        var id = identity.FrameId;
        var companion = Path.Combine(Path.GetDirectoryName(path) ?? "", "extrinsic.json");
        if (File.Exists(companion) &&
            WorkcellFiles.Read<CalibrationArtifact>(companion).Validate(mode).Version != cell!.Calibration.Version)
            throw new InvalidDataException("这份 frames.csv 旁的外参和当前标定不同。请选择本次标定导出的帧表。");
        using var csv = new TextFieldParser(path) { TextFieldType = FieldType.Delimited };
        csv.SetDelimiters(",");
        var names = csv.ReadFields() ?? [];
        int idColumn = Array.IndexOf(names,"id");
        var matrixColumns = Enumerable.Range(0,16).Select(i => Array.IndexOf(names,$"robot_{i/4}{i%4}")).ToArray();
        if (idColumn < 0 || matrixColumns.Any(i => i < 0) ||
            names.Count(n => n == "id") != 1 || matrixColumns.Distinct().Count() != 16)
            throw new InvalidDataException("请选择主窗口导出结果中的 frames.csv，帧表须包含 id 和 robot_00 至 robot_33。");
        double[]? matrix = null;
        while (!csv.EndOfData)
        {
            var row = csv.ReadFields() ?? [];
            if (row.Length <= idColumn || row[idColumn] != id) continue;
            if (matrix != null) throw new InvalidDataException($"导出帧表中存在多个帧 ID {id}。");
            if (matrixColumns.Any(i => i >= row.Length))
                throw new InvalidDataException($"帧 {id} 的曝光位姿列不完整。");
            matrix = matrixColumns.Select(i => WorkcellFiles.Number(row[i],"曝光位姿矩阵元素")).ToArray();
        }
        if (matrix == null)
            throw new InvalidDataException($"导出帧表没有帧 {id}。如果是另外拍摄的一帧，请导入它自己的曝光位姿 JSON。");
        SetExposure(new(id,identity.BaseId,identity.EndFrame,identity.ToolId,"mm",matrix));
    }

    private void RunCalibrationCheck()
    {
        var artifact = cell?.Calibration ?? throw new InvalidDataException("请先加载标定结果。");
        var preview = new WorkcellWindow(mode,null) { Owner = this };
        preview.PrepareCalibrationCheck(artifact);
        preview.ShowDialog();
    }

    private void PrepareCalibrationCheck(CalibrationArtifact artifact)
    {
        // 使用当前外参从已知的 UR5 目标反推数学测试输入。它与物体是否在真实相机视野内无关。
        string endFrame = artifact.EndFrame == "tool" ? "tool" : "flange";
        const string id = "calibration-check";
        const string testBase = "ur5-check";
        const string testTool = "check-tool";
        var tool = GraspGeometry.PoseSix([0,0,80,0,0,0]);
        var settings = Workcell.Create(artifact) with
        {
            BaseId = testBase, CaptureEndFrame = endFrame, CaptureToolId = testTool, GraspToolId = testTool,
            FlangeFromGraspTcp = tool, ApproachMm = 50, RetreatMm = 80
        };
        Load(settings);
        motionMode.SelectedIndex = 1;
        preDistance.Text = N(settings.ApproachMm);
        exitDistance.Text = N(settings.RetreatMm);
        calibrationCheck = true;
        ((System.Windows.Controls.TabItem)tabs.Items[4]).Visibility=System.Windows.Visibility.Collapsed;
        if (mode == Setup.EyeInHand)
        {
            var flange = WorkcellMotion.Chain(WorkcellMotion.Start)[6];
            var capture = endFrame == "tool" ? Geometry.Multiply(flange,artifact.FlangeFromTool ?? Geometry.Identity()) : flange;
            SetExposure(new(id,testBase,endFrame,endFrame == "tool" ? testTool : null,"mm",capture));
        }
        var known = Geometry.Multiply(WorkcellMotion.Chain(WorkcellMotion.SampleGrasp)[6],tool);
        ConfigureSimulationScene(GraspGeometry.Origin(known));
        var cameraFromBase = Geometry.Inverse(settings.BaseFromCamera(id,exposure));
        var point = LessonGeometry.Transform(cameraFromBase,GraspGeometry.Origin(known));
        frame.Text = id;
        xyz.Text = string.Create(CultureInfo.InvariantCulture,$"{point.X:G17} {point.Y:G17} {point.Z:G17}");
        angles.Text = EulerText(known);
        CalculateSelected();
        header.Text = "外参通路试跑 · " + header.Text;
        notice.Text = "使用当前外参及模拟观测／工具。关闭此窗口可继续录入实际数据。";
        tabs.SelectedIndex = 2;
    }
}
