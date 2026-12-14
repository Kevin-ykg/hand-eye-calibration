using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;

namespace HandEyes;

internal sealed partial class WorkcellWindow
{
    private readonly TextBox planeMatrix = new(), pixelCenter = new(), pixelDirection = new(), partHeight = new();
    private readonly ComboBox pixelDomain = Choices("原图 · raw", "校正图 · rectified");
    private readonly CopyText planeOutput = Readout(), fieldOutput = Readout(), trialStatus = Readout();
    private readonly TextBox positionLimit = new(), angleLimit = new(), repeatLimit = new(), rateLimit = new();
    private readonly Button exportField = new() { Content = "导出验收报告…", IsEnabled = false };
    private AcceptanceReport? fieldReport;
    private FieldTrial[] trials = [];
    private PixelTarget? usedPixel;
    private string? planeBase;

    private void OpenStation(string path)
    {
        Load(WorkcellFiles.Read<Workcell>(path));
        checkCalibration.IsEnabled = true;
        ShowConfiguration();
        notice.Text = "已打开工位配置 · 观测与曝光需重新载入";
    }

    private void SaveStation(string path)
    {
        if (calibrationCheck) throw new InvalidDataException("模拟试跑参数不能保存为现场工位。");
        var value = ApplyEditor() with { Limits = ReadLimits(), BaseFromPlane = ReadPlane() };
        WorkcellFiles.Save(path, value.Validate(mode));
    }

    private void ClearStationInputs(Workcell value)
    {
        trials = [];
        ClearFieldReport();
        trialStatus.Text = "尚未导入点检记录";
        planeBase = value.BaseId;
        planeMatrix.Text = MatrixText(value.BaseFromPlane);
        pixelCenter.Text = pixelDirection.Text = planeOutput.Text = "";
        pixelDomain.SelectedIndex = 0;
        partHeight.Text = "0";
        positionLimit.Text = N(value.Limits?.PositionMm);
        angleLimit.Text = N(value.Limits?.AngleDeg);
        repeatLimit.Text = N(value.Limits?.RepeatabilityMm);
        rateLimit.Text = N(value.Limits?.SuccessPercent);
    }

    private double[]? ReadPlane()
    {
        if (string.IsNullOrWhiteSpace(planeMatrix.Text)) return null;
        if (planeBase != baseId.Text.Trim()) throw new InvalidDataException("基座 ID 已变化，请重新输入工作平面。");
        return OptionalMatrix(planeMatrix);
    }

    private UIElement PlaneView()
    {
        var p = StepPanel("平面交点与抓取方向");
        p.Margin = new Thickness(18);
        p.MaxWidth = 880;
        p.Children.Add(Caption("使用抓取换算页的帧 ID、曝光位姿、工具和进退参数。平面 +Z 指向工件高度方向，中心到方向点定义工件 +X。"));
        p.Children.Add(Row(Button("导入工作平面…", () => PickFile("平面 JSON|*.json", path =>
        {
            var value = WorkcellFiles.Read<WorkPlaneInput>(path);
            if (value.BaseId != baseId.Text.Trim()) throw new InvalidDataException("工作平面与当前基座 ID 不一致。");
            planeMatrix.Text = MatrixText(WorkcellFiles.MatrixMm(value.Matrix, value.LengthUnit));
            planeBase = value.BaseId;
        })), Button("导入像素…", () => PickFile("像素 JSON|*.json", path => SetPixelInput(WorkcellFiles.Read<PixelTarget>(path))))));
        Add(p, "平面 → 基座 (mm)", planeMatrix, 4);
        Add(p, "像素域", pixelDomain);
        Add(p, "中心 u v (px)", pixelCenter);
        Add(p, "方向点 u v（可选）", pixelDirection);
        Add(p, "高度 (mm)", partHeight);
        p.Children.Add(Row(Button("计算交点", EvaluatePlane), Button("导出候选…", () =>
        {
            if (usedPixel == null || candidate?.BaseFromGraspTcp == null) throw new InvalidDataException("请填写方向点并计算完整抓取目标。");
            SaveFile("plane-candidate.json", ExportCandidate);
        })));
        p.Children.Add(planeOutput);
        planeMatrix.TextChanged += (_, _) => planeBase = baseId.Text.Trim();
        foreach (var box in new[] { planeMatrix, pixelCenter, pixelDirection, partHeight }) box.TextChanged += (_, _) => InvalidateOutputs();
        pixelDomain.SelectionChanged += (_, _) => InvalidateOutputs();
        return Scroll(p);
    }

    private void SetPixelInput(PixelTarget target)
    {
        if (target.Domain is not ("raw" or "rectified")) throw new InvalidDataException("未知像素域。");
        SyncFrame(target.FrameId);
        pixelDomain.SelectedIndex = target.Domain == "raw" ? 0 : 1;
        pixelCenter.Text = MatrixText(target.Center, 2);
        pixelDirection.Text = MatrixText(target.Direction, 2);
        partHeight.Text = N(target.HeightMm);
    }

    private void EvaluatePlane()
    {
        ClearCandidate();
        planeOutput.Text = "";
        var settings = (TeachingSettings() with { BaseFromPlane = ReadPlane() }).Validate(mode);
        var input = new PixelTarget(frame.Text.Trim(), pixelDomain.SelectedIndex == 0 ? "raw" : "rectified",
            VectorValues(pixelCenter.Text, 2, "中心"), string.IsNullOrWhiteSpace(pixelDirection.Text) ? null :
            VectorValues(pixelDirection.Text, 2, "方向点"), WorkcellFiles.Number(partHeight.Text, "高度"));
        var output = GraspGeometry.Calculate(settings, input, exposure, withdraw.SelectedIndex == 1);
        var pt = output.WorkpieceInBase;
        planeOutput.Text = $"帧 {input.FrameId}   ·   基座 {settings.BaseId}   ·   交点 ({pt.X:F3}, {pt.Y:F3}, {pt.Z:F3}) mm";
        if (output.BaseFromGraspTcp == null) { planeOutput.Text += "\n仅计算位置。填写方向点后可计算抓取姿态。"; return; }
        candidate = output;
        calculatedSettings = settings;
        usedPixel = input;
        ShowCandidate();
        planeOutput.Text += "\n" + positions.Text;
        PrepareMotion();
    }

    private UIElement AcceptanceView()
    {
        var p = StepPanel("独立测量与现场验收");
        p.Margin = new Thickness(18); p.MaxWidth = 880;
        p.Children.Add(Caption("先核对工位配置中的基座和抓取 TCP。公差采用实际任务要求。演示数据和控制器回读不能证明实物到点精度。"));
        Add(p, "位置上限 (mm)", positionLimit);
        Add(p, "角度上限 (°)", angleLimit);
        Add(p, "重复性 RMS (mm)", repeatLimit);
        Add(p, "成功率下限 (%)", rateLimit);
        p.Children.Add(Row(Button("导入点检 CSV…", () => PickFile("点检 CSV|*.csv", ReadTrials)),
            Button("计算验收指标", EvaluateField), exportField));
        p.Children.Add(trialStatus);
        p.Children.Add(fieldOutput);
        exportField.Click += (_, _) => Act(() => SaveFile("field-acceptance.json", path =>
            WorkcellFiles.Save(path, fieldReport ?? throw new InvalidDataException("请先复算。"))));
        foreach (var field in new[] { positionLimit, angleLimit, repeatLimit, rateLimit })
            field.TextChanged += (_, _) => ClearFieldReport();
        return Scroll(p);
    }

    private void DiscardTrials()
    {
        if (updating || trials.Length == 0) return;
        trials = [];
        ClearFieldReport();
        trialStatus.Text = "工位参数已更改，请重新导入点检记录。";
    }

    private void ReadTrials(string path)
    {
        ClearFieldReport();
        trials = [];
        trialStatus.Text = "尚未导入点检记录";
        trials = FieldAcceptance.Read(path);
        trialStatus.Text = $"{System.IO.Path.GetFileName(path)}   ·   {trials.Length} 条记录";
    }

    private AcceptanceLimits ReadLimits()
    {
        double? Read(TextBox b) => string.IsNullOrWhiteSpace(b.Text) ? null : WorkcellFiles.Number(b.Text, "公差");
        var limits = new AcceptanceLimits(Read(positionLimit), Read(angleLimit), Read(repeatLimit), Read(rateLimit));
        limits.Validate();
        return limits;
    }

    private void ClearFieldReport()
    {
        fieldReport = null;
        fieldOutput.Text = "";
        exportField.IsEnabled = false;
    }

    private void EvaluateField()
    {
        ClearFieldReport();
        var settings = ApplyEditor() with { Limits = ReadLimits() };
        if (calibrationCheck) throw new InvalidDataException("模拟试跑窗口不能用于现场验收。");
        var report = FieldAcceptance.Calculate(settings, trials);
        string Metric(string label, FieldMetric? m) => m == null ? $"{label}   —" :
            $"{label}   RMS {m.RmsMm:F3} mm     最大 {m.MaxMm:F3} mm     记录 {m.WorstTrial}";
        static string Value(double? v, string unit) => v is { } x ? $"{x:F3}{unit}" : "—";
        fieldOutput.Foreground = report.Status == "通过" ? Brushes.Teal : report.Status == "未通过" ? Brushes.Firebrick : Brushes.SaddleBrown;
        fieldOutput.Text = $"{report.Status}    {string.Join(" · ", report.Findings)}\n\n" +
            $"{Metric("视觉预测", report.Vision)}\n{Metric("实物到点", report.Arrival)}\n{Metric("控制器回读", report.ControllerReadback)}\n" +
            $"最大角度差    预测 {Value(report.WorstVisionAngleDeg, "°")}    实测 {Value(report.WorstActualAngleDeg, "°")}\n" +
            $"抓取成功 {report.SuccessfulPicks} / {report.PickAttempts}    {Value(report.SuccessPercent, "%")}\n" +
            string.Join("\n", report.Repeatability.Select(t => $"{t.PointId}    重复 {t.Count} 次    RMS {t.RmsMm:F3} mm"));
        fieldReport = report;
        exportField.IsEnabled = true;
    }
}
