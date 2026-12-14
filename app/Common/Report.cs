using System.Globalization;
using System.IO;
using System.Net;
using System.Text;
using System.Text.Json;

namespace HandEyes;

internal record ErrorSummary(int Count, double Rms, double Max, string WorstFrame);

internal static class Reports
{
    public static ErrorSummary Summary(IEnumerable<Observation> frames, Func<Observation, double?> metric)
    {
        var values = frames.Select(f => (f.Frame.Id, Value: metric(f))).Where(x => x.Value.HasValue).ToArray();
        var worst = values.MaxBy(x => x.Value);
        return new(values.Length, Math.Sqrt(values.Average(x => x.Value!.Value*x.Value.Value)),
            worst.Value!.Value, worst.Id);
    }

    public static void Export(Run run, string folder)
    {
        Directory.CreateDirectory(folder);
        var holdout = run.Holdout.ToArray();
        var px = Summary(holdout, f => f.Pixels);
        var mm = Summary(holdout, f => f.Millimetres);
        var deg = Summary(holdout, f => f.Degrees);
        var frames = run.Dataset.ToolFrames;
        var endKey = frames?.EndKey ?? "end_effector";
        bool onHand = run.Setup == Setup.EyeInHand;
        var inTool = frames?.ToolFromMounted(onHand ? run.Extrinsic : run.BoardMount);
        var json = new
        {
            Schema = 1, Algorithm = "OpenCV 4.12 / Park", Dataset = run.Dataset.Name,
            run.Dataset.Source, run.Dataset.Capture, Mode = run.Setup.ToString(), LengthUnit = "mm", AngleUnit = "deg",
            Storage = "row-major, column vectors",
            Transform = onHand ? $"T_{endKey}_camera" : "T_base_camera",
            Matrix = run.Extrinsic,
            MountTransform = onHand ? "T_base_target" : $"T_{endKey}_target",
            Mount = run.BoardMount,
            RecordedRobotFrame = frames?.Recorded.ToString() ?? "Unspecified",
            RobotPoseTransform = $"T_base_{endKey}",
            FlangeFromTool = frames?.FlangeFromTool,
            ToolMountTransform = inTool == null ? null : onHand ? "T_tool_camera" : "T_tool_target",
            ToolMountMatrix = inTool,
            run.Camera, run.Dataset.Board.Columns, run.Dataset.Board.Rows,
            run.Dataset.Board.SpacingMm, Pattern = run.Dataset.Board.Charuco != null ? "charuco" :
                run.Dataset.Board.Circles ? "asymmetric_circles" : "checkerboard",
            run.Dataset.Board.Charuco,
            PointsMm = run.Dataset.Board.Points,
            TrainingIds = run.Frames.Where(f => !f.HeldOut).Select(f => f.Frame.Id),
            ExcludedIds = run.Frames.Where(f=>f.Excluded).Select(f=>f.Frame.Id),
            ValidationIds = run.Frames.Where(f => f.HeldOut).Select(f => f.Frame.Id),
            SolverIds = run.Frames.Where(f => !f.HeldOut && !f.Excluded && f.CameraFromBoard != null).Select(f => f.Frame.Id),
            TrainingPoseGrouping = new { MaxMm = .5, MaxDeg = .15, Holdout = "every fifth group starting at third" },
            Validation = new { Pixel = px, Translation = mm, Rotation = deg },
            IndependentPlaneRmsMm = run.PlaneMm, IndependentPlaneReprojectionRmsPx = run.PlanePx,
            ReferenceTranslationMm = run.Reference?.Mm, ReferenceRotationDeg = run.Reference?.Deg,
            run.IndependentIssue, ImportIssues = run.Dataset.Issues
        };
        File.WriteAllText(Path.Combine(folder, "extrinsic.json"),
            JsonSerializer.Serialize(json, new JsonSerializerOptions { WriteIndented = true, Encoder =
                System.Text.Encodings.Web.JavaScriptEncoder.UnsafeRelaxedJsonEscaping }));

        var csv = new StringBuilder("id,image,group,status,translation_mm,rotation_deg,pixel_rms");
        for (int i = 0; i < 16; i++) csv.Append($",robot_{i/4}{i%4}");
        csv.Append(",capture_sync");
        csv.AppendLine();
        foreach (var entry in run.Frames)
        {
            csv.AppendLine(string.Join(",", Csv(entry.Frame.Id), Csv(Path.GetFileName(entry.Frame.Image)), Csv(entry.Group),
                Csv(entry.Status), Num(entry.Millimetres), Num(entry.Degrees), Num(entry.Pixels),
                string.Join(",", entry.Frame.Robot.Select(v => v.ToString("G17", CultureInfo.InvariantCulture))),
                Csv(entry.Frame.Input?.Sync ?? "时间未核验")));
        }
        File.WriteAllText(Path.Combine(folder, "frames.csv"), csv.ToString(), new UTF8Encoding(true));
        File.WriteAllText(Path.Combine(folder, "report.html"), Html(run, px, mm, deg));
    }

    private static string Html(Run run, ErrorSummary px, ErrorSummary mm, ErrorSummary deg)
    {
        string Metric(string label, string unit, ErrorSummary m) =>
            $"<tr><td>{label}</td><td>{m.Count}</td><td>{Num(m.Rms)} {unit}</td><td>{Num(m.Max)} {unit}</td><td>{H(m.WorstFrame)}</td></tr>";
        string reference = run.Reference is {} r
            ? $"与作者参考外参的平移差 {Num(r.Mm)} mm，旋转夹角 {Num(r.Deg)}°。参考值来自独立 AprilTag 和支架。"
            : "";
        string plane = run.PlaneMm is {} p
            ? $"SPIRIT 四视图平面度 RMS {Num(p)} mm，去畸变像素重投影 RMS {Num(run.PlanePx)} px。"
            : H(run.IndependentIssue ?? "");
        var rows = run.Frames.Select(f => $"<tr><td>{H(f.Frame.Id)}</td><td>{f.Group}</td><td>{H(f.Status)}</td><td>{Num(f.Millimetres)}</td><td>{Num(f.Degrees)}</td><td>{Num(f.Pixels)}</td></tr>");
        var issues = string.Join("", run.Dataset.Issues.Select(i => $"<li>{H(i)}</li>"));
        string toolInfo = "";
        if (run.Dataset.ToolFrames is {} toolFrames &&
            toolFrames.ToolFromMounted(run.Setup == Setup.EyeInHand ? run.Extrinsic : run.BoardMount) is {} mounted)
        {
            bool onHand = run.Setup == Setup.EyeInHand;
            var offset = toolFrames.FlangeFromTool is {} matrix
                ? $"<p>TCP → 法兰（控制器偏置，mm）</p><pre>{Geometry.Show(matrix)}</pre>" : "";
            toolInfo = $"<h2>工具安装关系</h2>{offset}<p>{(onHand ? "相机" : "标定板")} → TCP（mm）</p><pre>{Geometry.Show(mounted)}</pre>";
        }
        string source = run.Dataset.Source.StartsWith("https://", StringComparison.Ordinal)
            ? $"<a href='{H(run.Dataset.Source)}'>{H(run.Dataset.Name)}</a>"
            : H(run.Dataset.Name);
        var quality=CameraImageQuality.Check(run.Frames,run.Camera.Width,run.Camera.Height);
        string advice=string.Join("",quality.Items.Select(i=>
            $"<li>{(i.Passed?"✓":"提醒")} {H(i.Name)} · {H(i.Reading)} {(i.Passed?"":H(i.Advice))}</li>"));
        string bars=string.Join("",run.Holdout.Select(f=>
            $"<div class='bar'><b>{H(f.Frame.Id)}</b><meter value='{Num(f.Pixels)}' max='{Num(Math.Max(.001,px.Max))}'></meter> <span>{Num(f.Pixels)} px</span></div>"));
        return $$"""
            <!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>手眼标定精度报告</title>
            <style>body{font:16px 'Microsoft YaHei',sans-serif;color:#182735;margin:40px auto;max-width:1050px;padding:0 20px}h1,h2{color:#102d43}
            table{border-collapse:collapse;width:100%}th,td{padding:9px 12px;border-bottom:1px solid #dae4ed;text-align:left}
            th,pre{background:#edf4f9}pre{padding:18px;overflow:auto}.meta{color:#436277}
            .head{background:#113346;color:white;padding:22px 26px;border-radius:10px}.head h1,.head a{color:white}
            .scores{display:flex;gap:14px;margin:16px 0;flex-wrap:wrap}.scores div{background:#e6f5f2;flex:1;padding:18px;border-radius:8px}
            .scores b{display:block;font-size:24px;color:#006860} .bar{display:flex;align-items:center;gap:14px}
            .bar b{width:15%;overflow-wrap:anywhere}.bar meter{flex:1;height:22px}.bar span{width:125px}
            tr:nth-child(even){background:#f6f9fb}h2{margin:30px 0 12px}pre{font:15px Consolas,monospace}
            @media print{tr,pre,.scores{break-inside:avoid}.head,.head h1,.head a{background:white;color:black} }
            </style>
            <div class="head"><h1>手眼标定精度报告</h1><p>{{source}} · OpenCV 4.12 / Park · 标定版本 {{CalibrationArtifact.FromRun(run).Version}}</p></div>
            <div class="scores"><div>留出预测 RMS<b>{{Num(px.Rms)}} px</b></div><div>板原点差 RMS<b>{{Num(mm.Rms)}} mm</b></div>
            <div>板姿态差 RMS<b>{{Num(deg.Rms)}}°</b></div></div>
            <p>本报告比较独立留出图像的观测与预测。工具实际到点精度需结合工位实测记录验收。</p>
            <h2>采集诊断</h2><ul>{{advice}}</ul>
            <h2>各留出帧预测误差</h2>{{bars}}
            <h2>{{run.Direction}}</h2><p>矩阵作用于列向量，平移单位 mm。</p><pre>{{Geometry.Show(run.Extrinsic)}}</pre>
            <h2>{{run.MountDirection}}</h2><pre>{{Geometry.Show(run.BoardMount)}}</pre>
            <p>frames.csv 中各 robot 列保存「{{run.Dataset.EndName}} → 基座」矩阵。</p>{{toolInfo}}
            <h2>留出姿态验证</h2><p>使用已冻结的标定结果预测标定板。平移及旋转与该帧的 PnP 位姿比较。像素误差为预测点与检测点距离的 RMS。</p>
            <table><tr><th>指标</th><th>有效帧数</th><th>RMS</th><th>最大</th><th>最大值帧号</th></tr>
            {{Metric("板位置差","mm",mm)}}{{Metric("板姿态差","°",deg)}}{{Metric("角点预测误差","px",px)}}</table>
            <p>验证组有效 {{px.Count}} / {{run.Frames.Count(f => f.HeldOut)}} 帧。标定组使用 {{run.Frames.Count(f => !f.HeldOut && !f.Excluded && f.CameraFromBoard != null)}} 帧。</p>
            <p>{{reference}}{{plane}}</p>
            <h2>逐帧记录</h2><table><tr><th>ID</th><th>分组</th><th>状态</th><th>mm</th><th>°</th><th>px</th></tr>
            {{string.Join("",rows)}}</table>
            <h2>配对诊断</h2><ul>{{issues}}</ul><p>内参、畸变、板参数、安装关系和帧号见 extrinsic.json。原始配对和标准化机器人位姿见 frames.csv。</p>
            </html>
            """;
    }

    private static string Csv(string s) => "\"" + s.Replace("\"", "\"\"") + "\"";
    private static string H(string s) => WebUtility.HtmlEncode(s);
    private static string Num(double? v) => v?.ToString("0.0000", CultureInfo.InvariantCulture) ?? "";
}

