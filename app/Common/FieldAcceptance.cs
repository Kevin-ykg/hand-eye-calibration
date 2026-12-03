using System.IO;
using System.Windows.Media.Media3D;
using Microsoft.VisualBasic.FileIO;

namespace HandEyes;

internal record AcceptanceLimits(double? PositionMm, double? AngleDeg, double? RepeatabilityMm, double? SuccessPercent)
{
    internal void Validate()
    {
        if (new[] {PositionMm,AngleDeg,RepeatabilityMm,SuccessPercent}.Any(v => v.HasValue &&
            (!double.IsFinite(v.Value) || v.Value < 0)) || AngleDeg > 180 || SuccessPercent > 100)
            throw new InvalidDataException("验收公差须为有限非负数字，角度至多 180°，成功率至多 100%。");
    }
}

internal record FieldTrial(string TrialId, string PointId, string Location, string ReferenceMethod,
    string ActualMethod, bool Demo, bool? PickSucceeded, Point3D Predicted, Point3D Reference, Point3D? Actual,
    double? VisionAngleDeg, double? ActualAngleDeg, Point3D? PredictedRotationDeg = null,
    Point3D? ReferenceRotationDeg = null, Point3D? ActualRotationDeg = null)
{
    internal Vector3D Vision => Predicted-Reference;
    internal Vector3D? Arrival => Actual is {} p ? p-Reference : null;
    internal bool Physical => ActualMethod is "taught_touch" or "independent_gauge";
}

internal record FieldMetric(int Count, Vector3D BiasMm, double RmsMm, double MaxMm, string WorstTrial);
internal record PointRepeatability(string PointId, string Method, int Count, double RmsMm);
internal record AcceptanceReport(string Status, string Workcell, string CalibrationVersion, string CalibrationSource,
    string BaseId, string ToolId, bool Demo, AcceptanceLimits? Limits,
    FieldMetric? Vision, FieldMetric? Arrival, FieldMetric? ControllerReadback, double? WorstVisionAngleDeg,
    double? WorstActualAngleDeg, PointRepeatability[] Repeatability, int PickAttempts, int SuccessfulPicks,
    double? SuccessPercent, string[] Findings, FieldTrial[] Trials);

internal static class FieldAcceptance
{
    internal const string Header = "trial_id,point_id,location,evidence,reference_source,actual_source,pick_success," +
        "pred_x,pred_y,pred_z,ref_x,ref_y,ref_z,actual_x,actual_y,actual_z," +
        "pred_rx,pred_ry,pred_rz,ref_rx,ref_ry,ref_rz,actual_rx,actual_ry,actual_rz";

    internal static FieldTrial[] Read(string path)
    {
        using var csv = new TextFieldParser(path) { TextFieldType = FieldType.Delimited };
        csv.SetDelimiters(",");
        var header = Header.Split(',');
        if (csv.ReadFields() is not {} fields || !fields.SequenceEqual(header))
            throw new InvalidDataException("点检 CSV 的列与现场点检模板不符。");
        var entries = new List<FieldTrial>();
        var ids = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
        while (!csv.EndOfData)
        {
            long line = csv.LineNumber;
            var row = csv.ReadFields();
            if (row == null) continue;
            if (row.Length != header.Length) throw new InvalidDataException($"第 {line} 行列数错误。");
            try
            {
                if (row[0].Length == 0 || !ids.Add(row[0]) || row[1].Length == 0 || row[2].Length == 0)
                    throw new InvalidDataException("试验 ID 须唯一，并填写点位 ID 和工作区域。");
                if (row[3] is not ("field" or "demo") || row[4] is not ("taught_touch" or "independent_gauge") ||
                    row[5] is not ("" or "taught_touch" or "independent_gauge" or "controller_readback"))
                    throw new InvalidDataException("请按模板填写样例／现场标识及测量来源。参考值需由示教触点或独立量具建立。");
                bool? success = row[6] switch { "" => null, "1" => true, "0" => false,
                    _ => throw new InvalidDataException("抓取结果填写 1、0 或留空。") };
                Point3D? Triplet(int i)
                {
                    if (row[i].Length + row[i+1].Length + row[i+2].Length == 0) return null;
                    return new(WorkcellFiles.Number(row[i],header[i]),WorkcellFiles.Number(row[i+1],header[i+1]),
                        WorkcellFiles.Number(row[i+2],header[i+2]));
                }
                var predicted = Triplet(7) ?? throw new InvalidDataException("缺少预测位置。");
                var reference = Triplet(10) ?? throw new InvalidDataException("缺少参考位置。");
                var actual = Triplet(13);
                if (actual.HasValue != (row[5].Length > 0))
                    throw new InvalidDataException("实际工具位置和测量来源须同时填写。");
                var referenceAngle = Triplet(19);
                var predictedAngle = Triplet(16);
                var actualAngle = Triplet(22);
                if (actualAngle.HasValue && !actual.HasValue) throw new InvalidDataException("缺少实际工具位置。");
                entries.Add(new(row[0],row[1],row[2],row[4],row[5],row[3] == "demo",success,predicted,reference,actual,
                    Angle(predictedAngle,referenceAngle), Angle(actualAngle,referenceAngle),
                    predictedAngle,referenceAngle,actualAngle));
            }
            catch (InvalidDataException ex) { throw new InvalidDataException($"现场点检第 {line} 行 · {ex.Message}",ex); }
        }
        return entries.ToArray();
    }

    private static double? Angle(Point3D? measured, Point3D? reference)
    {
        if (measured == null || reference == null) return null;
        double[] Rotation(Point3D p)
        {
            var axis = (Vector3D)p;
            double angle = axis.Length;
            if (!double.IsFinite(angle) || angle > 360) throw new InvalidDataException("旋转向量的模长须在 0～360°。");
            if (angle == 0) return Geometry.Identity();
            axis.Normalize();
            return Geometry.AxisAngle(axis.X,axis.Y,axis.Z,angle*Math.PI/180);
        }
        return Geometry.Difference(Rotation(measured.Value),Rotation(reference.Value)).Deg;
    }

    internal static AcceptanceReport Calculate(Workcell cell, FieldTrial[] trials)
    {
        static FieldMetric? Metric(IEnumerable<(string Id, Vector3D Error)> source)
        {
            var data = source.ToArray();
            if (data.Length == 0) return null;
            var worst = data.MaxBy(x => x.Error.LengthSquared);
            var mean = data.Aggregate(new Vector3D(),(sum,row) => sum+row.Error) / data.Length;
            return new(data.Length,mean,Math.Sqrt(data.Average(x => x.Error.LengthSquared)),worst.Error.Length,worst.Id);
        }
        var physical = trials.Where(t => t.Physical && t.Actual.HasValue).ToArray();
        var vision = Metric(trials.Select(t => (t.TrialId,t.Vision)));
        var arrival = Metric(physical.Select(t => (t.TrialId,t.Arrival!.Value)));
        var readback = Metric(trials.Where(t => t.ActualMethod == "controller_readback" && t.Actual.HasValue)
            .Select(t => (t.TrialId,t.Arrival!.Value)));
        var repeat = physical.GroupBy(t => (t.PointId,t.ActualMethod)).Where(g => g.Count() > 1).Select(g =>
        {
            var positions = g.Select(t => (Vector3D)t.Actual!.Value).ToArray();
            var mean = positions.Aggregate(new Vector3D(),(sum,value) => sum+value) / positions.Length;
            return new PointRepeatability(g.Key.PointId,g.Key.ActualMethod,positions.Length,
                Math.Sqrt(positions.Average(value => (value-mean).LengthSquared)));
        }).ToArray();
        var visionAngle = trials.Select(t => t.VisionAngleDeg).DefaultIfEmpty().Max();
        var actualAngle = physical.Select(t => t.ActualAngleDeg).DefaultIfEmpty().Max();
        int attempts = trials.Count(t => t.PickSucceeded.HasValue), successes = trials.Count(t => t.PickSucceeded == true);
        double? rate = attempts == 0 ? null : 100.0*successes/attempts;
        var limits = cell.Limits;
        bool demo = cell.Calibration.Demo || trials.Any(t => t.Demo);
        var pending = new List<string>();
        var exceeded = new List<string>();
        if (demo) pending.Add("演示标定或演示测量");
        if (string.IsNullOrWhiteSpace(cell.BaseId) || string.IsNullOrWhiteSpace(cell.GraspToolId)) pending.Add("缺少基座或工具 ID");
        if (cell.ReviewIntrinsics || cell.ReviewExtrinsics || cell.ReviewTool) pending.Add("工位变更待复核");
        if (limits?.PositionMm == null) pending.Add("缺少位置公差");
        if (trials.Length == 0 || physical.Length != trials.Length) pending.Add("缺少一个或多个实物到点测量");
        if (limits?.AngleDeg != null && (physical.Length != trials.Length ||
            physical.Any(t => t.ActualAngleDeg == null || t.VisionAngleDeg == null))) pending.Add("缺少角度对照");
        var repeatedPoints = repeat.Select(r => r.PointId).ToHashSet();
        if (limits?.RepeatabilityMm != null && (repeat.Length == 0 ||
            physical.Any(t => !repeatedPoints.Contains(t.PointId))))
            pending.Add("缺少一个或多个点位的同点重复测量");
        if (limits?.SuccessPercent != null && rate == null) pending.Add("缺少抓取成败记录");
        if (vision?.MaxMm > limits?.PositionMm || arrival?.MaxMm > limits?.PositionMm) exceeded.Add("位置误差超公差");
        if (visionAngle > limits?.AngleDeg || actualAngle > limits?.AngleDeg) exceeded.Add("角度误差超公差");
        if (repeat.Any(r => r.RmsMm > limits?.RepeatabilityMm)) exceeded.Add("重复性 RMS 超公差");
        if (rate < limits?.SuccessPercent) exceeded.Add("抓取成功率低于要求");
        string status = pending.Count > 0 ? "待现场验收" : exceeded.Count > 0 ? "未通过" : "通过";
        return new(status,cell.Name,cell.Calibration.Version,cell.Calibration.Source,cell.BaseId,cell.GraspToolId,demo,limits,
            vision,arrival,readback,visionAngle,actualAngle,repeat,attempts,successes,rate,[..pending,..exceeded],trials);
    }
}
