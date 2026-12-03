namespace HandEyes;

// 同一批图只检测一次。对照计算持有独立的 Observation，避免覆盖正式叠图和导出结果。
internal sealed record AccuracyRow(double PnpPx, double ChainPx, double TranslationMm, double RotationDeg);

internal enum AccuracyTrial { FixedK3, Horaud }

internal sealed record AccuracyComparison(AccuracyRow Baseline, AccuracyRow Candidate, int Shared,
    int BaselineValid, int TrialValid, int BaselineTraining, int TrialTraining, double? CameraTrainingRms,
    (double Mm, double Deg)? TrialReference)
{
    internal static AccuracyComparison Calculate(Run baseline, Detections observations, AccuracyTrial experiment,
        CancellationToken token = default)
    {
        var data = baseline.Dataset;
        var trial = observations with
        {
            Frames = observations.Frames.Select(o => new Observation(o.Frame, o.HeldOut)
            {
                ImageMatchesCamera = o.ImageMatchesCamera, Detected = o.Detected, Status = o.Status
            }).ToList()
        };
        var cameraFit = experiment == AccuracyTrial.FixedK3
            ? Calibration.EstimateCamera(data.Board, trial, DistortionFit.FixedK3) : null;
        var camera = cameraFit?.Camera ?? baseline.Camera;
        Calibration.Observe(data.Board,trial,camera,token);
        var fit = Calibration.Fit(baseline.Setup, trial, useHoraud: experiment == AccuracyTrial.Horaud);
        // 对照窗口只比较共同留出帧和参考外参。SPIRIT 标注绑定作者去畸变域，不能跨 K 复用。
        var run = Calibration.Verify(data with { Independent = null },baseline.Setup,trial,camera,fit,token);
        var original = baseline.Holdout.Where(f => f.Reprojected != null).ToDictionary(f => f.Frame.Id);
        var alternative = run.Holdout.Where(f => f.Reprojected != null).ToDictionary(f => f.Frame.Id);
        var ids = original.Keys.Intersect(alternative.Keys).ToArray();
        if (ids.Length == 0) throw new System.IO.InvalidDataException("两套模型没有共同有效的留出帧。");

        AccuracyRow Metrics(Dictionary<string, Observation> frames)
        {
            var paired = ids.Select(id => frames[id]).ToArray();
            return new(Reports.Summary(paired, f => Calibration.PixelError(f.Detected!, f.Reprojected!)).Rms,
                Reports.Summary(paired, f => f.Pixels).Rms, Reports.Summary(paired, f => f.Millimetres).Rms,
                Reports.Summary(paired, f => f.Degrees).Rms);
        }
        int TrainingCount(Run r) => r.Frames.Count(f => !f.HeldOut && f.CameraFromBoard != null);
        return new(Metrics(original), Metrics(alternative), ids.Length, original.Count, alternative.Count,
            TrainingCount(baseline), TrainingCount(run), cameraFit?.Rms, run.Reference);
    }
}
