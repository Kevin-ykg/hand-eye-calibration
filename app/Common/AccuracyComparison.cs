namespace HandEyes;

// 同一批图只检测一次。对照计算持有独立的 Observation，避免覆盖正式叠图和导出结果。
internal sealed record AccuracyRow(double PnpPx, double ChainPx, double TranslationMm, double RotationDeg);

internal sealed record ReferenceError(double Mm,double Deg);

internal enum AccuracyTrial { FixedK3, Horaud, Tsai, Andreff, Daniilidis, Robust }

internal sealed record AccuracyComparison(AccuracyRow Baseline, AccuracyRow Candidate, int Shared,
    int BaselineValid, int TrialValid, int BaselineTraining, int TrialTraining, double? CameraTrainingRms,
    ReferenceError? TrialReference)
{
    internal static AccuracyComparison Calculate(Run baseline, Detections observations, AccuracyTrial experiment,
        CancellationToken token = default)
    {
        var data = baseline.Dataset;
        var trial = observations with
        {
            Frames = observations.Frames.Select(o => new Observation(o.Frame, o.HeldOut)
            {
                Excluded=o.Excluded,ImageMatchesCamera = o.ImageMatchesCamera, Detected = o.Detected, Status = o.Status
            }).ToList()
        };
        var cameraFit = experiment == AccuracyTrial.FixedK3
            ? Calibration.EstimateCamera(data.Board, trial, DistortionFit.FixedK3) : null;
        var camera = cameraFit?.Camera ?? baseline.Camera;
        Calibration.Observe(data.Board,trial,camera,token);
        int variant=experiment switch { AccuracyTrial.Tsai=>1, AccuracyTrial.Andreff=>2, AccuracyTrial.Daniilidis=>3,_=>0 };
        var fit=Calibration.Fit(baseline.Setup,trial,experiment==AccuracyTrial.Horaud,variant);
        if(experiment==AccuracyTrial.Robust)
        {
            var valid=trial.Training.Where(o=>o.CameraFromBoard!=null).ToArray();
            var q=valid.SelectMany(o=>Calibration.RobotFactor(baseline.Setup,o.Frame.Robot)).ToArray();
            var xy=valid.SelectMany(o=>o.Detected!).ToArray();
            var xyz=data.Board.Points;
            double[] poses=[..fit.Extrinsic,..fit.BoardMount];
            double damping=.001;
            for(int i=0;i<20;i++)
            {
                token.ThrowIfCancellationRequested();
                int code=Native.he_refine_step(q,xyz,xy,valid.Length,data.Board.Count,camera.K,camera.D,poses,ref damping);
                if(code<0)throw new System.IO.InvalidDataException("联合试算失败，请复核有效训练点。");
                if(code==0)break;
            }
            fit=new(poses[..16],poses[16..]);
            Geometry.CheckPose(fit.Extrinsic);
            Geometry.CheckPose(fit.BoardMount);
        }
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
        int TrainingCount(Run r) => r.Frames.Count(f => !f.HeldOut && !f.Excluded && f.CameraFromBoard != null);
        return new(Metrics(original), Metrics(alternative), ids.Length, original.Count, alternative.Count,
            TrainingCount(baseline), TrainingCount(run), cameraFit?.Rms, run.Reference is {} v ? new ReferenceError(v.Mm,v.Deg) : null);
    }
}
