using System.IO;

namespace HandEyes;

internal sealed class Observation(Frame frame, bool heldOut)
{
    public Frame Frame { get; } = frame;
    public bool HeldOut { get; } = heldOut;
    public string Group => HeldOut ? "验证" : "标定";
    public string Status { get; set; } = "待处理";
    public double[]? Detected { get; set; }
    public bool ImageMatchesCamera { get; set; }
    public double[]? Reprojected { get; set; }
    public double[]? RotationVector { get; set; }
    public double[]? Predicted { get; set; }
    public double[]? CameraFromBoard { get; set; }
    public double[]? PredictedPose { get; set; }
    public double? Millimetres { get; set; }
    public double? Degrees { get; set; }
    public double? Pixels { get; set; }
}

internal record Detections(List<Observation> Frames, int Width, int Height)
{
    public Observation[] Training => Frames.Where(f => !f.HeldOut && f.Detected != null).ToArray();
}

internal record IntrinsicsFit(Camera Camera, double Rms, IReadOnlyDictionary<string, double> FrameRms);
internal enum DistortionFit { FiveTerms, FixedK3, RadialK1 }
internal record HandEyeFit(double[] Extrinsic, double[] BoardMount);

internal record Run(Dataset Dataset, Setup Setup, Camera Camera, double[] Extrinsic, double[] BoardMount,
    List<Observation> Frames, double? PlaneMm, double? PlanePx, (double Mm, double Deg)? Reference,
    string? IndependentIssue)
{
    public string Direction => Setup == Setup.EyeInHand ? "相机 → 机器人末端" : "相机 → 机器人基座";
    public string MountDirection => Setup == Setup.EyeInHand ? "标定板 → 机器人基座" : "标定板 → 机器人末端";
    public IEnumerable<Observation> Holdout => Frames.Where(f => f.HeldOut && f.Pixels.HasValue);
}

internal static class Calibration
{
    public static Detections Detect(Dataset data, IProgress<string>? progress = null)
    {
        if (data.Board.Columns < 3 || data.Board.Rows < 3 || data.Board.Columns > 40 ||
            data.Board.Rows > 40 || !double.IsFinite(data.Board.SpacingMm) || data.Board.SpacingMm <= 0)
            throw new InvalidDataException("请检查标定板点数和毫米间距。行列需介于 3 和 40。");
        if (!data.Board.Circles && (data.Board.Columns + data.Board.Rows) % 2 == 0)
            throw new InvalidDataException("棋盘的内角点行列须一奇一偶，程序以黑白格确定板的方向。");

        var observations = Split(data.Frames);
        var camera = data.Camera;
        int width = camera?.Width ?? 0, height = camera?.Height ?? 0;
        var board = data.Board;
        if (camera == null)
        {
            foreach (var obs in observations.Where(o => !o.HeldOut))
            {
                try
                {
                    var first = Datasets.Image(obs.Frame.Image);
                    (width,height) = (first.PixelWidth,first.PixelHeight);
                    break;
                }
                catch (Exception e) when (e is IOException or NotSupportedException or FileFormatException) { }
            }
        }
        int completed = 0;
        Parallel.ForEach(observations, new ParallelOptions { MaxDegreeOfParallelism = Math.Min(4, Environment.ProcessorCount) }, obs =>
        {
            try
            {
                var image = Datasets.Image(obs.Frame.Image);
                if ((image.PixelWidth, image.PixelHeight) != (width, height))
                {
                    obs.Status = "图像分辨率与内参或同批图像不一致";
                    return;
                }
                var pixels = new double[2*board.Count];
                obs.ImageMatchesCamera = true;
                int code = Native.he_detect(Datasets.Gray(image), width, height, board.Columns, board.Rows,
                    board.Circles ? 1 : 0, pixels);
                obs.Status = code switch { 1 => "已检测", -2 => "棋盘格或朝向校验失败", -1 => "图像检测计算失败", _ => "未找到完整标定板" };
                if (code == 1) obs.Detected = pixels;
            }
            catch (Exception ex) when (ex is IOException or NotSupportedException or FileFormatException)
            {
                obs.Status = "无法解码图像";
            }
            finally
            {
                var count = Interlocked.Increment(ref completed);
                progress?.Report($"检测实拍图 {count} / {observations.Count}");
            }
        });

        return new(observations, width, height);
    }

    public static IntrinsicsFit EstimateCamera(Board board, Detections detections, DistortionFit model = DistortionFit.FiveTerms)
    {
        var training = detections.Training;
        if (training.Length < 5)
            throw new InvalidDataException($"标定组只检测到 {training.Length} 张有效图像，至少需要 5 张。");
        var k = new double[9];
        var d = new double[8];
        var frameRms = new double[training.Length];
        // 图像点按「帧、点、u/v」连续排列，frameRms 的索引与 training 对应。
        var xy = training.SelectMany(o => o.Detected!).ToArray();
        CameraFit fit = model switch
        {
            DistortionFit.FixedK3 => Native.he_intrinsics_fixed_k3,
            DistortionFit.RadialK1 => Native.he_intrinsics_radial_k1,
            _ => Native.he_intrinsics_details
        };
        int code = fit(board.Points, xy, board.Count, training.Length, detections.Width, detections.Height,
            k, d, out double rms, frameRms);
        if (code != 1) throw new InvalidDataException("相机内参求解失败。请检查板尺寸和拍摄角度。");
        return new(new(detections.Width, detections.Height, k, d), rms,
            training.Select((o, i) => (o.Frame.Id, Error: frameRms[i])).ToDictionary(f => f.Id, f => f.Error));
    }

    private delegate int CameraFit(double[] xyz, double[] xy, int count, int frames, int width, int height,
        double[] k, double[] d, out double rms, double[] frameRms);

    public static void Observe(Board board, Detections detections, Camera camera)
    {
        var xyz = board.Points;
        foreach (var obs in detections.Frames.Where(o => o.Detected != null))
        {
            var pose = new double[16];
            var rotation = new double[3];
            if (Native.he_pnp_details(xyz, obs.Detected!, board.Count, camera.K, camera.D, pose, rotation) == 1)
            {
                obs.CameraFromBoard = pose;
                obs.RotationVector = rotation;
                var imagePoints = new double[2*board.Count];
                if (Native.he_project(xyz, board.Count, pose, camera.K, camera.D, imagePoints) == 1 &&
                    imagePoints.All(double.IsFinite))
                    obs.Reprojected = imagePoints;
                obs.Status = "已求板位姿";
            }
            else obs.Status = "PnP 求解失败或标定板位于相机后方";
        }
    }

    public static HandEyeFit Fit(Setup setup, Detections detections, bool useHoraud = false)
    {
        var train = detections.Training.Where(o => o.CameraFromBoard != null).ToList();
        if (train.Count < 5) throw new InvalidDataException("有效标定帧不足，无法求解手眼外参。");
        var x = Solve(setup, train.Select(o => o.Frame.Robot).ToArray(),
            train.Select(o => o.CameraFromBoard!).ToArray(), useHoraud);
        var mount = Geometry.Average(train.Select(o => Geometry.Multiply(
            Geometry.Multiply(RobotFactor(setup, o.Frame.Robot), x), o.CameraFromBoard!)).ToArray());
        return new(x, mount);
    }

    public static Run Verify(Dataset data, Setup setup, Detections detections, Camera camera, HandEyeFit fit)
    {
        var (x, mount) = fit;
        var observations = detections.Frames;
        var xyz = data.Board.Points;
        foreach (var obs in observations.Where(f => f.ImageMatchesCamera))
        {
            // 解 Y = Qᵢ X Cᵢ 得到预测板位姿 Cᵢ。此处只读取机器人位姿；
            // 下方才用本帧检测和 PnP 做比较，留出图的视觉信息不会进入预测链。
            var predict = Geometry.Multiply(Geometry.Inverse(
                Geometry.Multiply(RobotFactor(setup, obs.Frame.Robot), x)), mount);
            var pixels = new double[data.Board.Count*2];
            if (Native.he_project(xyz, data.Board.Count, predict, camera.K, camera.D, pixels) != 1 ||
                pixels.Any(v => !double.IsFinite(v)))
            {
                if (obs.CameraFromBoard != null) obs.Status = "预测板位姿无有效投影";
                continue;
            }
            obs.Predicted = pixels;
            obs.PredictedPose = predict;
            if (obs.CameraFromBoard == null) continue;
            (obs.Millimetres, obs.Degrees) = Geometry.Difference(predict, obs.CameraFromBoard);
            obs.Pixels = PixelError(obs.Detected!, pixels);
            obs.Status = "完成";
        }
        if (!observations.Any(o => o.HeldOut && o.Pixels.HasValue))
            throw new InvalidDataException("留出帧均无法投影。请复核位姿方向和长度单位。");

        (double? planeMm, double? planePx) = (null, null);
        string? independentIssue = null;
        if (data.Independent is { Count: >= 3 } independent)
        {
            try { (planeMm, planePx) = CheckPlane(independent, x, camera); }
            catch (Exception e) when (e is IOException or InvalidDataException or FormatException)
            { independentIssue = e.Message; }
        }
        return new Run(data, setup, camera, x, mount, observations, planeMm, planePx,
            data.Reference is null ? null : Geometry.Difference(data.Reference, x), independentIssue);
    }

    // 手上固定 T_基座_板 = G × X × C。手外固定 T_末端_板 = G⁻¹ × X × C。
    internal static double[] RobotFactor(Setup setup, double[] g) =>
        setup == Setup.EyeInHand ? g : Geometry.Inverse(g);

    internal static double[] Solve(Setup setup, IReadOnlyList<double[]> robot, IReadOnlyList<double[]> board,
        bool useHoraud = false)
    {
        var x = new double[16];
        var g = robot.SelectMany(p => p).ToArray();
        var c = board.SelectMany(p => p).ToArray();
        int fixedCamera = setup == Setup.EyeToHand ? 1 : 0;
        int code = useHoraud ? Native.he_solve_horaud(g, c, robot.Count, fixedCamera, x)
            : Native.he_solve(g, c, robot.Count, fixedCamera, x);
        if (code == -2) throw new InvalidDataException("旋转激励不足。标定组须有至少两条不平行的旋转轴。");
        if (code != 1) throw new InvalidDataException("手眼求解失败。请核对坐标方向、配对和姿态分布。");
        Geometry.CheckPose(x);
        return x;
    }

    internal static List<Observation> Split(IReadOnlyList<Frame> frames)
    {
        // 近似相同的机器人位姿组成连通分量，整组留出，避免重复拍摄跨入两组。
        var groups = Enumerable.Range(0, frames.Count).ToArray();
        int Find(int i)
        {
            while (groups[i] != i) i = groups[i];
            return i;
        }
        for (int i = 0; i < frames.Count; i++)
            for (int j = 0; j < i; j++)
            {
                var (mm, deg) = Geometry.Difference(frames[i].Robot, frames[j].Robot);
                if (mm <= .5 && deg <= .15) groups[Find(i)] = Find(j);
            }
        var ids = groups.Select((_, i) => Find(i)).Distinct().ToArray();
        if (ids.Length < 6) throw new InvalidDataException("有效配对少于 6 组不同的机器人姿态。");
        var holdout = ids.Where((_, i) => i % 5 == 2).ToHashSet();
        return frames.Select((frame, i) => new Observation(frame, holdout.Contains(Find(i)))).ToList();
    }

    internal static double PixelError(double[] measured, double[] predicted)
    {
        double sum = 0;
        for (int i = 0; i < measured.Length; i++) sum += Math.Pow(measured[i]-predicted[i], 2);
        return Math.Sqrt(sum / (measured.Length/2));
    }

    private static (double, double) CheckPlane(List<Frame> frames, double[] x, Camera camera)
    {
        var points = frames.Select(frame => File.ReadAllLines(frame.Marks!).SelectMany(Datasets.Numbers).ToArray()).ToArray();
        if (points[0].Length < 6 || points[0].Length % 2 != 0 ||
            points.Any(p => p.Length != points[0].Length || p.Any(v => !double.IsFinite(v))))
            throw new InvalidDataException("独立四视图的人工标注数量不一致。");
        var poses = frames.SelectMany(f => Geometry.Inverse(Geometry.Multiply(f.Robot, x))).ToArray();
        int status = Native.he_plane(poses, points.SelectMany(p => p).ToArray(), frames.Count,
            points[0].Length/2, camera.K, out double plane, out double px);
        if (status != 1) throw new InvalidDataException("独立四视图三角化失败。");
        return (plane, px);
    }
}

