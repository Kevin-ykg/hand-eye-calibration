using System.Buffers;
using System.IO;

namespace HandEyes;

internal sealed class Observation(Frame frame, bool heldOut)
{
    public Frame Frame { get; } = frame;
    public bool HeldOut { get; } = heldOut;
    public bool Excluded { get; set; }
    public string Group => HeldOut ? "验证" : Excluded ? "停用" : "标定";
    public string Status { get; set; } = "待处理";
    public double[]? Detected { get; set; }
    public bool ImageMatchesCamera { get; set; }
    public ViewQuality? Quality { get; set; }
    public double[]? Reprojected { get; set; }
    public double[]? RotationVector { get; set; }
    public double[]? Predicted { get; set; }
    public double[]? CameraFromBoard { get; set; }
    public double[]? PredictedPose { get; set; }
    public double? Millimetres { get; set; }
    public double? Degrees { get; set; }
    public double? Pixels { get; set; }
    internal Observation Copy() => (Observation)MemberwiseClone();
}

internal record Detections(List<Observation> Frames, int Width, int Height, CameraImageQuality Quality)
{
    public Observation[] Training => Frames.Where(f => !f.HeldOut && !f.Excluded && f.Detected != null).ToArray();
}

internal record IntrinsicsFit(Camera Camera, double Rms, IReadOnlyDictionary<string, double> FrameRms);
internal record DistortionFit(int Radial, int Tangential)
{
    public static readonly DistortionFit FiveTerms = new(3,2), FixedK3 = new(2,2), RadialK1 = new(1,0);
    public string Label => $"径向 {Radial} 项 · 切向 {Tangential} 项";
}
internal record HandEyeFit(double[] Extrinsic, double[] BoardMount);

internal record Run(Dataset Dataset, Setup Setup, Camera Camera, double[] Extrinsic, double[] BoardMount,
    List<Observation> Frames, double? PlaneMm, double? PlanePx, (double Mm, double Deg)? Reference,
    string? IndependentIssue)
{
    public string Direction => Setup == Setup.EyeInHand ? $"相机 → {Dataset.EndName}" : "相机 → 机器人基座";
    public string MountDirection => Setup == Setup.EyeInHand ? "标定板 → 机器人基座" : $"标定板 → {Dataset.EndName}";
    public IEnumerable<Observation> Holdout => Frames.Where(f => f.HeldOut && f.Pixels.HasValue);
}

internal static class Calibration
{
    public static Detections Detect(Dataset data, IProgress<string>? progress = null, CancellationToken token = default)
    {
        if (data.Board.Columns < 3 || data.Board.Rows < 3 || data.Board.Columns > 40 ||
            data.Board.Rows > 40 || !double.IsFinite(data.Board.SpacingMm) || data.Board.SpacingMm <= 0)
            throw new InvalidDataException("请检查标定板点数和毫米间距。行列需介于 3 和 40。");
        if (!data.ImagesOnly && !data.Board.Circles && data.Board.Charuco == null &&
            (data.Board.Columns + data.Board.Rows) % 2 == 0)
            throw new InvalidDataException("棋盘的内角点行列须一奇一偶，程序以黑白格确定板的方向。");

        var observations = data.ImagesOnly
            ? data.Frames.Select(f => new Observation(f,f.CameraHoldout)).ToList()
            : Split(data.Frames);
        var camera = data.Camera;
        int width = camera?.Width ?? 0, height = camera?.Height ?? 0;
        var board = data.Board;
        var xyz = board.Points;
        if (camera == null)
        {
            foreach (var obs in observations.Where(o => !o.HeldOut))
            {
                token.ThrowIfCancellationRequested();
                try
                {
                    // 只读取尺寸，完整像素交给下方检测线程一次解码。
                    (width,height)=Datasets.ImageSize(obs.Frame.Image);
                    break;
                }
                catch (Exception e) when (e is IOException or NotSupportedException or FileFormatException) { }
            }
        }
        if (width > 0 && height > 0) data.Capture?.CheckDimensions(width,height);
        int completed = 0;
        Parallel.ForEach(observations, new ParallelOptions { MaxDegreeOfParallelism = Math.Min(board.Charuco==null ? 4 : 3, Environment.ProcessorCount),
            CancellationToken = token }, obs =>
        {
            byte[]? gray = null;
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
                // 原生入口同步，只读取宽×高字节。工作线程复用缓冲，避免每帧分配一块大对象。
                gray = ArrayPool<byte>.Shared.Rent(checked(width*height));
                Datasets.CopyGray(image,gray);
                int circles = board.Circles ? 1 : 0;
                int code = board.Charuco is {} tags
                    ? Native.he_detect_charuco(gray,width,height,board.Columns,board.Rows,board.SpacingMm,
                        tags.MarkerMm,tags.Dictionary,pixels)
                    : data.ImagesOnly
                        ? Native.he_detect_camera(gray,width,height,board.Columns,board.Rows,circles,pixels)
                        : Native.he_detect(gray,width,height,board.Columns,board.Rows,circles,pixels);
                obs.Status = code switch
                {
                    1 => "已检测",
                    -2 when board.Charuco != null => "ChArUco 标记无法唯一确定点序",
                    -2 => data.ImagesOnly ? "棋盘内部格校验失败" : "棋盘格或朝向校验失败",
                    -1 => "图像检测计算失败",
                    _ => "未找到完整标定板"
                };
                if (code == 1)
                {
                    obs.Detected = pixels;
                    var metrics = new double[4];
                    if (Native.he_view_quality(gray,width,height,xyz,pixels,board.Columns,
                        board.Rows,circles,metrics) == 1)
                        obs.Quality = new(metrics[0],metrics[1],metrics[2],metrics[3]);
                }
            }
            catch (Exception ex) when (ex is IOException or NotSupportedException or FileFormatException)
            {
                obs.Status = "无法解码图像";
            }
            finally
            {
                if (gray != null) ArrayPool<byte>.Shared.Return(gray);
                var count = Interlocked.Increment(ref completed);
                progress?.Report($"检测实拍图 {count} / {observations.Count}");
            }
        });

        return new(observations, width, height, CameraImageQuality.Check(observations,width,height));
    }

    public static IntrinsicsFit EstimateCamera(Board board, Detections detections, DistortionFit? model = null)
    {
        model ??= DistortionFit.FiveTerms;
        var training = detections.Training;
        // 每张平面图提供两个独立的内参约束。要求至少三张有效图，再由求解器处理数值失败。
        if (training.Length < 3)
            throw new InvalidDataException($"标定组只检测到 {training.Length} 张有效图像，估计内参至少需要 3 张。");
        var k = new double[9];
        var d = new double[8];
        var frameRms = new double[training.Length];
        // 图像点按「帧、点、u/v」连续排列，frameRms 的索引与 training 对应。
        var xy = training.SelectMany(o => o.Detected!).ToArray();
        int code = Native.he_intrinsics_model(board.Points, xy, board.Count, training.Length,
            detections.Width, detections.Height,model.Radial,model.Tangential,k,d,out double rms,frameRms);
        if (code != 1 || !double.IsFinite(rms) || frameRms.Any(error => !double.IsFinite(error)))
            throw new InvalidDataException("相机内参求解失败。请检查板尺寸和拍摄角度。");
        var camera = Datasets.ValidateCamera(new(detections.Width, detections.Height, k, d));
        return new(camera, rms,
            training.Select((o, i) => (o.Frame.Id, Error: frameRms[i])).ToDictionary(f => f.Id, f => f.Error));
    }

    public static void Observe(Board board, Detections detections, Camera camera, CancellationToken token = default)
    {
        var xyz = board.Points;
        foreach (var obs in detections.Frames.Where(o => o.Detected != null))
        {
            token.ThrowIfCancellationRequested();
            if (FitBoardPose(xyz, obs.Detected!, camera) is {} fit)
            {
                (obs.CameraFromBoard, obs.RotationVector, obs.Reprojected) = fit;
                obs.Status = "已求板位姿";
            }
            else obs.Status = "PnP 求解失败或标定板位于相机后方";
        }
    }

    // 每帧只拟合板位姿。留出图可以复用此入口复核像素误差，输入 K、D 不参与优化，也不修改观测。
    internal static (double[] Pose, double[] Rotation, double[]? Pixels)? FitBoardPose(
        double[] xyz, double[] detected, Camera camera)
    {
        int count = xyz.Length/3;
        var pose = new double[16];
        var rotation = new double[3];
        if (Native.he_pnp_details(xyz,detected,count,camera.K,camera.D,pose,rotation) != 1) return null;
        var pixels = new double[2*count];
        bool projected = Native.he_project(xyz,count,pose,camera.K,camera.D,pixels) == 1 && pixels.All(double.IsFinite);
        return (pose,rotation,projected ? pixels : null);
    }

    public static HandEyeFit Fit(Setup setup, Detections detections, bool useHoraud = false,int variant=0)
    {
        var train = detections.Training.Where(o => o.CameraFromBoard != null).ToList();
        if (train.Count < 5) throw new InvalidDataException("有效标定帧不足，无法求解手眼外参。");
        var x = Solve(setup, train.Select(o => o.Frame.Robot).ToArray(),
            train.Select(o => o.CameraFromBoard!).ToArray(), useHoraud,variant);
        var mount = Geometry.Average(train.Select(o => Geometry.Multiply(
            Geometry.Multiply(RobotFactor(setup, o.Frame.Robot), x), o.CameraFromBoard!)).ToArray());
        return new(x, mount);
    }

    public static Run Verify(Dataset data, Setup setup, Detections detections, Camera camera, HandEyeFit fit,
        CancellationToken token = default)
    {
        var (x, mount) = fit;
        var observations = detections.Frames;
        var xyz = data.Board.Points;
        foreach (var obs in observations.Where(f => f.ImageMatchesCamera))
        {
            token.ThrowIfCancellationRequested();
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
        bool useHoraud = false,int variant=0)
    {
        var x = new double[16];
        var g = robot.SelectMany(p => p).ToArray();
        var c = board.SelectMany(p => p).ToArray();
        int fixedCamera = setup == Setup.EyeToHand ? 1 : 0;
        int code = variant!=0 ? Native.he_compare_solver(g,c,robot.Count,fixedCamera,variant,x) : useHoraud ? Native.he_solve_horaud(g, c, robot.Count, fixedCamera, x)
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

