using System.Globalization;
using System.IO;
using System.Text.RegularExpressions;
using System.Text.Json;
using System.Windows.Media;
using System.Windows.Media.Imaging;

namespace HandEyes;

internal enum Setup { EyeInHand, EyeToHand }
internal enum PoseFormat { Matrix, Euler, RotationVector }
internal record CharucoSpec(double MarkerMm, int Dictionary);

internal record Board(int Columns, int Rows, double SpacingMm, bool Circles, bool UnitSquares = false,
    CharucoSpec? Charuco = null)
{
    internal static readonly Board Kuka = new(28,17,20,false);
    internal static readonly Board RosIndustrial = new(4,6,36.195,false,Charuco:new(18.256,10));
    public int Count => Columns * Rows;
    public string Description => Charuco != null
        ? $"ChArUco · {Columns} × {Rows} 个内角点，格长 {SpacingMm:G} mm · 标记边长 {Charuco.MarkerMm:G} mm"
        : Circles
            ? $"非对称圆点板 · 每排 {Columns} 个圆心 × {Rows} 排 = {Count} 点，同排中心距 {SpacingMm:G} mm"
            : $"棋盘格 · {Columns} × {Rows} 个内角点（{Columns+1} × {Rows+1} 个方格），" +
              (UnitSquares ? "以一个方格为长度单位" : $"格长 {SpacingMm:G} mm");
    public double[] Points => Enumerable.Range(0, Count).SelectMany(i =>
    {
        int x = i % Columns, y = i / Columns;
        return Circles
            ? new[] { y*SpacingMm/2, (x + (y%2)/2.0)*SpacingMm, 0 }
            : new[] { x*SpacingMm, y*SpacingMm, 0 };
    }).ToArray();
}
internal record Camera(int Width, int Height, double[] K, double[] D, string? DistortionModel = null);
internal record PoseInput(string File, string Record, string Convention, string Sync = "时间未核验");
internal record Frame(string Id, string Image, double[]? BaseFromEnd, string? Marks = null,
    PoseInput? Input = null, bool CameraHoldout = false)
{
    public double[] Robot => BaseFromEnd ?? throw new InvalidOperationException("这张图没有机器人位姿。");
}
internal record Dataset(string Name, string Source, Board Board, Camera? Camera,
    List<Frame> Frames, List<string> Issues, double[]? Reference = null, List<Frame>? Independent = null,
    string? CameraFile = null, bool ImagesOnly = false, RobotFrames? ToolFrames = null, CaptureProfile? Capture = null)
{
    public string EndName => ToolFrames?.EndName ?? "末端";
}
internal record ImportOptions(Board Board, PoseFormat Format, bool Metres, bool Degrees, bool Invert,
    string Order, bool IntrinsicEuler, string? CameraPath, bool ImagesOnly = false, RobotFrames? ToolFrames = null,
    string? ValidationFolder = null, CaptureProfile? Capture = null);

internal enum RecordedEnd { Unspecified, Flange, Tcp }

// FlangeFromTool 把 TCP 坐标变换到法兰。控制器记录 TCP 且偏置已知时，先统一到法兰再求解。
internal record RobotFrames(RecordedEnd Recorded, double[]? FlangeFromTool)
{
    public string EndName => Recorded == RecordedEnd.Flange || FlangeFromTool != null ? "法兰" :
        Recorded == RecordedEnd.Tcp ? "TCP" : "末端";
    public string EndKey => EndName switch { "法兰" => "flange", "TCP" => "tool", _ => "end_effector" };
    public double[] Normalize(double[] baseFromRecorded) => Recorded == RecordedEnd.Tcp && FlangeFromTool != null
        ? Geometry.Multiply(baseFromRecorded,Geometry.Inverse(FlangeFromTool)) : baseFromRecorded;
    public double[]? ToolFromMounted(double[] endFromMounted) => FlangeFromTool == null
        ? Recorded == RecordedEnd.Tcp ? endFromMounted : null :
        Geometry.Multiply(Geometry.Inverse(FlangeFromTool),endFromMounted);
}

internal static partial class Datasets
{
    public static Dataset Sample(Setup setup)
    {
        string name = setup == Setup.EyeInHand ? "KUKA-1" : "ROS-Industrial-ChArUco";
        var board = setup == Setup.EyeInHand ? Board.Kuka : Board.RosIndustrial;
        for (var dir = new DirectoryInfo(AppContext.BaseDirectory); dir != null; dir = dir.Parent)
        {
            string folder = Path.Combine(dir.FullName,"data","import-examples",name);
            if (!Directory.Exists(folder)) continue;
            var sample = Import(Path.Combine(folder,"images"),Path.Combine(folder,"poses.csv"),
                new(board,PoseFormat.Matrix,Metres:true,Degrees:false,Invert:false,
                    Order:"XYZ",IntrinsicEuler:false,CameraPath:null));
            return setup == Setup.EyeInHand ? sample with
            {
                Name = "RWHE-Calib · KUKA KR16L6-2 / Basler · 眼在手上",
                Source = "https://github.com/ihtishamaliktk/RWHE-Calib/tree/610a412fdfe32850cc619359f121a2b063563a3e/Datasets/kuka_1"
            } : sample with
            {
                Name = "ROS-Industrial · AVT Mako / ChArUco · 眼在手外",
                Source = "https://github.com/ros-industrial/industrial_calibration/tree/c275104eef312ec5a5e07d4e228d6e9e1038f1e4/examples/data/test_set_charuco"
            };
        }
        throw new DirectoryNotFoundException($"未找到样例 data/import-examples/{name}。请在工作区或交付目录内运行。");
    }

    public static Dataset Import(string folder, string csvPath, ImportOptions options)
    {
        if (options.ImagesOnly) return ImportImages(folder,options);
        if (options.ToolFrames?.FlangeFromTool is {} offset)
        {
            Geometry.CheckPose(offset);
            if (options.ToolFrames.Recorded == RecordedEnd.Unspecified)
                throw new InvalidDataException("设置工具偏置时请选择 CSV 记录的是法兰还是 TCP。");
        }
        var poses = new Dictionary<string, (double[] Matrix, PoseInput Input)>(StringComparer.OrdinalIgnoreCase);
        var duplicates = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
        var issues = new List<string>();
        var lines = File.ReadAllLines(csvPath);
        if (lines.Length < 2 || !lines[0].StartsWith("id,", StringComparison.OrdinalIgnoreCase))
            throw new InvalidDataException("位姿 CSV 须以 id, 开头。请参考导入模板。");
        options.Capture?.Validate();
        int poseColumns = options.Format == PoseFormat.Matrix ? 17 : 7;
        var syncColumns = CapturePairing.Columns(lines[0], poseColumns);
        for (int i = 1; i < lines.Length; i++)
        {
            if (string.IsNullOrWhiteSpace(lines[i])) continue;
            var fields = lines[i].Split(',', StringSplitOptions.TrimEntries);
            var id = fields[0];
            if (id.Length == 0) { issues.Add($"CSV 第 {i+1} 行缺少帧 ID。"); continue; }
            if (!duplicates.Add(id))
            {
                poses.Remove(id);
                issues.Add($"{id}：位姿 ID 重复，已排除。");
                continue;
            }
            try
            {
                if (fields.Length != poseColumns + syncColumns.Length)
                    throw new InvalidDataException("该行位姿或同步字段数量与表头不一致。");
                var sync = CapturePairing.Check(syncColumns, fields, options.Capture?.MaxSkewMs ?? 20);
                var values = fields.Skip(1).Take(poseColumns-1).Select(Parse).ToArray();
                var matrix = options.Format == PoseFormat.Matrix
                    ? ReadMatrix(values, options.Metres, options.Invert)
                    : ReadSix(values, options);
                var length = options.Metres ? "米" : "毫米";
                var angle = options.Degrees ? "度" : "弧度";
                var recorded = options.ToolFrames?.Recorded switch
                {
                    RecordedEnd.Flange => "法兰", RecordedEnd.Tcp => "TCP", _ => "末端"
                };
                var direction = options.Invert ? $"基座 → {recorded}，已取逆" : $"{recorded} → 基座";
                var representation = options.Format switch
                {
                    PoseFormat.Euler => $"欧拉角 {options.Order} {(options.IntrinsicEuler ? "内旋" : "外旋")}（{angle}）",
                    PoseFormat.RotationVector => $"旋转向量（{angle}）",
                    _ => "行优先 4×4 矩阵"
                };
                poses.Add(id, (options.ToolFrames?.Normalize(matrix) ?? matrix,
                    new(csvPath, lines[i], $"第 {i+1} 行 · {representation} · 平移{length} · {direction}", sync)));
            }
            catch (Exception e) when (e is InvalidDataException or FormatException or OverflowException)
            {
                issues.Add($"{id}：{e.Message}");
            }
        }
        var images = Directory.EnumerateFiles(folder).Where(IsImage);
        return new(Path.GetFileName(Path.TrimEndingDirectorySeparator(folder)), "用户导入",
            options.Board, options.CameraPath is null ? null : ReadCamera(options.CameraPath),
            Pair(images, p => Path.GetFileNameWithoutExtension(p), poses, issues), issues, CameraFile: options.CameraPath,
            ToolFrames: options.ToolFrames, Capture: options.Capture);
    }

    private static Dataset ImportImages(string folder, ImportOptions options)
    {
        options.Capture?.Validate();
        static List<Frame> ReadGroup(string path, bool heldOut)
        {
            var group = Directory.EnumerateFiles(path).Where(IsImage).Order(StringComparer.OrdinalIgnoreCase)
                .Select(p => new Frame(Path.GetFileNameWithoutExtension(p),p,null,CameraHoldout:heldOut)).ToList();
            if (group.Count == 0) throw new InvalidDataException($"目录中没有支持的图像：{path}");
            return group;
        }
        var frames = ReadGroup(folder,false);
        if (options.ValidationFolder is {} validation) frames.AddRange(ReadGroup(validation,true));
        if (frames.DistinctBy(f => f.Id,StringComparer.OrdinalIgnoreCase).Count() != frames.Count)
            throw new InvalidDataException("标定图与留出图须使用不同照片，每张图像的文件主名须唯一。");
        return new(Path.GetFileName(Path.TrimEndingDirectorySeparator(folder)),"用户导入",options.Board,
            options.CameraPath is {} path ? ReadCamera(path) : null,frames,[],CameraFile:options.CameraPath,
            ImagesOnly:true,Capture:options.Capture);
    }

    private static List<Frame> Pair(IEnumerable<string> images, Func<string, string> imageId,
        Dictionary<string, (double[] Matrix, PoseInput Input)> poses, List<string> issues)
    {
        var paired = new List<Frame>();
        foreach (var group in images.GroupBy(imageId, StringComparer.OrdinalIgnoreCase))
        {
            var id = group.Key;
            bool hasPose = poses.Remove(id, out var pose);
            if (group.Count() != 1) issues.Add($"{id}：图片 ID 重复，已排除。");
            else if (!hasPose) issues.Add($"{id}：缺少有效机器人位姿。");
            else paired.Add(new(id, group.Single(), pose.Matrix, Input: pose.Input));
        }
        foreach (var id in poses.Keys) issues.Add($"{id}：缺少图片。");
        return paired.OrderBy(f => int.TryParse(f.Id, out var n) ? n : int.MaxValue)
            .ThenBy(f => f.Id, StringComparer.OrdinalIgnoreCase).ToList();
    }

    public static Camera ReadCamera(string path)
    {
        var body = File.ReadAllText(path);
        if (Path.GetExtension(path).Equals(".json", StringComparison.OrdinalIgnoreCase))
        {
            var camera = JsonSerializer.Deserialize<Camera>(body, WorkcellFiles.Json)
                ?? throw new InvalidDataException("相机参数 JSON 为空。");
            using var json = JsonDocument.Parse(body);
            foreach (var property in json.RootElement.EnumerateObject())
                if (property.Name.Equals("distortion_model", StringComparison.OrdinalIgnoreCase) ||
                    property.Name.Equals("model", StringComparison.OrdinalIgnoreCase))
                    ValidateDistortionModel(property.Value.GetString(), camera.D?.Length ?? -1);
            return ValidateCamera(camera);
        }
        string model = Regex.Match(body, @"(?mi)^\s*distortion_model:[ \t]*([^\r\n#]+)").Groups[1].Value.Trim().Trim('"','\'');
        if (body.Contains("camera_matrix:"))
        {
            double[] Block(string name) => Numbers(Regex.Match(body, name + @":\s*\r?\n\s*rows:.*?data:\s*\[([^\]]+)\]",
                RegexOptions.Singleline).Groups[1].Value).ToArray();
            return ValidateCamera(new((int)Scalar(body, "image_width"), (int)Scalar(body, "image_height"),
                Block("camera_matrix"), Block("distortion_coefficients"), model));
        }
        return ValidateCamera(new((int)Scalar(body, "img_width"), (int)Scalar(body, "img_height"),
            [Scalar(body,"fx"),0,Scalar(body,"cx"),0,Scalar(body,"fy"),Scalar(body,"cy"),0,0,1],
            new[] {"dist_k0","dist_k1","dist_px","dist_py","dist_k2","dist_k3","dist_k4","dist_k5"}
                .Select(key => Scalar(body,key)).ToArray(), model));
    }

    // 文件和标定求解都应输出同一针孔模型，进入原生投影前统一补齐八个畸变系数。
    internal static Camera ValidateCamera(Camera c)
    {
        ValidateDistortionModel(c.DistortionModel, c.D?.Length ?? -1);
        if (c.Width < 1 || c.Height < 1 || c.K is not { Length: 9 } ||
            c.D is null || c.D.Length is not (0 or 4 or 5 or 8) ||
            c.K.Concat(c.D).Any(v => !double.IsFinite(v)) || c.K[0] <= 0 || c.K[4] <= 0 ||
            c.K[1] != 0 || c.K[3] != 0 || c.K[6] != 0 || c.K[7] != 0 || c.K[8] != 1)
            throw new InvalidDataException("相机内参须为 OpenCV 针孔模型，且包含图像尺寸。");
        return c with { D = c.D.Concat(new double[8-c.D.Length]).ToArray(), DistortionModel = "opencv_pinhole" };
    }

    private static void ValidateDistortionModel(string? model, int terms)
    {
        var name = model?.Trim().ToLowerInvariant();
        if (name is null or "" or "opencv_pinhole" or "pinhole" ||
            (name == "plumb_bob" && terms is 4 or 5) ||
            (name == "rational_polynomial" && terms == 8)) return;
        throw new InvalidDataException($"畸变模型或系数数量不兼容（{model}，{terms} 项）。请提供对应图像的 OpenCV 针孔 K、D。");
    }

    private static double Scalar(string body, string key)
    {
        var match = Regex.Match(body, "^" + key + @":\s*([^\s#]+)", RegexOptions.Multiline);
        return match.Success ? Parse(match.Groups[1].Value) :
            throw new InvalidDataException($"相机参数缺少 {key}。");
    }

    internal static IEnumerable<double> Numbers(string text) =>
        text.Split([',', ' ', '\t', ';'], StringSplitOptions.RemoveEmptyEntries).Select(Parse);

    private static double Parse(string value) => double.Parse(value, NumberStyles.Float, CultureInfo.InvariantCulture);

    private static double[] ReadMatrix(double[] values, bool metres, bool invert)
    {
        Geometry.CheckPose(values);
        if (metres) for (int i = 3; i < 12; i += 4) values[i] *= 1000;
        Geometry.CheckPose(values);
        return invert ? Geometry.Inverse(values) : values;
    }

    private static double[] ReadSix(double[] v, ImportOptions options)
    {
        if (v.Length != 6 || v.Any(x => !double.IsFinite(x)))
            throw new InvalidDataException("六参数位姿要求 6 个有限数值。");
        double angleScale = options.Degrees ? Math.PI/180 : 1;
        var r = Geometry.Identity();
        if (options.Format == PoseFormat.RotationVector)
        {
            double norm = Math.Sqrt(v[3]*v[3] + v[4]*v[4] + v[5]*v[5]);
            if (norm > 0) r = Geometry.AxisAngle(v[3]/norm, v[4]/norm, v[5]/norm, norm*angleScale);
        }
        else
        {
            foreach (char axis in options.Order)
            {
                var step = Geometry.AxisAngle(axis=='X'?1:0, axis=='Y'?1:0, axis=='Z'?1:0,
                    v[3+axis-'X'] * angleScale);
                r = options.IntrinsicEuler ? Geometry.Multiply(r, step) : Geometry.Multiply(step, r);
            }
        }
        for (int i = 0; i < 3; i++) r[4*i+3] = v[i] * (options.Metres ? 1000 : 1);
        Geometry.CheckPose(r);
        return options.Invert ? Geometry.Inverse(r) : r;
    }

    private static bool IsImage(string path) =>
        Path.GetExtension(path).ToLowerInvariant() is ".jpg" or ".jpeg" or ".png" or ".bmp" or ".tif" or ".tiff";

    public static (int Width,int Height) ImageSize(string path)
    {
        using var file=File.OpenRead(path);
        var frame=BitmapFrame.Create(file, BitmapCreateOptions.DelayCreation, BitmapCacheOption.None);
        return (frame.PixelWidth,frame.PixelHeight);
    }

    public static BitmapSource Image(string path)
    {
        using var file = File.OpenRead(path);
        var bitmap = BitmapFrame.Create(file, BitmapCreateOptions.PreservePixelFormat, BitmapCacheOption.OnLoad);
        bitmap.Freeze();
        return bitmap;
    }

    public static void CopyGray(BitmapSource image, byte[] pixels)
    {
        var gray = new FormatConvertedBitmap(image, PixelFormats.Gray8, null, 0);
        gray.CopyPixels(pixels, image.PixelWidth, 0);
    }
}

