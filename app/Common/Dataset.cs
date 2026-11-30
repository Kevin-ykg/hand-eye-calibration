using System.Globalization;
using System.IO;
using System.Text.RegularExpressions;
using System.Windows.Media;
using System.Windows.Media.Imaging;

namespace HandEyes;

internal enum Setup { EyeInHand, EyeToHand }
internal enum PoseFormat { Matrix, Euler, RotationVector }
internal record Board(int Columns, int Rows, double SpacingMm, bool Circles)
{
    public int Count => Columns * Rows;
    public string Description => Circles
        ? $"非对称圆点板 · 每排 {Columns} 个圆心 × {Rows} 排 = {Count} 点，同排中心距 {SpacingMm:G} mm"
        : $"棋盘格 · {Columns} × {Rows} 个内角点（{Columns+1} × {Rows+1} 个方格），格长 {SpacingMm:G} mm";
    public double[] Points => Enumerable.Range(0, Count).SelectMany(i =>
    {
        int x = i % Columns, y = i / Columns;
        return Circles
            ? new[] { y*SpacingMm/2, (x + (y%2)/2.0)*SpacingMm, 0 }
            : new[] { x*SpacingMm, y*SpacingMm, 0 };
    }).ToArray();
}
internal record Camera(int Width, int Height, double[] K, double[] D);
internal record PoseInput(string File, string Record, string Convention);
internal record Frame(string Id, string Image, double[] Robot, string? Marks = null, PoseInput? Input = null);
internal record Dataset(string Name, string Source, Board Board, Camera? Camera,
    List<Frame> Frames, List<string> Issues, double[]? Reference = null, List<Frame>? Independent = null,
    string? CameraFile = null);
internal record ImportOptions(Board Board, PoseFormat Format, bool Metres, bool Degrees, bool Invert,
    string Order, bool IntrinsicEuler, string? CameraPath);

internal static partial class Datasets
{
    public static string SampleRoot()
    {
        for (var dir = new DirectoryInfo(AppContext.BaseDirectory); dir != null; dir = dir.Parent)
            if (Directory.Exists(Path.Combine(dir.FullName, "data", "koide")))
                return Path.Combine(dir.FullName, "data");
        throw new DirectoryNotFoundException("未找到离线样例目录 data。请在工作区或交付目录内运行。");
    }

    public static Dataset Sample(Setup setup)
    {
        string root = SampleRoot();
        var issues = new List<string>();
        if (setup == Setup.EyeInHand)
        {
            var folder = Path.Combine(root, "koide", "st_handeye_eval");
            var frames = PairFolders(Path.Combine(folder, "calib_test"), Path.Combine(folder, "calib_test"), true, issues);
            var validation = Path.Combine(folder, "spirit_reconst");
            var independent = PairFolders(validation, validation, true, issues)
                .Select(f => f with { Marks = Path.Combine(validation, f.Id + "_points.csv") }).ToList();
            return new("Koide–Menegatti 2019 · UR5 / Flea3", "https://researchdata.cab.unipd.it/122/",
                new(4, 11, 32, true), ReadCamera(Path.Combine(folder, "camera_info.yaml")), frames, issues,
                Independent: independent, CameraFile: Path.Combine(folder, "camera_info.yaml"));
        }
        var metric = Path.Combine(root, "metric");
        var camera = Path.Combine(metric, "camera1");
        var observations = PairFolders(Path.Combine(camera, "image"), Path.Combine(camera, "pose"), false, issues);
        string refPath = Directory.EnumerateFiles(Path.Combine(metric, "GT"), "*.csv")
            .FirstOrDefault(p => Regex.IsMatch(Path.GetFileNameWithoutExtension(p), @"(?:camera|cam)[ _-]*0?1$", RegexOptions.IgnoreCase))
            ?? throw new InvalidDataException("METRIC 缺少 Camera 1 对应的参考外参。");
        var rawReference = File.ReadAllLines(refPath).SelectMany(Numbers).ToArray();
        // 作者提供的参考矩阵略偏离 SO(3)。校验偏差上限后将旋转归一化，平移仍使用作者原值。
        Geometry.CheckPose(rawReference, 1e-3);
        for (int i = 3; i < 12; i += 4) rawReference[i] *= 1000;
        var reference = Geometry.Average([rawReference]);
        return new("METRIC v1.1 · Kinect V2 / 小工作站 / Camera 1", "https://zenodo.org/records/7976757",
            new(4, 3, 50, false), ReadCamera(Path.Combine(camera, "intrinsic_pars_file.yaml")),
            observations, issues, reference, CameraFile: Path.Combine(camera, "intrinsic_pars_file.yaml"));
    }

    public static Dataset Import(string folder, string csvPath, ImportOptions options)
    {
        var poses = new Dictionary<string, (double[] Matrix, PoseInput Input)>(StringComparer.OrdinalIgnoreCase);
        var duplicates = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
        var issues = new List<string>();
        var lines = File.ReadAllLines(csvPath);
        if (lines.Length < 2 || !lines[0].StartsWith("id,", StringComparison.OrdinalIgnoreCase))
            throw new InvalidDataException("位姿 CSV 须以 id, 开头。请参考导入模板。");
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
                var values = fields.Skip(1).Select(Parse).ToArray();
                var matrix = options.Format == PoseFormat.Matrix
                    ? ReadMatrix(values, options.Metres, options.Invert)
                    : ReadSix(values, options);
                var length = options.Metres ? "米" : "毫米";
                var angle = options.Degrees ? "度" : "弧度";
                var direction = options.Invert ? "基座 → 末端，已取逆" : "末端 → 基座";
                var representation = options.Format switch
                {
                    PoseFormat.Euler => $"欧拉角 {options.Order} {(options.IntrinsicEuler ? "内旋" : "外旋")}（{angle}）",
                    PoseFormat.RotationVector => $"旋转向量（{angle}）",
                    _ => "行优先 4×4 矩阵"
                };
                poses.Add(id, (matrix, new(csvPath, lines[i], $"第 {i+1} 行 · {representation} · 平移{length} · {direction}")));
            }
            catch (Exception e) when (e is InvalidDataException or FormatException or OverflowException)
            {
                issues.Add($"{id}：{e.Message}");
            }
        }
        var images = Directory.EnumerateFiles(folder).Where(IsImage);
        return new(Path.GetFileName(Path.TrimEndingDirectorySeparator(folder)), "用户导入",
            options.Board, options.CameraPath is null ? null : ReadCamera(options.CameraPath),
            Pair(images, p => Path.GetFileNameWithoutExtension(p), poses, issues), issues, CameraFile: options.CameraPath);
    }

    private static List<Frame> PairFolders(string imageFolder, string poseFolder, bool koide, List<string> issues)
    {
        var poses = new Dictionary<string, (double[] Matrix, PoseInput Input)>(StringComparer.OrdinalIgnoreCase);
        var duplicateIds = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
        foreach (var path in Directory.EnumerateFiles(poseFolder, koide ? "*_pose.csv" : "*.csv"))
        {
            var id = Path.GetFileNameWithoutExtension(path);
            if (koide) id = id[..^5];
            if (!duplicateIds.Add(id))
            {
                poses.Remove(id);
                issues.Add($"{id}：位姿 ID 重复，已排除。");
                continue;
            }
            try
            {
                var lines = File.ReadAllLines(path);
                poses[id] = (ReadMatrix(lines.SelectMany(Numbers).ToArray(), true, false),
                    new(path, string.Join(Environment.NewLine, lines), "原始 4×4 矩阵 · 末端 → 基座 · 平移单位米"));
            }
            catch (Exception e) when (e is InvalidDataException or FormatException)
            { issues.Add($"{id}：{e.Message}"); }
        }
        var images = Directory.EnumerateFiles(imageFolder).Where(p => koide
            ? p.EndsWith("_image.jpg", StringComparison.OrdinalIgnoreCase) : IsImage(p));
        return Pair(images, p => koide ? Path.GetFileNameWithoutExtension(p)[..^6] : Path.GetFileNameWithoutExtension(p),
            poses, issues);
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
            var camera = System.Text.Json.JsonSerializer.Deserialize<Camera>(body,
                new System.Text.Json.JsonSerializerOptions { PropertyNameCaseInsensitive = true })
                ?? throw new InvalidDataException("相机参数 JSON 为空。");
            return ValidateCamera(camera);
        }
        if (body.Contains("camera_matrix:"))
        {
            double[] Block(string name) => Numbers(Regex.Match(body, name + @":\s*\r?\n\s*rows:.*?data:\s*\[([^\]]+)\]",
                RegexOptions.Singleline).Groups[1].Value).ToArray();
            return ValidateCamera(new((int)Scalar(body, "image_width"), (int)Scalar(body, "image_height"),
                Block("camera_matrix"), Block("distortion_coefficients")));
        }
        return ValidateCamera(new((int)Scalar(body, "img_width"), (int)Scalar(body, "img_height"),
            [Scalar(body,"fx"),0,Scalar(body,"cx"),0,Scalar(body,"fy"),Scalar(body,"cy"),0,0,1],
            new[] {"dist_k0","dist_k1","dist_px","dist_py","dist_k2","dist_k3","dist_k4","dist_k5"}
                .Select(key => Scalar(body,key)).ToArray()));
    }

    private static Camera ValidateCamera(Camera c)
    {
        if (c.Width < 1 || c.Height < 1 || c.K is not { Length: 9 } ||
            c.D is null || c.D.Length is not (0 or 4 or 5 or 8) ||
            c.K.Concat(c.D).Any(v => !double.IsFinite(v)) || c.K[0] <= 0 || c.K[4] <= 0 ||
            c.K[1] != 0 || c.K[3] != 0 || c.K[6] != 0 || c.K[7] != 0 || c.K[8] != 1)
            throw new InvalidDataException("相机内参须为 OpenCV 针孔模型，且包含图像尺寸。");
        return c with { D = c.D.Concat(new double[8-c.D.Length]).ToArray() };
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
        return options.Invert ? Geometry.Inverse(r) : r;
    }

    private static bool IsImage(string path) =>
        Path.GetExtension(path).ToLowerInvariant() is ".jpg" or ".jpeg" or ".png" or ".bmp" or ".tif" or ".tiff";

    public static BitmapSource Image(string path)
    {
        using var file = File.OpenRead(path);
        var bitmap = BitmapFrame.Create(file, BitmapCreateOptions.PreservePixelFormat, BitmapCacheOption.OnLoad);
        bitmap.Freeze();
        return bitmap;
    }

    public static byte[] Gray(BitmapSource image)
    {
        var gray = new FormatConvertedBitmap(image, PixelFormats.Gray8, null, 0);
        var pixels = new byte[checked(image.PixelWidth * image.PixelHeight)];
        gray.CopyPixels(pixels, image.PixelWidth, 0);
        return pixels;
    }
}

