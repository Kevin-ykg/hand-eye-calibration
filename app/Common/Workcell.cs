using System.Globalization;
using System.IO;
using System.Security.Cryptography;
using System.Text.Json;
using System.Windows;
using System.Windows.Media.Media3D;

namespace HandEyes;

// 兼容现有手眼报告的字段。工位保存求解快照，后续重开不会引用被替换的报告。
internal record CalibrationArtifact(int Schema, string Dataset, string Source, Setup Mode, string LengthUnit,
    string Storage, string Transform, double[] Matrix, Camera Camera, double[]? FlangeFromTool,
    CaptureProfile? Capture, double SpacingMm, bool Demo = false)
{
    [System.Text.Json.Serialization.JsonIgnore]
    public string Version => Convert.ToHexString(SHA256.HashData(JsonSerializer.SerializeToUtf8Bytes(this, WorkcellFiles.Json)))[..16];
    [System.Text.Json.Serialization.JsonIgnore]
    public string EndFrame => Transform switch
    {
        "T_flange_camera" => "flange",
        "T_tool_camera" => "tool",
        _ => ""
    };

    internal static CalibrationArtifact FromRun(Run run)
    {
        var end = run.Dataset.ToolFrames?.EndKey ?? "end_effector";
        return new(1,run.Dataset.Name,run.Dataset.Source,run.Setup,"mm","row-major, column vectors",
            run.Setup == Setup.EyeInHand ? $"T_{end}_camera" : "T_base_camera",run.Extrinsic,run.Camera,
            run.Dataset.ToolFrames?.FlangeFromTool,run.Dataset.Capture,run.Dataset.Board.SpacingMm,
            run.Dataset.Source.StartsWith("https://", StringComparison.Ordinal));
    }

    internal CalibrationArtifact Validate(Setup mode)
    {
        if (Schema == 0 && Camera == null && Matrix == null)
            throw new InvalidDataException("请选择完成手眼标定后导出的 extrinsic.json。camera.json 只含相机内参。");
        if (Mode != mode)
            throw new InvalidDataException("标定文件的安装方式与当前程序不同。眼在手上用 EyeInHand，眼在手外用 EyeToHand。");
        if (Schema != 1 || LengthUnit != "mm" || Storage != "row-major, column vectors" ||
            (mode == Setup.EyeToHand ? Transform != "T_base_camera" :
                Transform is not ("T_flange_camera" or "T_tool_camera" or "T_end_effector_camera")))
            throw new InvalidDataException("标定文件的版本、矩阵方向或单位不匹配。请选择主窗口导出的 extrinsic.json。");
        Geometry.CheckPose(Matrix ?? []);
        if (FlangeFromTool != null) Geometry.CheckPose(FlangeFromTool);
        if (Camera == null) throw new InvalidDataException("外参文件缺少相机模型。");
        Capture?.Validate();
        Capture?.CheckDimensions(Camera.Width,Camera.Height);
        return this with { Camera = Datasets.ValidateCamera(Camera),
            Demo = Demo || (Source?.StartsWith("https://", StringComparison.Ordinal) ?? false) };
    }
}

internal record Workcell(int Schema, string Name, CalibrationArtifact Calibration, string BaseId,
    string CaptureEndFrame, string CaptureToolId, string GraspToolId, double[]? BaseFromPlane,
    double[] WorkpieceFromGraspTcp, double[]? FlangeFromGraspTcp, double ApproachMm, double RetreatMm,
    string CameraId = "", string Lens = "", string Focus = "", int[]? Roi = null,
    bool ReviewIntrinsics = false, bool ReviewExtrinsics = false, bool ReviewTool = false,
    AcceptanceLimits? Limits = null, double[]? RectifiedK = null)
{
    internal static Workcell Create(CalibrationArtifact artifact) => new(1,artifact.Dataset,artifact,
        artifact.Capture?.BaseId ?? "", artifact.EndFrame, artifact.Capture?.ToolId ?? "",
        artifact.Capture?.ToolId ?? "", null,Geometry.Identity(),artifact.FlangeFromTool,0,0,
        artifact.Capture?.CameraId ?? "",artifact.Capture?.Lens ?? "",artifact.Capture?.Focus ?? "",
        artifact.Capture?.Roi);

    internal Workcell Validate(Setup mode)
    {
        if (Schema != 1 || Calibration == null) throw new InvalidDataException("工位文件缺少可识别的标定快照。");
        var calibration = Calibration.Validate(mode);
        if (!double.IsFinite(ApproachMm) || ApproachMm < 0 || !double.IsFinite(RetreatMm) || RetreatMm < 0)
            throw new InvalidDataException("预抓取和撤离距离须为有限的非负毫米数。");
        if (BaseFromPlane != null) Geometry.CheckPose(BaseFromPlane);
        Geometry.CheckPose(WorkpieceFromGraspTcp ?? []);
        if (FlangeFromGraspTcp != null) Geometry.CheckPose(FlangeFromGraspTcp);
        if (RectifiedK != null) Datasets.ValidateCamera(calibration.Camera with { K = RectifiedK, D = new double[8] });
        new CaptureProfile(CameraId,Lens,Focus,Roi,BaseId,GraspToolId,0).Validate();
        if (!ReviewIntrinsics)
            new CaptureProfile(CameraId,Lens,Focus,Roi,BaseId,GraspToolId,0)
                .CheckDimensions(calibration.Camera.Width,calibration.Camera.Height);
        Limits?.Validate();
        return this with { Calibration = calibration };
    }

    internal double[] BaseFromCamera(string frameId, ExposurePose? exposure)
    {
        if (string.IsNullOrWhiteSpace(frameId)) throw new InvalidDataException("请填写带有图像或视觉记录的帧 ID。");
        if (ReviewIntrinsics || ReviewExtrinsics || ReviewTool)
            throw new InvalidDataException("工位变更待复核。请先处理工位配置中的复核提示。");
        if (string.IsNullOrWhiteSpace(BaseId)) throw new InvalidDataException("请在工位配置填写机器人基座 ID。");
        if (Calibration.Mode == Setup.EyeToHand) return Calibration.Matrix;
        string end = Calibration.EndFrame.Length > 0 ? Calibration.EndFrame : CaptureEndFrame;
        if (end is not ("tool" or "flange"))
            throw new InvalidDataException("请为旧外参指定标定时的末端坐标系（法兰或 TCP）。");
        if (exposure == null || exposure.FrameId != frameId)
            throw new InvalidDataException("眼在手上须提供对应帧 ID 的曝光时刻位姿。");
        if (exposure.BaseId != BaseId || exposure.EndFrame != end ||
            (end == "tool" && (string.IsNullOrWhiteSpace(CaptureToolId) || exposure.ToolId != CaptureToolId)))
            throw new InvalidDataException("曝光位姿的基座、末端类型或 TCP ID 与外参不一致。");
        return Geometry.Multiply(WorkcellFiles.MatrixMm(exposure.Matrix,exposure.LengthUnit),Calibration.Matrix);
    }
}

internal record ExposurePose(string FrameId, string BaseId, string EndFrame, string? ToolId, string LengthUnit, double[] Matrix);
internal record WorkPlaneInput(string BaseId, string LengthUnit, double[] Matrix);
internal record PixelTarget(string FrameId, string Domain, double[] Center, double[]? Direction, double HeightMm);
internal record SpatialTarget(string FrameId, string LengthUnit, string Frame, double[] Matrix,
    double[]? CameraFromSensor = null);
internal record SpatialPoint(string FrameId, string LengthUnit, string Frame, double[] Point,
    double[] BaseAnglesDeg, double[]? CameraFromSensor = null);
internal record PlanarFeature(string Id, double[] XyzMm, double[] Pixel);
internal record PlanarObservation(string FrameId, string Domain, PlanarFeature[] Features);
internal record PlanarSolution(double[] CameraFromObject, double Rms, double[] Projected);
internal record GraspCandidate(string FrameId, Point3D WorkpieceInBase, double[]? BaseFromWorkpiece,
    double[]? BaseFromGraspTcp, double[]? BaseFromPreTcp, double[]? BaseFromRetreatTcp,
    double[]? BaseFromGraspFlange, double[]? BaseFromPreFlange, double[]? BaseFromRetreatFlange,
    Vector3D? ApproachDirectionInBase);

internal static class WorkcellFiles
{
    internal static readonly JsonSerializerOptions Json = new()
    {
        PropertyNameCaseInsensitive = true, WriteIndented = true,
        Converters = { new System.Text.Json.Serialization.JsonStringEnumConverter() },
        Encoder = System.Text.Encodings.Web.JavaScriptEncoder.UnsafeRelaxedJsonEscaping
    };

    internal static T Read<T>(string file) where T : class =>
        JsonSerializer.Deserialize<T>(File.ReadAllText(file),Json) ??
        throw new InvalidDataException("JSON 文件为空。");

    internal static void Save<T>(string file, T value)
    {
        string temp = file + "." + Guid.NewGuid().ToString("N") + ".tmp";
        try
        {
            File.WriteAllText(temp,JsonSerializer.Serialize(value,Json));
            File.Move(temp,file,true);
        }
        finally { File.Delete(temp); }
    }

    internal static double[] MatrixMm(double[]? matrix, string? unit)
    {
        Geometry.CheckPose(matrix ?? []);
        if (unit == "mm") return matrix!;
        if (unit != "m") throw new InvalidDataException("长度单位须明确填写 mm 或 m。");
        var converted = matrix!.ToArray();
        foreach (int i in new[] {3,7,11}) converted[i] *= 1000;
        Geometry.CheckPose(converted);
        return converted;
    }

    internal static double Number(string value, string field)
    {
        if (!double.TryParse(value,NumberStyles.Float,CultureInfo.InvariantCulture,out var result) || !double.IsFinite(result))
            throw new InvalidDataException($"{field}须为有限数字，小数点用点。");
        return result;
    }
}

internal static class GraspGeometry
{
    internal static double[] Plane(Point3D origin, Point3D xPoint, Point3D ySide)
    {
        var x = Unit(xPoint-origin,"工作平面的原点和 X 点重合。");
        var y = Unit(ySide-origin,"工作平面的原点和 Y 侧点重合。");
        var z = Unit(Vector3D.CrossProduct(x,y),"工作平面的三个点共线或接近共线。");
        return Pose(origin,x,Vector3D.CrossProduct(z,x),z);
    }

    internal static GraspCandidate Calculate(Workcell cell, PixelTarget target, ExposurePose? exposure, bool lift = false)
    {
        double[] camera = cell.BaseFromCamera(target.FrameId,exposure);
        double[] plane = cell.BaseFromPlane ?? throw new InvalidDataException("请先建立工作平面。");
        if (!double.IsFinite(target.HeightMm)) throw new InvalidDataException("工件高度须为有限的毫米数。");
        var normal = Axis(plane,2);
        var surface = Origin(plane) + target.HeightMm*normal;
        var model = cell.Calibration.Camera;
        double[] k = target.Domain switch
        {
            "raw" => model.K,
            "rectified" => cell.RectifiedK ?? model.K,
            _ => throw new InvalidDataException("像素域须为 raw（原图）或 rectified（校正图）。")
        };
        var origin = Origin(camera);
        Point3D Intersect(double[]? uv)
        {
            if (uv is not {Length:2} || uv.Any(v => !double.IsFinite(v)) ||
                uv[0] < 0 || uv[0] > model.Width-1 || uv[1] < 0 || uv[1] > model.Height-1)
                throw new InvalidDataException("中心或方向点超出当前图像的有效像素范围。");
            var xy = new double[2];
            if (target.Domain == "raw")
            {
                if (Native.he_unproject(uv,k,model.D,xy) != 1 ||
                    ProjectionSteps.FromCamera(new(xy[0],xy[1],1),model) is not {} check ||
                    (check.Pixel-new Point(uv[0],uv[1])).Length > .01)
                    throw new InvalidDataException("该像素不能稳定反解成像射线，请核对畸变模型。");
            }
            else
            {
                xy[0] = (uv[0]-k[2])/k[0];
                xy[1] = (uv[1]-k[5])/k[4];
            }
            var ray = Unit(xy[0]*Axis(camera,0) + xy[1]*Axis(camera,1) + Axis(camera,2),"成像射线无效。");
            double denominator = Vector3D.DotProduct(ray,normal);
            if (Math.Abs(denominator) < 1e-4)
                throw new InvalidDataException("该像素的成像射线与工件平面接近平行。");
            double distance = Vector3D.DotProduct(surface-origin,normal)/denominator;
            if (!double.IsFinite(distance) || distance <= 0)
                throw new InvalidDataException("交点在相机后方或相机原点，请核对工作平面和位姿。");
            return origin + distance*ray;
        }
        var point = Intersect(target.Center);
        if (target.Direction == null)
            return new(target.FrameId,point,null,null,null,null,null,null,null,null);
        var x = Unit(Intersect(target.Direction)-point,"工件中心和方向点重合。");
        var y = Unit(Vector3D.CrossProduct(normal,x),"工件方向无法确定。");
        return Make(cell,target.FrameId,Pose(point,Vector3D.CrossProduct(y,normal),y,normal),lift:lift);
    }

    internal static GraspCandidate Calculate(Workcell cell, SpatialTarget target, ExposurePose? exposure, bool lift = false)
    {
        var camera = cell.BaseFromCamera(target.FrameId,exposure);
        var pose = WorkcellFiles.MatrixMm(target.Matrix,target.LengthUnit);
        if (target.Frame == "sensor")
            pose = Geometry.Multiply(WorkcellFiles.MatrixMm(target.CameraFromSensor,target.LengthUnit),pose);
        else if (target.Frame != "camera" || target.CameraFromSensor != null)
            throw new InvalidDataException("三维工件坐标系请选择 camera，或选择 sensor 并提供传感器 → 标定相机矩阵。");
        return Make(cell,target.FrameId,Geometry.Multiply(camera,pose),lift:lift);
    }

    internal static GraspCandidate Calculate(Workcell cell, SpatialPoint target, ExposurePose? exposure,
        bool lift = false)
    {
        var p = PointInBase(cell,target,exposure);
        var tcp = PoseSix([p.X, p.Y, p.Z, ..(target.BaseAnglesDeg ?? [])]);
        return Make(cell, target.FrameId, null, tcp, lift);
    }

    internal static Point3D PointInBase(Workcell cell, SpatialPoint target, ExposurePose? exposure)
    {
        if (target.Point is not { Length: 3 } || target.Point.Any(x => !double.IsFinite(x)) ||
            target.LengthUnit is not ("mm" or "m"))
            throw new InvalidDataException("三维点须提供有限 XYZ，单位为 mm 或 m。");
        var camera = cell.BaseFromCamera(target.FrameId, exposure);
        if (target.Frame == "sensor")
            camera = Geometry.Multiply(camera, WorkcellFiles.MatrixMm(target.CameraFromSensor, target.LengthUnit));
        else if (target.Frame != "camera" || target.CameraFromSensor != null)
            throw new InvalidDataException("三维点坐标系须为 camera，或为带外参的 sensor。");
        double scale = target.LengthUnit == "m" ? 1000 : 1;
        var point = LessonGeometry.Transform(camera,new(scale*target.Point[0],scale*target.Point[1],scale*target.Point[2]));
        if (!double.IsFinite(point.X) || !double.IsFinite(point.Y) || !double.IsFinite(point.Z))
            throw new InvalidDataException("测点换算得到非有限坐标，请检查长度单位和矩阵。");
        return point;
    }

    internal static double[] PoseSix(double[] values)
    {
        if (values.Length != 6 || values.Any(x => !double.IsFinite(x)))
            throw new InvalidDataException("位姿须填写有限的 X Y Z Rx Ry Rz（mm、°，固定轴 XYZ）。");
        double r = Math.PI / 180;
        var pose = Geometry.Multiply(Geometry.AxisAngle(0,0,1,values[5]*r),
            Geometry.Multiply(Geometry.AxisAngle(0,1,0,values[4]*r), Geometry.AxisAngle(1,0,0,values[3]*r)));
        (pose[3], pose[7], pose[11]) = (values[0], values[1], values[2]);
        return pose;
    }

    internal static PlanarSolution[] SolvePlanar(Workcell cell, PlanarObservation input)
    {
        var points = input.Features;
        var model = cell.Calibration.Camera;
        if (input.Domain == "rectified") model = model with { K = cell.RectifiedK ?? model.K, D = new double[8] };
        else if (input.Domain != "raw") throw new InvalidDataException("图像域须为原图或校正图。");
        if (points.Length < 4 || points.Any(p => string.IsNullOrWhiteSpace(p.Id) ||
            p.XyzMm is not { Length: 3 } || p.Pixel is not { Length: 2 } ||
            p.XyzMm.Concat(p.Pixel).Any(x => !double.IsFinite(x)) ||
            p.Pixel[0] < 0 || p.Pixel[0] >= model.Width || p.Pixel[1] < 0 || p.Pixel[1] >= model.Height) ||
            points.Select(p => p.Id).Distinct().Count() != points.Length ||
            points.Select(p => (p.Pixel[0],p.Pixel[1])).Distinct().Count() != points.Length)
            throw new InvalidDataException("需要至少四组有效且不重复的编号和像素。");
        var xyz = points.Select(p => new Point3D(p.XyzMm[0],p.XyzMm[1],p.XyzMm[2])).ToArray();
        if (xyz.Distinct().Count() != xyz.Length) throw new InvalidDataException("工件特征点重复。");
        var imagePoints = points.Select(p => new Point(p.Pixel[0],p.Pixel[1])).ToArray();
        var imageOrigin = imagePoints[0];
        var imageAxis = imagePoints.MaxBy(p => (p-imageOrigin).LengthSquared)-imageOrigin;
        if (imagePoints.All(p => Math.Abs(Vector.CrossProduct(imageAxis,p-imageOrigin)) <= .1*imageAxis.Length))
            throw new InvalidDataException("图像特征点共线或接近共线，无法求姿。");
        var origin = xyz[0];
        var x = xyz.MaxBy(p => (p-origin).LengthSquared);
        var y = xyz.MaxBy(p => Vector3D.CrossProduct(x-origin,p-origin).LengthSquared);
        var objectFromPlane = Plane(origin,x,y);
        var planeFromObject = Geometry.Inverse(objectFromPlane);
        var flat = xyz.Select(p => LessonGeometry.Transform(planeFromObject,p)).ToArray();
        if (flat.Any(p => Math.Abs(p.Z) > .001)) throw new InvalidDataException("工件点须共面（容差 0.001 mm）。");
        var uv = points.SelectMany(p => p.Pixel).ToArray();
        var poses = new double[32];
        var rms = new double[2];
        int count = Native.he_pnp_alternatives(flat.SelectMany(p => new[] { p.X,p.Y,0d }).ToArray(),
            uv,points.Length,model.K,model.D,poses,rms);
        if (count <= 0) throw new InvalidDataException("平面 PnP 没有有效正深度解，请检查点序和分布。");
        return Enumerable.Range(0,count).Select(i =>
        {
            var pose = Geometry.Multiply(poses[(16*i)..(16*(i+1))],planeFromObject);
            Geometry.CheckPose(pose);
            var projected = xyz.SelectMany(p =>
            {
                var q = ProjectionSteps.FromCamera(LessonGeometry.Transform(pose,p),model)?.Pixel
                    ?? throw new InvalidDataException("候选重投影无效。");
                return new[] { q.X,q.Y };
            }).ToArray();
            return new PlanarSolution(pose,rms[i],projected);
        }).OrderBy(p => p.Rms).ToArray();
    }

    internal static GraspCandidate Make(Workcell cell, string frameId, double[]? workpiece,
        double[]? explicitTcp = null, bool lift = false)
    {
        if (string.IsNullOrWhiteSpace(cell.GraspToolId))
            throw new InvalidDataException("请填写实际执行抓取的 TCP ID。");
        var tcp = explicitTcp ?? Geometry.Multiply(workpiece!,cell.WorkpieceFromGraspTcp);
        Geometry.CheckPose(tcp);
        var z = Axis(tcp,2);
        double[] Shift(double distance, Vector3D direction)
        {
            var pose = tcp.ToArray();
            pose[3] += direction.X*distance;
            pose[7] += direction.Y*distance;
            pose[11] += direction.Z*distance;
            Geometry.CheckPose(pose);
            return pose;
        }
        var pre = Shift(cell.ApproachMm,-z);
        var retreat = Shift(cell.RetreatMm,lift ? new(0,0,1) : -z);
        var tcpFromFlange = cell.FlangeFromGraspTcp is {} tool ? Geometry.Inverse(tool) : null;
        double[]? Flange(double[] pose) => tcpFromFlange == null ? null : Geometry.Multiply(pose,tcpFromFlange);
        return new(frameId,Origin(workpiece ?? tcp),workpiece,tcp,pre,retreat,Flange(tcp),Flange(pre),Flange(retreat),z);
    }

    internal static Point3D Origin(double[] pose) => new(pose[3],pose[7],pose[11]);
    internal static Vector3D Axis(double[] pose, int column) => new(pose[column],pose[4+column],pose[8+column]);
    internal static double[] Pose(Point3D p, Vector3D x, Vector3D y, Vector3D z) =>
        [x.X,y.X,z.X,p.X, x.Y,y.Y,z.Y,p.Y, x.Z,y.Z,z.Z,p.Z, 0,0,0,1];
    private static Vector3D Unit(Vector3D v, string message)
    {
        if (!double.IsFinite(v.Length) || v.Length < 1e-6) throw new InvalidDataException(message);
        v.Normalize();
        return v;
    }
}
