using System.IO;
using System.Text.Json;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Media.Media3D;

namespace HandEyes;

internal sealed partial class WorkcellWindow
{
    private readonly ComboBox route = Choices("3D 相机 · 抓取点 XYZ","2D 相机 · 工件特征点","3D 视觉 · 完整工件位姿");
    private readonly ComboBox withdraw = Choices("沿工具 −Z 退出","沿基座 +Z 提起");
    private readonly ComboBox pointUnit = Choices("mm","m");
    private readonly ComboBox featureRow = new();
    private readonly ComboBox candidates = new();
    private readonly TextBox xyz = new(), angles = new(), featureCoordinates = new(),
        toolSix = new(), graspSix = new(), preDistance = new(), exitDistance = new();
    private readonly CopyText featureStatus = Readout(), calculation = Readout();
    private readonly Expander calculationDetails = new() { Header = "查看计算过程" };
    private readonly Dictionary<int,Point> featurePixels = [];
    private readonly StackPanel singleInputs = new(), planarInputs = new();
    private SpatialPoint? importedPoint, usedPoint;
    private PlanarObservation? usedFeatures, sampleFeatures;
    private PlanarSolution? usedSolution;
    private int? selectedPlanarIndex;
    private double[]? samplePart;
    private Vector3D samplePartSize;
    private SceneBox[] sampleBoxes = [];
    private bool calibrationCheck;

    private void ShowConfiguration()
    {
        ((TabItem)tabs.Items[0]).Visibility = Visibility.Visible;
        tabs.SelectedIndex = 0;
    }

    private void LoadCalibration(string path)
    {
        var artifact = WorkcellFiles.Read<CalibrationArtifact>(path).Validate(mode);
        UseCalibration(artifact);
    }

    private void UseCalibration(CalibrationArtifact artifact)
    {
        Load(Workcell.Create(artifact));
        route.SelectedIndex = 0;
        tabs.SelectedIndex = 1;
        checkCalibration.IsEnabled = true;
        var direction = artifact.Transform switch
        {
            "T_base_camera" => "相机 → 基座",
            "T_flange_camera" => "相机 → 法兰",
            "T_tool_camera" => "相机 → 标定 TCP",
            _ => "相机 → 标定末端（需在工位配置指定法兰或 TCP）"
        };
        notice.Text = (artifact.Demo?"样例 · ":"")+$"已加载 {direction}。有测点时继续步骤 2，只有外参时可用当前标定试跑。";
    }

    private void WireGraspInputs()
    {
        void ShowRoute()
        {
            bool point = route.SelectedIndex == 0;
            singleInputs.Visibility = graspOrientation.Visibility = basePointResult.Visibility =
                point ? Visibility.Visible : Visibility.Collapsed;
            objectOffset.Visibility = point ? Visibility.Collapsed : Visibility.Visible;
            planarInputs.Visibility = route.SelectedIndex == 1 ? Visibility.Visible : Visibility.Collapsed;
            if (!point) observationOptions.IsExpanded = true;
        }
        route.SelectionChanged += (_,_) =>
        {
            ShowRoute();
            ClearBasePoint();
            InvalidateOutputs();
        };
        ShowRoute();
        foreach (var box in new[] {angles,toolSix,graspSix,preDistance,exitDistance})
            box.TextChanged += (_,_) => InvalidateOutputs();
        void ChangePoint()
        {
            if (!updating) importedPoint = null;
            ClearBasePoint();
            InvalidateOutputs();
        }
        xyz.TextChanged += (_,_) => ChangePoint();
        pointUnit.SelectionChanged += (_,_) => ChangePoint();
        withdraw.SelectionChanged += (_,_) => InvalidateOutputs();
        featureCoordinates.TextChanged += (_,_) =>
        {
            ResetFeaturePixels();
            featureRow.ItemsSource = FeatureLines().Select(x => x[0]).ToArray();
            featureRow.SelectedIndex = 0;
            InvalidateOutputs();
        };
        candidates.SelectionChanged += (_,_) =>
        {
            if (!updating && candidates.SelectedIndex >= 0)
                Act(() => CalculateSelected(candidates.SelectedIndex),graspError);
        };
    }

    private string[][] FeatureLines() => featureCoordinates.Text.Split('\n',StringSplitOptions.RemoveEmptyEntries)
        .Select(line => line.Split((char[]?)null,StringSplitOptions.RemoveEmptyEntries)).Where(x => x.Length != 0).ToArray();

    private void ResetFeaturePixels()
    {
        featurePixels.Clear();
        featureStatus.Text = "";
    }

    private void ChooseFeature(Point pixel)
    {
        int i = featureRow.SelectedIndex;
        if (i < 0) return;
        InvalidateOutputs();
        featurePixels[i] = pixel;
        featureRow.SelectedIndex = Math.Min(i+1,featureRow.Items.Count-1);
        DrawFeatures();
        UpdateInputStatus();
    }

    private void DrawFeatures()
    {
        var marks = featurePixels.OrderBy(p => p.Key).ToArray();
        var projected = usedSolution?.Projected;
        photo.ShowOverlays(marks.SelectMany(p => new[] {p.Value.X,p.Value.Y}).ToArray(),projected,null,null,-1,null);
        featureStatus.Text = string.Join("   ",marks.Select((p,i) =>
        {
            string residual = projected == null ? "" :
                $" · 误差 {(p.Value-new Point(projected[2*i],projected[2*i+1])).Length:F2} px";
            return $"{featureRow.Items[p.Key]} ({p.Value.X:F1}, {p.Value.Y:F1}){residual}";
        }));
    }

    private void ResetTeaching()
    {
        route.SelectedIndex = 0;
        motionMode.SelectedIndex = 0;
        observationOptions.IsExpanded = exposureEditor.IsExpanded = false;
        exposureEntry.Text = "";
        checkCalibration.IsEnabled = false;
        calibrationCheck = false;
        importedPoint = null;
        sampleFeatures = null;
        samplePart = null;
        samplePartSize = default;
        sampleBoxes = [];
        foreach (var box in new[] {xyz,angles,featureCoordinates,toolSix,graspSix,preDistance,exitDistance})
            box.Text = "";
        pointUnit.SelectedIndex = 0;
        withdraw.SelectedIndex = 0;
        ResetFeaturePixels();
    }

    private void ImportSpatial()
    {
        PickFile("三维数据 JSON|*.json",LoadSpatialFile);
    }

    private void LoadSpatialFile(string path)
    {
        using var json = JsonDocument.Parse(File.ReadAllText(path));
        if (json.RootElement.EnumerateObject().Any(p => p.Name.Equals("Point",StringComparison.OrdinalIgnoreCase)))
        {
            var input = WorkcellFiles.Read<SpatialPoint>(path);
            if (input.Point is not { Length: 3 } || input.BaseAnglesDeg is not { Length: 3 } ||
                input.LengthUnit is not ("mm" or "m")) throw new InvalidDataException("请检查 XYZ、长度单位和基座朝向。");
            SyncFrame(input.FrameId);
            route.SelectedIndex = 0;
            pointUnit.SelectedIndex = input.LengthUnit == "m" ? 1 : 0;
            xyz.Text = string.Join(" ",input.Point.Select(v => N(v)));
            angles.Text = string.Join(" ",input.BaseAnglesDeg.Select(v => N(v)));
            importedPoint = input;
            UpdateInputStatus();
            notice.Text = $"已导入 {input.Frame} 坐标系中的抓取点";
        }
        else
        {
            SetSpatial(WorkcellFiles.Read<SpatialTarget>(path));
            route.SelectedIndex = 2;
        }
    }

    private Workcell ApplyGrabIdentity()
    {
        var settings = ApplyEditor();
        return settings with
        {
            BaseId = string.IsNullOrWhiteSpace(settings.BaseId) && mode == Setup.EyeToHand ? "base" : settings.BaseId,
            GraspToolId = string.IsNullOrWhiteSpace(settings.GraspToolId) ? "TCP" : settings.GraspToolId
        };
    }

    private Workcell TeachingSettings()
    {
        var settings = ApplyGrabIdentity();
        double[]? offset = string.IsNullOrWhiteSpace(toolSix.Text) ? settings.FlangeFromGraspTcp :
            GraspGeometry.PoseSix(VectorValues(toolSix.Text,6,"TCP 安装位姿"));
        return (settings with
        {
            FlangeFromGraspTcp = offset,
            WorkpieceFromGraspTcp = route.SelectedIndex == 0 || string.IsNullOrWhiteSpace(graspSix.Text) ?
                settings.WorkpieceFromGraspTcp : GraspGeometry.PoseSix(VectorValues(graspSix.Text,6,"抓取位姿（工件系）")),
            ApproachMm = string.IsNullOrWhiteSpace(preDistance.Text) ? settings.ApproachMm : WorkcellFiles.Number(preDistance.Text,"预抓距离"),
            RetreatMm = string.IsNullOrWhiteSpace(exitDistance.Text) ? settings.RetreatMm : WorkcellFiles.Number(exitDistance.Text,"撤离距离")
        }).Validate(mode);
    }

    private void CalculateSelected() => CalculateSelected(selectedPlanarIndex);

    private void CalculateSelected(int? preferred)
    {
        ClearCandidate();
        var settings = TeachingSettings();
        var id = frame.Text.Trim();
        if (id.Length == 0)
            throw new InvalidDataException("请填写帧 ID，或通过打开图像／导入三维数据带入帧 ID。");
        var baseFromCamera = settings.BaseFromCamera(id,exposure);
        bool lift = withdraw.SelectedIndex == 1;
        if (route.SelectedIndex == 2)
        {
            usedSpatial = spatial?.FrameId == id ? spatial : throw new InvalidDataException("请导入当前帧的三维位姿。");
            candidate = GraspGeometry.Calculate(settings,usedSpatial,exposure,lift);
        }
        else if (route.SelectedIndex == 0)
        {
            usedPoint = CurrentPoint(id,VectorValues(angles.Text,3,"夹爪朝向 Rx Ry Rz"));
            candidate = GraspGeometry.Calculate(settings,usedPoint,exposure,lift);
            ShowBasePoint(candidate.WorkpieceInBase,settings);
        }
        else
        {
            if (image == null || imageId != id) throw new InvalidDataException("请先打开当前帧的工件图像。");
            var features = FeatureLines().Select((line,i) =>
            {
                if (line.Length != 4 || !featurePixels.TryGetValue(i,out var p))
                    throw new InvalidDataException($"请填写特征 {line[0]} 的 XYZ，并点选对应像素。");
                return new PlanarFeature(line[0],VectorValues(string.Join(" ",line.Skip(1)),3,"工件特征"),[p.X,p.Y]);
            }).ToArray();
            var input = new PlanarObservation(id,domain.SelectedIndex == 0 ? "raw" : "rectified",features);
            var solutions = GraspGeometry.SolvePlanar(settings,input);
            bool ambiguous = solutions.Length == 2 && solutions[1].Rms-solutions[0].Rms <= .25 &&
                Geometry.Difference(solutions[0].CameraFromObject,solutions[1].CameraFromObject).Deg >= 5;
            int index = preferred ?? (ambiguous ? -1 : 0);
            updating = true;
            candidates.ItemsSource = solutions.Select((s,i) => $"候选 {i+1} · RMS {s.Rms:F3} px").ToArray();
            candidates.SelectedIndex = index;
            updating = false;
            if (index < 0)
            {
                calculationDetails.IsExpanded = true;
                calculation.Text = "两组姿态像素误差接近。请对照已知工件法向后选择。\n" +
                    string.Join("\n",solutions.Select((s,i) => $"候选 {i+1} · 相机系工件 +Z {GraspGeometry.Axis(s.CameraFromObject,2)}"));
                var p = GraspGeometry.Origin(Geometry.Multiply(baseFromCamera,solutions[0].CameraFromObject));
                viewFocus = p;
                viewDistance = 610;
                PositionView();
                Axes(Geometry.Multiply(baseFromCamera,solutions[0].CameraFromObject),60);
                Axes(Geometry.Multiply(baseFromCamera,solutions[1].CameraFromObject),90);
                playbackStatus.Text = "短轴为候选 1，长轴为候选 2。返回抓取换算，依据已知法向选择候选。";
                return;
            }
            selectedPlanarIndex = index;
            usedFeatures = input;
            usedSolution = solutions[index];
            DrawFeatures();
            var workpiece = Geometry.Multiply(baseFromCamera,usedSolution.CameraFromObject);
            candidate = GraspGeometry.Make(settings,id,workpiece,lift:lift);
        }
        calculatedSettings = settings;
        ShowCandidate();
        positions.BringIntoView();
        ShowCalculation(settings,id);
        Act(PrepareMotion,playbackStatus);
    }

    private Workcell? calculatedSettings;

    private void ShowCalculation(Workcell settings,string id)
    {
        string Step(string title,double[] matrix) => $"\n{title}\n{Geometry.Show(matrix)}\n";
        calculation.Text = (usedPoint != null ? "1  测点换算 · p基座 = T基座相机 × p相机，朝向由用户指定。" :
            "1  工件换算 · T基座工件 = T基座相机 × T相机工件。") +
            (mode == Setup.EyeInHand && exposure != null ?
                Step("曝光末端 → 基座",WorkcellFiles.MatrixMm(exposure.Matrix,exposure.LengthUnit)) +
                Step("标定相机 → 曝光末端",settings.Calibration.Matrix) : "") +
            Step(mode == Setup.EyeInHand ? "T基座相机 = T基座末端 × T末端相机" : "T基座相机",
                settings.BaseFromCamera(id,exposure)) +
            (usedPoint?.CameraFromSensor is {} cameraFromSensor ?
                Step("T相机传感器（另一个三维传感器）",WorkcellFiles.MatrixMm(cameraFromSensor,usedPoint.LengthUnit)) : "") +
            (usedSolution == null ? "" : Step($"T相机工件 · 重投影 RMS {usedSolution.Rms:F3} px",usedSolution.CameraFromObject)) +
            (candidate!.BaseFromWorkpiece == null ? "" : Step("2  T基座抓取 = T基座工件 × T工件抓取",settings.WorkpieceFromGraspTcp)) +
            (settings.FlangeFromGraspTcp == null ? "\n填写 TCP 安装位姿后可计算法兰并检查 UR5。" :
                Step("3  T基座法兰 = T基座TCP × 逆(T法兰TCP)",settings.FlangeFromGraspTcp)) +
            $"4  预抓取沿 TCP −Z 退 {settings.ApproachMm:G} mm，撤离沿 {withdraw.Text} {settings.RetreatMm:G} mm。";
    }

    private void LoadTeaching()
    {
        var camera = new Camera(800,600,[850,0,400,0,850,300,0,0,1],new double[8]);
        var flangePose = WorkcellMotion.Chain(WorkcellMotion.SampleGrasp)[6];
        var tool = GraspGeometry.PoseSix([0,0,80,0,0,0]);
        var pick = Geometry.Multiply(flangePose,tool);
        var p = GraspGeometry.Origin(pick);
        var baseCamera = GraspGeometry.PoseSix([p.X+65,p.Y+70,590,169,6,0]);
        var endPose = WorkcellMotion.Chain(WorkcellMotion.Start)[6];
        var extrinsic = mode == Setup.EyeInHand ? Geometry.Multiply(Geometry.Inverse(endPose),baseCamera) : baseCamera;
        var artifact = new CalibrationArtifact(1,"UR5 抓取教学","合成教学",mode,"mm","row-major, column vectors",
            mode == Setup.EyeInHand ? "T_flange_camera" : "T_base_camera",extrinsic,camera,null,null,20,true);
        const string id = "ur5-demo";
        var objectPose = GraspGeometry.PoseSix([p.X,p.Y,p.Z,0,0,0]);
        var captureFromObject = Geometry.Multiply(Geometry.Inverse(baseCamera),objectPose);
        var settings = Workcell.Create(artifact) with { BaseId = "UR5", GraspToolId = "demo-gripper",
            FlangeFromGraspTcp = tool, WorkpieceFromGraspTcp = Geometry.Multiply(Geometry.Inverse(objectPose),pick),
            ApproachMm = 50, RetreatMm = 80 };
        Load(settings);
        motionMode.SelectedIndex = 1;
        preDistance.Text = N(settings.ApproachMm);
        exitDistance.Text = N(settings.RetreatMm);
        ConfigureSimulationScene(p);
        if (mode == Setup.EyeInHand) SetExposure(new(id,"UR5","flange",null,"mm",endPose));
        frame.Text = imageId = id;
        var point = GraspGeometry.Origin(captureFromObject);
        xyz.Text = FormattableString.Invariant($"{point.X:G17} {point.Y:G17} {point.Z:G17}");
        // 固定轴角从同一个抓取矩阵取得，使两种视觉输入对照同一个姿态。
        angles.Text = EulerText(pick);
        double[][] model = [[-20,-30,0],[20,-30,0],[20,30,0],[-20,30,0],[0,-18,0],[10,15,0]];
        sampleFeatures = new(id,"raw",model.Select((v,i) =>
        {
            var uv = ProjectionSteps.FromCamera(LessonGeometry.Transform(captureFromObject,new(v[0],v[1],v[2])),camera)!.Pixel;
            return new PlanarFeature((i+1).ToString(),v,[uv.X,uv.Y]);
        }).ToArray());
        featureCoordinates.Text = string.Join("\n",sampleFeatures.Features.Select(f =>
            f.Id+" "+string.Join(" ",f.XyzMm.Select(v => N(v)))));
        for (int i = 0; i < model.Length; i++) featurePixels[i] = new(sampleFeatures.Features[i].Pixel[0],sampleFeatures.Features[i].Pixel[1]);
        image = RenderTeachingImage(sampleFeatures);
        photo.ShowImage(image);
        route.SelectedIndex = 0;
        tabs.SelectedIndex = 1;
        notice.Text = "UR5 教学样例已填好观测、工具和进退参数。可逐步核对基座坐标和抓取结果。";
        CalculateSelected();
    }

    private void ConfigureSimulationScene(Point3D p)
    {
        samplePart = GraspGeometry.PoseSix([p.X,p.Y,p.Z-10,0,0,0]);
        samplePartSize = new(42,64,20);
        sampleBoxes = [new("台面",new(-595,-350,p.Z-55),new(-220,90,p.Z-20)),
            new("箱形障碍",new(-570,-310,p.Z-20),new(-500,-240,p.Z+50))];
    }

    private static string EulerText(double[] pose)
    {
        double d = 180/Math.PI;
        return FormattableString.Invariant($"{Math.Atan2(pose[9],pose[10])*d:F6} {Math.Asin(Math.Clamp(-pose[8],-1,1))*d:F6} {Math.Atan2(pose[4],pose[0])*d:F6}");
    }

    private static BitmapSource RenderTeachingImage(PlanarObservation input)
    {
        var drawing = new DrawingVisual();
        using (var dc = drawing.RenderOpen())
        {
            dc.DrawRectangle(Brushes.Gainsboro,null,new Rect(0,0,800,600));
            var corners = input.Features.Take(4).Select(f => new Point(f.Pixel[0],f.Pixel[1])).ToArray();
            var outline = new StreamGeometry();
            using (var shape = outline.Open())
            {
                shape.BeginFigure(corners[0],true,true);
                shape.PolyLineTo(corners[1..],true,false);
            }
            dc.DrawGeometry(Brushes.SlateBlue,new Pen(Brushes.DarkSlateBlue,2),outline);
            foreach (var f in input.Features)
            {
                var p = new Point(f.Pixel[0],f.Pixel[1]);
                dc.DrawEllipse(Brushes.White,new Pen(Brushes.Black,1),p,4,4);
                dc.DrawText(new FormattedText(f.Id,System.Globalization.CultureInfo.InvariantCulture,
                    FlowDirection.LeftToRight,new Typeface("Segoe UI"),15,Brushes.Black,1),p+new Vector(7,-16));
            }
        }
        var result = new RenderTargetBitmap(800,600,96,96,PixelFormats.Pbgra32);
        result.Render(drawing);
        return result;
    }
}
