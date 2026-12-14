using System.IO;
using System.Windows;

namespace HandEyes;

internal sealed partial class WorkcellWindow
{
    private SpatialTarget? usedSpatial;

    private void LoadImage(string path)
    {
        var model = (cell ?? throw new InvalidDataException("请先载入工位标定。")).Calibration.Camera;
        var decoded = Datasets.Image(path);
        if (decoded.PixelWidth != model.Width || decoded.PixelHeight != model.Height)
            throw new InvalidDataException($"新图尺寸与工位的 {model.Width} × {model.Height} px 不一致。请检查 ROI 和图像域。");
        image = decoded;
        imageId = System.IO.Path.GetFileNameWithoutExtension(path);
        frame.Text = imageId;
        ResetFeaturePixels();
        photo.ShowImage(image);
        DrawPixels();
        InvalidateOutputs();
    }

    private void SyncFrame(string id)
    {
        if (string.IsNullOrWhiteSpace(id)) throw new InvalidDataException("输入文件缺少帧 ID。");
        if (id != frame.Text) ResetFeaturePixels();
        if (id != imageId && image != null)
        {
            // 文件可单独算数值。帧不一致时收起旧图，避免标记落到上一帧。
            image = null;
            imageId = null;
            photo.ShowImage(null);
            DrawPixels();
        }
        frame.Text = id;
    }

    private void SetSpatial(SpatialTarget input)
    {
        SyncFrame(input.FrameId);
        spatial = input;
        InvalidateOutputs();
        notice.Text = $"已导入三维位姿 · {input.FrameId} · {input.Frame}";
    }

    private void SetExposure(ExposurePose value)
    {
        WorkcellFiles.MatrixMm(value.Matrix,value.LengthUnit);
        if (string.IsNullOrWhiteSpace(value.FrameId)) throw new InvalidDataException("曝光位姿缺少帧 ID。");
        exposure = value;
        ClearBasePoint();
        poseInfo.Text = $"曝光位姿 · {value.FrameId} · {value.EndFrame} → {value.BaseId}" +
            (string.IsNullOrEmpty(value.ToolId) ? "" : $" · {value.ToolId}");
        InvalidateOutputs();
    }

    private void ChoosePixel(Point point)
    {
        if (route.SelectedIndex == 1) ChooseFeature(point);
    }

    private void DrawPixels()
    {
        if (route.SelectedIndex == 1) DrawFeatures();
        else photo.ShowOverlays(null,null,null,null,-1,null);
    }

    private void ClearCandidate()
    {
        candidate = null;
        usedSpatial = null;
        usedPixel=null;
        usedPoint = null;
        usedFeatures = null;
        usedSolution = null;
        selectedPlanarIndex = null;
        calculatedSettings = null;
        calculation.Text = "";
        ResetMotion();
        exportGrasp.IsEnabled = false;
        positions.Text = "";
        matrices.Text = "";
    }

    private void InvalidateOutputs()
    {
        if (updating) return;
        ClearFieldReport();
        planeOutput.Text="";
        graspError.Text = "";
        candidates.ItemsSource = null;
        ClearCandidate();
        DrawPixels();
        UpdateInputStatus();
    }

    private void ShowCandidate()
    {
        var output = candidate!;
        string Card(string title,double[]? matrix) => matrix == null ? "" : $"\n\n{title}\n{Geometry.Show(matrix)}";
        var position = output.WorkpieceInBase;
        positions.Text = (usedPoint == null ? "工件原点" : "相机测得的抓取点") +
            $"在基座中的位置 ({position.X:F3}, {position.Y:F3}, {position.Z:F3}) mm";
        if (output.ApproachDirectionInBase is {} z)
        {
            matrices.Text = $"接近方向 ({z.X:F4}, {z.Y:F4}, {z.Z:F4})" +
                Card("抓取 TCP → 基座",output.BaseFromGraspTcp) +
                Card("预抓取 TCP → 基座",output.BaseFromPreTcp) +
                Card("撤离 TCP → 基座",output.BaseFromRetreatTcp) +
                Card("抓取法兰 → 基座",output.BaseFromGraspFlange) +
                Card("预抓取法兰 → 基座",output.BaseFromPreFlange) +
                Card("撤离法兰 → 基座",output.BaseFromRetreatFlange);
        }
        if (output.BaseFromGraspTcp is {} tcp)
        {
            var p = GraspGeometry.Origin(tcp);
            positions.Text += $"\n\n抓取 TCP XYZ ({p.X:F3}, {p.Y:F3}, {p.Z:F3}) mm · Rx Ry Rz {EulerText(tcp)}°";
        }
        if (output.BaseFromGraspFlange is {} flange)
        {
            var p = GraspGeometry.Origin(flange);
            positions.Text += $"\n抓取法兰 XYZ ({p.X:F3}, {p.Y:F3}, {p.Z:F3}) mm · Rx Ry Rz {EulerText(flange)}°";
        }
        string PositionText(double[]? pose)
        {
            if (pose == null) return "—";
            var p = GraspGeometry.Origin(pose);
            return $"({p.X:F3}, {p.Y:F3}, {p.Z:F3})";
        }
        positions.Text += $"\n预抓取 TCP {PositionText(output.BaseFromPreTcp)} mm   ·   撤离 TCP {PositionText(output.BaseFromRetreatTcp)} mm";
        exportGrasp.IsEnabled = true;
    }

    private void ExportCandidate(string path)
    {
        var settings = calculatedSettings ?? cell!;
        WorkcellFiles.Save(path,new
        {
            Schema = 1, Status = "OfflineCandidate", LengthUnit = "mm", Storage = "row-major, column vectors",
            settings.BaseId, settings.GraspToolId, CalibrationVersion = settings.Calibration.Version,
            Demo = settings.Calibration.Demo || calibrationCheck,
            Workcell = settings.Name, settings.BaseFromPlane, settings.WorkpieceFromGraspTcp,
            settings.FlangeFromGraspTcp, settings.RectifiedK, settings.ApproachMm, settings.RetreatMm,
            ExposurePose = mode == Setup.EyeInHand ? exposure : null,
            PixelTarget=usedPixel,SpatialTarget = usedSpatial, SinglePoint = usedPoint, PlanarFeatures = usedFeatures,
            PlanarSolution = usedSolution, RetreatDirection = withdraw.SelectedIndex == 1 ? "base+Z" : "tcp-Z",
            Candidate = candidate
        });
    }
}
