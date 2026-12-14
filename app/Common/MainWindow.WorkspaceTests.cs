using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Threading;

namespace HandEyes;

public partial class MainWindow
{
    internal async Task VerifyWorkspace(string folder)
    {
        Directory.CreateDirectory(folder);
        void Require(bool b, string message) => SelfCheck.Require(b, message);
        await OpenDataset(() => Datasets.Sample(setup));
        await RunNow();
        await PreviewReady();
        Require(reveal && chartVisible && result != null, "工程模式未显示汇总。");
        var run = result!;
        var validation = run.Holdout.Select(o => o.Frame.Id).ToArray();
        var import = new ImportWindow { Owner = this };
        import.Show();
        try { await import.VerifyPreflight(run, folder); }
        finally { import.Close(); }
        var matrix = run.Extrinsic;
        var handoff = new WorkcellWindow(setup, CalibrationArtifact.FromRun(run)) { Owner = this };
        handoff.Show();
        try { handoff.CheckCurrentRun(run); }
        finally { handoff.Close(); }
        for (int i = 0; i < 3; i++)
        {
            Metric.SelectedIndex = i;
            WorstClicked(this, new());
            await PreviewReady();
            Require(Selected == run.Holdout.MaxBy(Score), "最大误差联动错误。");
            SavePreview(Path.Combine(folder, $"metric-{i}.png"));
        }
        foreach (var (w, h) in new[] { (1366, 768), (1920, 1080), (2560, 1440) })
            foreach (double dpi in new[] { 1d, 1.25, 1.5 })
            {
                var area = new NativeWindow.Bounds(0, 0, w, h - 42);
                Require(area.Contains(StartupBounds(area, dpi)), "窗口尺寸超出工作区。");
            }
        double width = Width, height = Height;
        Width = 905; Height = 530; UpdateLayout();
        SavePreview(Path.Combine(folder, "compact.png"));
        Width = width; Height = height;
        Enlarge(1); UpdateLayout();
        Require(Photo.ActualWidth > Width * .8, "图像最大化失败。");
        Enlarge(2); UpdateLayout();
        Require(Chart.ActualWidth > Width * .8, "分析区最大化失败。");
        Enlarge(0); UpdateLayout();
        Scope.SelectedIndex = 2;
        Require(FrameTable.Items.Count == validation.Length && !ToggleFrame.IsEnabled, "验证帧缺少保护。");
        Scope.SelectedIndex = 1;
        var train = detections!.Training.First();
        SelectFrame(train);
        await PreviewReady();
        ToggleClicked(this, new());
        Require(train.Excluded && !detections!.Training.Contains(train) && result == null && !ExportButton.IsEnabled,
            "停用样本后仍能导出旧结果。");
        var path = Path.Combine(folder, "sample.heproj");
        SaveProject(path);
        var invalid = Path.Combine(folder, "wrong-group.heproj");
        var projectData = WorkcellFiles.Read<Project>(path);
        WorkcellFiles.Save(invalid, projectData with { Excluded = [validation[0]] });
        try { await RestoreProject(invalid); throw new Exception("工程允许停用留出帧。"); }
        catch (InvalidDataException) { }
        await RunNow();
        await PreviewReady();
        Require(!detections!.Training.Any(f => f.Frame.Id == train.Frame.Id) && result != null &&
            validation.SequenceEqual(result.Holdout.Select(o => o.Frame.Id)) && priorValidation != null,
            "移除训练帧后验证分组异常。");
        ExportTo(Path.Combine(folder, "excluded"));
        await RestoreProject(path);
        Scope.SelectedIndex = 4;
        Require(FrameTable.Items.Count == 1 && Selected?.Frame.Id == train.Frame.Id, "工程未恢复选帧。");
        ToggleClicked(this, new());
        Scope.SelectedIndex = 0;
        await RunNow();
        await PreviewReady();
        Require(validation.SequenceEqual(result!.Holdout.Select(o => o.Frame.Id)) &&
            Geometry.Difference(matrix, result.Extrinsic).Mm < .001, "恢复后正式结果发生漂移。");
        Steps.SelectedIndex = 0;
        comparison = 1;
        RefreshLesson();
        for (int i = 0; i < 80; i++) FrameTable.SelectedIndex = i % FrameTable.Items.Count;
        await PreviewReady();
        Require(photoBitmap != null && photoPath == Selected!.Frame.Image && formalUndistorted != null, "快速切换错帧。");
        Analysis.SelectedIndex = 1;
        SavePreview(Path.Combine(folder, "rms.png"));
        Analysis.SelectedIndex = 2;
        SavePreview(Path.Combine(folder, "distortion.png"));
        Analysis.SelectedIndex = 0;
        Heat.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
        SavePreview(Path.Combine(folder, "density.png"));
        if (setup == Setup.EyeToHand) return;
        var root = Directory.GetParent(Path.GetDirectoryName(data!.Frames[0].Image)!)!.Parent!.FullName;
        foreach (string name in new[] { "OpenCV-left", "Udacity-chessboard" })
        {
            var dir = Path.Combine(root, name);
            bool hold = name.StartsWith("Udacity", StringComparison.Ordinal);
            string images = Path.Combine(dir, hold ? "train" : "images");
            var options = new ImportOptions(new(9, 6, 1, false, true), PoseFormat.Matrix, false, false, false, "XYZ", false, null,
                ImagesOnly: true, ValidationFolder: hold ? Path.Combine(dir, "validation") : null);
            await OpenDataset(() => Datasets.Import(images, "", options));
            source = new(images, "", options);
            var project = Path.Combine(folder, name + ".heproj");
            SaveProject(project);
            await RestoreProject(project);
            await RunNow();
            if (hold) SelectFrame(detections!.Frames.First(o => o.HeldOut));
            await PreviewReady();
            Require(formalUndistorted != null && FormalCamera != null && result == null, "单相机校正失败。");
            ExportTo(Path.Combine(folder, name));
            var model = Datasets.ReadCamera(Path.Combine(folder, name, "camera.json"));
            Require(model.K.SequenceEqual(FormalCamera!.K), "相机参数回读失败。");
            SavePreview(Path.Combine(folder, name + ".png"));
        }
    }
}

internal sealed partial class WorkcellWindow
{
    internal void CheckCurrentRun(Run run)
    {
        SelfCheck.Require(checkCalibration.IsEnabled && cell?.Calibration.Version == CalibrationArtifact.FromRun(run).Version,
            "工位未获取当前标定结果。");
    }
}

internal sealed partial class ImportWindow
{
    internal async Task VerifyPreflight(Run run, string output)
    {
        folder.Text = Path.GetDirectoryName(run.Frames[0].Frame.Image)!;
        string csv = Path.Combine(Directory.GetParent(folder.Text)!.FullName, "poses.csv");
        poseFile.Text = csv;
        units.SelectedIndex = 1;
        preset.SelectedIndex = run.Setup == Setup.EyeInHand ? 6 : 5;
        await Accept(true);
        SelfCheck.Require(error.Text.Contains($"读取 {run.Frames.Count} 帧 · 配对问题 0 项") &&
            error.Text.Contains($"验证 {run.Holdout.Count()} 帧"), "正常配对预检失败。" + error.Text);
        var rows = File.ReadAllLines(csv);
        poseFile.Text = Path.Combine(output, "duplicate.csv");
        File.WriteAllLines(poseFile.Text, rows.Append(rows[1]));
        await Accept(true);
        SelfCheck.Require(error.Text.Contains("位姿 ID 重复") && error.Text.Contains($"读取 {run.Frames.Count - 1} 帧"),
            "重复位姿未从预检剔除。" + error.Text);
    }
}
