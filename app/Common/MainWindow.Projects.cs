using System.IO;
using System.Windows;
using Microsoft.Win32;

namespace HandEyes;

public partial class MainWindow
{
    private record ImportSource(string Folder, string Csv, ImportOptions Options);
    private record Project(int Schema, Setup Mode, ImportSource? Input, string[] Excluded, string[] HeldOut,
        int Radial, int Tangential, string[] History, bool Teaching, string? FrameId, string[] FrameIds);
    private ImportSource? source;
    private static string RecentFile => System.IO.Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "HandEyes", $"{ProgramMode()}.txt");
    private static string ProgramMode() => System.Reflection.Assembly.GetExecutingAssembly().GetName().Name!;

    private void ProjectsClicked(object sender, RoutedEventArgs e)
    {
        var items = new List<(string, Action)> {
            ("新建 · 导入图像与位姿",()=>ImportClicked(sender,e)),
            ("打开工程…",()=>{ var dialog=new OpenFileDialog{Filter="标定工程|*.heproj"};
                if(dialog.ShowDialog(this)==true) OpenProject(dialog.FileName); }),
            ("保存工程…",()=>{
                try
                {
                    if(detections==null)throw new InvalidOperationException("请先加载数据。");
                    var dialog=new SaveFileDialog{Filter="标定工程|*.heproj",FileName=setup.ToString()};
                    if(dialog.ShowDialog(this)==true){ SaveProject(dialog.FileName);Remember(dialog.FileName);Status.Text="已保存参数、数据路径和训练选择，重开时重新检测。"; }
                }
                catch(Exception ex){ShowError(ex);}
            })
        };
        foreach (var path in Recent()) items.Add(("最近 · " + path, () => OpenProject(path)));
        MenuFor(sender, items.ToArray());
    }

    private static string[] Recent()
    {
        try { return File.ReadAllLines(RecentFile).Where(File.Exists).Take(5).ToArray(); }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException) { return []; }
    }
    private static void Remember(string path)
    {
        try
        {
            Directory.CreateDirectory(System.IO.Path.GetDirectoryName(RecentFile)!);
            File.WriteAllLines(RecentFile, Recent().Prepend(path).Distinct(StringComparer.OrdinalIgnoreCase).Take(5));
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException) { System.Diagnostics.Trace.WriteLine(e); }
    }
    private void SaveProject(string path)
    {
        var frames = detections!.Frames;
        WorkcellFiles.Save(path, new Project(1, setup, source, frames.Where(f => f.Excluded).Select(f => f.Frame.Id).ToArray(),
            frames.Where(f => f.HeldOut).Select(f => f.Frame.Id).ToArray(), radialChoice, tangentialChoice,
            changes.ToArray(), Teaching.IsChecked == true, Selected?.Frame.Id, frames.Select(f => f.Frame.Id).ToArray()));
    }
    private async void OpenProject(string path)
    {
        try { await RestoreProject(path); Remember(path); }
        catch (Exception e) { ShowError(e); }
    }
    private async Task RestoreProject(string path)
    {
        var project = WorkcellFiles.Read<Project>(path);
        if (project.Schema != 1 || project.Mode != setup || project.Radial is < 0 or > 4 || project.Tangential is < 0 or > 1 ||
            project.History == null || project.Excluded == null || project.HeldOut == null || project.FrameIds == null ||
            project.Excluded.Except(project.FrameIds).Any() || project.Input is { Options: null })
            throw new InvalidDataException("工程版本、模式或畸变参数不匹配。");
        await OpenDataset(() =>
        {
            var input = project.Input;
            var next = input == null ? Datasets.Sample(setup) : Datasets.Import(input.Folder, input.Csv, input.Options);
            var held = next.ImagesOnly ? next.Frames.Where(f => f.CameraHoldout).Select(f => f.Id) :
                Calibration.Split(next.Frames).Where(o => o.HeldOut).Select(o => o.Frame.Id);
            if (!next.Frames.Select(f => f.Id).SequenceEqual(project.FrameIds) || !held.SequenceEqual(project.HeldOut)
                || project.Excluded.Intersect(project.HeldOut).Any())
                throw new InvalidDataException("源数据帧号或分组已变动，请重新导入。");
            return next;
        });
        source = project.Input;
        radialChoice = project.Radial; tangentialChoice = project.Tangential;
        changes.AddRange(project.History);
        Teaching.IsChecked = project.Teaching;
        foreach (var f in detections!.Frames) f.Excluded = project.Excluded.Contains(f.Frame.Id);
        ResetSolution();
        SelectFrame(detections.Frames.FirstOrDefault(f => f.Frame.Id == project.FrameId));
        Status.Text = "已重新检测工程数据，请核对后计算。";
    }
}
