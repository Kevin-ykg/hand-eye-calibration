using System.IO;
using System.Windows;

namespace HandEyes;

internal static class Program
{
#if FIXED_CAMERA
    private const Setup Mode = Setup.EyeToHand;
#else
    private const Setup Mode = Setup.EyeInHand;
#endif

    [STAThread]
    public static int Main(string[] args)
    {
        var started = System.Diagnostics.Stopwatch.StartNew();
        var app = new Application();
        app.Resources.MergedDictionaries.Add(new ResourceDictionary { Source=new Uri("Theme.xaml",UriKind.Relative) });
        var window = new MainWindow(Mode);
        if (args is [var option, var folder] && option is "--benchmark" or "--soak" or "--verify-v3" or "--verify-sample" or "--verify-learning" or "--verify-workcell")
        {
            // 使用界面的正常加载、标定和导出处理程序验收。
            window.Loaded += async (_, _) =>
            {
                try
                {
                    if (option is "--benchmark" or "--soak")
                    {
                        await window.Benchmark(folder,started.ElapsedMilliseconds,option == "--soak");
                        File.Delete(Path.Combine(folder,"failure.txt"));
                        app.Shutdown(0);
                        return;
                    }
                    if(option=="--verify-v3")
                    {
                        await window.VerifyWorkspace(folder);
                        File.WriteAllText(Path.Combine(folder,"verified.txt"),"工程模式、快速切换、恢复样本和相机图库验收通过。");
                        File.Delete(Path.Combine(folder,"failure.txt"));
                        app.Shutdown(0);
                        return;
                    }
                    window.Teaching.IsChecked=true;
                    SelfCheck.Execute();
                    window.LoadSample();
                    if (option is "--verify-learning" or "--verify-workcell") await window.VerifyLearning(folder);
                    else await window.RunNow();
                    window.ExportTo(folder);
                    if (option == "--verify-workcell") await window.VerifyWorkcell(folder);
                    await window.PreviewReady();
                    window.SavePreview(Path.Combine(folder, "preview.png"));
                    File.Delete(Path.Combine(folder, "failure.txt"));
                    File.WriteAllText(Path.Combine(folder, "verified.txt"), option == "--verify-workcell"
                        ? "实拍标定、工位加载、抓取换算、UR5 教学轨迹与点检逻辑自检通过，实际工位需独立验收。"
                        : "合成坐标链与真实样例通过界面加载、求解和导出。");
                    app.Shutdown(0);
                }
                catch (Exception e)
                {
                    Directory.CreateDirectory(folder);
                    File.Delete(Path.Combine(folder, "verified.txt"));
                    File.WriteAllText(Path.Combine(folder, "failure.txt"), e.ToString());
                    app.Shutdown(1);
                }
            };
        }
        return app.Run(window);
    }
}

