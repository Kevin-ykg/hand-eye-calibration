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
        var app = new Application();
        var window = new MainWindow(Mode);
        if (args is [var option, var folder] && option is "--verify-sample" or "--verify-learning")
        {
            // 使用界面的正常加载、标定和导出处理程序验收。
            window.Loaded += async (_, _) =>
            {
                try
                {
                    SelfCheck.Execute();
                    window.LoadSample();
                    if (option == "--verify-learning") await window.VerifyLearning(folder);
                    else await window.RunNow();
                    window.ExportTo(folder);
                    window.SavePreview(Path.Combine(folder, "preview.png"));
                    File.Delete(Path.Combine(folder, "failure.txt"));
                    File.WriteAllText(Path.Combine(folder, "verified.txt"), "合成坐标链与真实样例通过界面加载、求解和导出。");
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

