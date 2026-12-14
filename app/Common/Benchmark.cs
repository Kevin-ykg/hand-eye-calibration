using System.Diagnostics;
using System.IO;
using System.Windows.Threading;

namespace HandEyes;

public partial class MainWindow
{
    // 使用正式窗口的事件链，在新进程内测量。耗时止于布局完成，不包含显示器刷新。
    internal async Task Benchmark(string folder, long startupMs, bool soak)
    {
        Directory.CreateDirectory(folder);
        using var process = Process.GetCurrentProcess();
        var rows = new List<object>();
        async Task Measure(string name, int count, Func<int, Task> action)
        {
            var times = new List<double>();
            long start = GC.GetTotalAllocatedBytes(true);
            var cpu = process.TotalProcessorTime;
            for (int i = 0; i < count; i++)
            {
                var timer = Stopwatch.StartNew();
                await action(i);
                UpdateLayout();
                times.Add(timer.Elapsed.TotalMilliseconds);
                await Dispatcher.Yield(DispatcherPriority.ApplicationIdle);
            }
            process.Refresh();
            times.Sort();
            rows.Add(new
            {
                name,
                count,
                ms = times.Sum(),
                p50 = times[count / 2],
                p95 = times[(int)Math.Ceiling(count * .95) - 1],
                allocatedMiB = (GC.GetTotalAllocatedBytes(true) - start) / 1048576.0,
                cpuMs = (process.TotalProcessorTime - cpu).TotalMilliseconds,
                peakMiB = process.PeakWorkingSet64 / 1048576.0,
                privateMiB = process.PrivateMemorySize64 / 1048576.0,
                gen2 = GC.CollectionCount(2)
            });
        }
        await Measure("load", 1, async _ => { await OpenDataset(() => Datasets.Sample(setup)); await PreviewReady(); });
        await Measure("solve", 1, async _ => { await RunNow(); await PreviewReady(); });
        await Measure("export", 1, _ => { ExportTo(folder); return Task.CompletedTask; });
        Steps.SelectedIndex = 0;
        async Task Select(int i)
        {
            int index = i % FrameTable.Items.Count;
            FrameTable.SelectedIndex = index;
            await PreviewReady();
            if (photoBitmap == null || photoPath != Selected?.Frame.Image || comparison == 1 && formalUndistorted == null)
                throw new InvalidDataException("切帧未完成");
        }
        foreach (int mode in new[] { 0, 1 })
        {
            comparison = mode;
            RefreshLesson();
            await PreviewReady();
            await Measure(mode == 0 ? "raw" : "corrected", 60, Select);
        }
        var station = new WorkcellWindow(setup, null) { Owner = this };
        station.Show();
        double playbackHz;
        try
        {
            station.BenchmarkSetup();
            await Measure("motion", 180, i => { station.BenchmarkFrame(i); return Task.CompletedTask; });
            playbackHz = await station.PlaybackRate();
            if (soak)
            {
                var timer = Stopwatch.StartNew();
                int i = 0;
                while (timer.Elapsed.TotalMinutes < 30)
                {
                    await Measure("loop", 100, async _ =>
                    {
                        station.BenchmarkFrame(i);
                        if (i % 10 == 0) await Select(i / 10);
                        i++;
                        await Task.Delay(30);
                    });
                    WorkcellFiles.Save(Path.Combine(folder, "trend.json"), rows);
                }
            }
        }
        finally { station.Close(); }
        WorkcellFiles.Save(Path.Combine(folder, "bench.json"), new { startupMs, playbackHz, stageMs = stageTimes, rows });
    }

}

internal sealed partial class WorkcellWindow
{
    // 记录真实播放定时器推进的帧率，不将离屏布局吞吐量视为屏幕刷新率。
    internal async Task<double> PlaybackRate()
    {
        timeline.Value = 0;
        var timer = Stopwatch.StartNew();
        playback.Start();
        while (timeline.Value < timeline.Maximum && timer.Elapsed.TotalSeconds < 10) await Task.Delay(12);
        playback.Stop();
        if (timeline.Value == 0) throw new InvalidDataException("三维播放未推进。");
        return timeline.Value / timer.Elapsed.TotalSeconds;
    }
    internal void BenchmarkSetup() { LoadTeaching(); CalculateSelected(); tabs.SelectedIndex = 2; UpdateLayout(); }
    internal void BenchmarkFrame(int i) { timeline.Value = i % ((int)timeline.Maximum + 1); UpdateLayout(); }
}
