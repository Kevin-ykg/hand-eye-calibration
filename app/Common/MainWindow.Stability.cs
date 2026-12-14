using System.IO;
using System.Windows.Media;

namespace HandEyes;

public partial class MainWindow
{
    private sealed record StabilityRow(int Frames, string? Omitted, double Mm, double Degrees);
    private sealed record StabilityResult(StabilityRow[] Rows, int Failed);
    private (Run Run, StabilityResult Value)? stability;

    // 固定相机和 PnP，仅衡量输入姿态对子集求解结果的影响，不使用验证图来筛选训练帧。
    private static StabilityResult Resample(Run run, CancellationToken token)
    {
        var frames = run.Frames.Where(f => !f.HeldOut && !f.Excluded && f.CameraFromBoard != null).ToArray();
        if (frames.Length <= 5) throw new InvalidDataException("至少需要 6 帧有效训练图进行留一分析。");
        List<StabilityRow> rows = [];
        int failed = 0;
        void Evaluate(Observation[] subset, string? omitted = null)
        {
            token.ThrowIfCancellationRequested();
            try
            {
                var pose = Calibration.Solve(run.Setup, subset.Select(f => f.Frame.Robot).ToArray(),
                    subset.Select(f => f.CameraFromBoard!).ToArray());
                var delta = Geometry.Difference(run.Extrinsic, pose);
                rows.Add(new(subset.Length, omitted, delta.Mm, delta.Deg));
            }
            catch (InvalidDataException) { failed++; }
        }
        foreach (var f in frames) Evaluate(frames.Where(o => o != f).ToArray(), f.Frame.Id);
        var random = new Random(340);
        foreach (var count in new[] { Math.Max(5, frames.Length / 2), Math.Max(5, frames.Length * 3 / 4) }.Distinct())
            for (int i = 0; i < 12; i++) Evaluate(frames.OrderBy(_ => random.Next()).Take(count).ToArray());
        return new(rows.ToArray(), failed);
    }

    private void StabilityControls(Run run)
    {
        Method("样本敏感度", "固定 K、D 和 PnP，逐帧留一，并对不同训练数量各进行 12 次无放回抽样。以下为相对完整训练组的变化，不能代表真实定位误差。");
        if (stability is { } report && ReferenceEquals(report.Run, run))
        {
            var rows = report.Value.Rows;
            Body(MethodPanel, $"成功 {rows.Length} 组 · 无法求解 {report.Value.Failed} 组", Tea);
            foreach (var group in rows.Where(r => r.Omitted == null).GroupBy(r => r.Frames))
                Body(MethodPanel, $"{group.Key} 帧 · RMS {Math.Sqrt(group.Average(r => r.Mm * r.Mm)):F3} mm / {Math.Sqrt(group.Average(r => r.Degrees * r.Degrees)):F3}°");
            foreach (var row in rows.Where(r => r.Omitted != null).OrderByDescending(r => r.Mm).Take(3))
                ButtonIn(MethodPanel, $"留出训练帧 {row.Omitted}   Δ {row.Mm:F3} mm / {row.Degrees:F3}°",
                    (_, _) => Locate(run.Frames.Single(f => f.Frame.Id == row.Omitted)));
            return;
        }
        ButtonIn(MethodPanel, "分析训练样本稳定性", async (_, _) =>
        {
            try
            {
                await Work(async _ =>
                {
                    var token = operation!.Token;
                    var value = await Task.Run(() => Resample(run, token), token);
                    token.ThrowIfCancellationRequested();
                    stability = (run, value);
                    methodState = null;
                });
            }
            catch (Exception ex) { ShowError(ex); }
        });
    }
}
