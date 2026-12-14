namespace HandEyes;

internal record ViewQuality(double EdgeWidth, double TiltX, double TiltY, double Depth);
internal record QualityItem(string Name, bool Passed, string Reading, string Advice);
// 采集诊断只给操作员提示。求解入口独立检查有效观测数及模型是否可用。
internal record CameraImageQuality(IReadOnlyList<QualityItem> Items)
{
    public bool Passed => Items.All(item => item.Passed);

    // 只评估标定组。缺失的板点或未能测量的清晰度不能当作合格样本。
    public static CameraImageQuality Check(IEnumerable<Observation> observations, int width, int height)
    {
        var frames = observations.Where(f => !f.HeldOut && !f.Excluded).ToArray();
        var measured = frames.Where(f => f.Quality != null).ToArray();
        var items = new List<QualityItem>();
        var unread = frames.Where(f => f.Detected == null).ToArray();
        items.Add(new("完整板点", measured.Length >= 5 && unread.Length == 0,
            $"检测成功 {frames.Length-unread.Length}/{frames.Length} 张，建议至少采集 5 张可测量图像。",
            "检查板型、清晰度和遮挡，补拍完整板；在逐帧列表中核对失败编号。"));
        var soft = frames.Where(f => f.Detected != null &&
            (f.Quality == null || f.Quality.EdgeWidth <= 0 || f.Quality.EdgeWidth > 4)).ToArray();
        items.Add(new("板面清晰度", soft.Length == 0 && measured.Length > 0,
            $"边缘过渡宽度要求 ≤ 4 px，超限或无法测量 {soft.Length} 张。",
            "在板面锁定焦点，缩短曝光，等机器人停稳后重拍对应帧。"));

        string[] zones = ["中心","左边","右边","上边","下边"];
        var hits = new int[zones.Length];
        foreach (var f in measured)
        {
            var count = new int[zones.Length];
            var xy = f.Detected!;
            for (int i = 0; i < xy.Length; i += 2)
            {
                double x = xy[i]/(width-1), y = xy[i+1]/(height-1);
                if (x is >= .35 and <= .65 && y is >= .35 and <= .65) count[0]++;
                if (x <= .20) count[1]++;
                if (x >= .80) count[2]++;
                if (y <= .20) count[3]++;
                if (y >= .80) count[4]++;
            }
            for (int j = 0; j < hits.Length; j++) if (count[j] >= 3) hits[j]++;
        }
        var missing = zones.Where((_,j) => hits[j]<2).ToArray();
        items.Add(new("中心与四边覆盖",missing.Length==0,
            string.Join(" · ",zones.Select((zone,j) => $"{zone} {hits[j]} 帧")),
            $"移动标定板补足{string.Join("、",missing)}，每区至少 2 帧、每帧至少 3 个板点。"));

        // 法向二维分布的较小主方向标准差能识别绕同一条斜轴反复摆动的序列。
        var views = measured.Select(f => f.Quality!).ToArray();
        double minor = 0, ratio = 1;
        if (views.Length >= 2)
        {
            double mx = views.Average(v => v.TiltX), my = views.Average(v => v.TiltY);
            double xx = views.Average(v => Math.Pow(v.TiltX-mx,2)), yy = views.Average(v => Math.Pow(v.TiltY-my,2));
            double cross = views.Average(v => (v.TiltX-mx)*(v.TiltY-my));
            minor = Math.Sqrt(Math.Max(0,(xx+yy-Math.Sqrt((xx-yy)*(xx-yy)+4*cross*cross))/2));
            var sorted = views.Select(v => v.Depth).Order().ToArray();
            double Percentile(double p)
            {
                double pos = p*(sorted.Length-1);
                int i = (int)pos;
                return sorted[i]+(pos-i)*(sorted[Math.Min(i+1,sorted.Length-1)]-sorted[i]);
            }
            ratio = Percentile(.9)/Percentile(.1);
        }
        items.Add(new("多轴倾斜",minor >= 5,$"法向较弱方向的离散度约 {minor:F1}°，要求 ≥ 5°。",
            "分别绕横轴、纵轴改变板面倾角，包含不同方向的斜视图。"));
        items.Add(new("远近距离",ratio >= 1.10,$"估计板中心深度 P90/P10 = {ratio:F2}，要求 ≥ 1.10。",
            "在清晰对焦范围内分别近拍、远拍若干张，让板的成像大小有明显变化。"));
        return new(items);
    }
}
