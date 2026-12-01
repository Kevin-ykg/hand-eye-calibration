using System.IO;
using System.Windows;

namespace HandEyes;

internal record IntrinsicsReview(IntrinsicsFit FiveTerms, IntrinsicsFit Selected, string Coverage,
    double? OriginalEdgeRms, double? SelectedEdgeRms)
{
    public bool Reduced => !ReferenceEquals(Selected, FiveTerms);

    internal static IntrinsicsReview Calculate(Board board, Detections detections, Camera? reference, DistortionFit? requested = null)
    {
        var full = Calibration.EstimateCamera(board, detections, requested);
        var selected = full;
        if (MinimumRadialSlope(full.Camera) <= 0)
        {
            if (requested != null)
                throw new InvalidDataException("所选畸变模型在画幅内发生径向折返。请减少径向项或补拍边缘图像后重新估计。");
            selected = Calibration.EstimateCamera(board, detections, DistortionFit.RadialK1);
            if (MinimumRadialSlope(selected.Camera) <= 0)
                throw new InvalidDataException("两种内参试算都在画幅内发生径向折返。请补拍边缘与不同倾角的视图，或加载独立标定的内参。");
        }
        var bounds = Rect.Empty;
        foreach (var f in detections.Training)
        {
            var xy = f.Detected!;
            for (int i = 0; i < xy.Length; i += 2) bounds.Union(new Point(xy[i],xy[i+1]));
        }
        var coverage = $"板点横向位于画幅的 {bounds.Left/(detections.Width-1):P0}～{bounds.Right/(detections.Width-1):P0}，" +
            $"纵向 {bounds.Top/(detections.Height-1):P0}～{bounds.Bottom/(detections.Height-1):P0}。";
        return new(full, selected, coverage, EdgeDifference(full.Camera,reference), EdgeDifference(selected.Camera,reference));
    }

    // 对本程序估计的五项多项式模型，径向半径的导数为 1+3k1·s+5k2·s²+7k3·s³，s=r²。
    // 检查端点和驻点，覆盖整幅输出图到最远角的连续区间，不使用留出帧或作者参数选模型。
    internal static double MinimumRadialSlope(Camera camera)
    {
        var k = camera.K;
        var d = camera.D;
        double x = Math.Max(Math.Abs(k[2]), Math.Abs(camera.Width-1-k[2]))/k[0];
        double y = Math.Max(Math.Abs(k[5]), Math.Abs(camera.Height-1-k[5]))/k[4];
        double end = x*x + y*y;
        double Slope(double s) => 1+s*(3*d[0]+s*(5*d[1]+s*7*d[4]));
        double minimum = Math.Min(1, Slope(end));
        void Check(double s) { if (s > 0 && s < end) minimum = Math.Min(minimum, Slope(s)); }
        double a = 21*d[4], b = 10*d[1], c = 3*d[0];
        if (a == 0)
        {
            if (b != 0) Check(-c/b);
        }
        else if (b*b >= 4*a*c)
        {
            double root = Math.Sqrt(b*b-4*a*c);
            Check((-b+root)/(2*a));
            Check((-b-root)/(2*a));
        }
        return minimum;
    }

    // 与 undistort 使用各自 K 作为输出内参的方式一致。比较同一输出位置去原图哪里采样。
    private static double? EdgeDifference(Camera trial, Camera? reference)
    {
        if (reference == null) return null;
        Point? SourceAt(Camera c, double u, double v) => ProjectionSteps.FromCamera(
            new((u-c.K[2])/c.K[0], (v-c.K[5])/c.K[4], 1), c)?.Pixel;
        double sum = 0;
        for (int i = 0; i < 32; i++)
        {
            double t = i / 32.0;
            foreach (var (x,y) in new[] { (t,0.0), (1.0,t), (1-t,1.0), (0.0,1-t) })
            {
                double u = x*(trial.Width-1), v = y*(trial.Height-1);
                if (SourceAt(trial,u,v) is not {} a || SourceAt(reference,u,v) is not {} b) return null;
                sum += (a-b).LengthSquared;
            }
        }
        return Math.Sqrt(sum/128);
    }
}
