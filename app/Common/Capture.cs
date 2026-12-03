using System.Globalization;
using System.IO;

namespace HandEyes;

internal record CaptureProfile(string CameraId, string Lens, string Focus, int[]? Roi,
    string BaseId, string ToolId, double MaxSkewMs)
{
    internal void Validate()
    {
        if (!double.IsFinite(MaxSkewMs) || MaxSkewMs < 0)
            throw new InvalidDataException("同步时间容差须为非负毫秒数。");
        if (Roi != null && (Roi.Length != 4 || Roi[0] < 0 || Roi[1] < 0 || Roi[2] < 1 || Roi[3] < 1))
            throw new InvalidDataException("ROI 依次填写原传感器的 x、y、宽、高，单位 px。");
    }

    internal void CheckDimensions(int width, int height)
    {
        if (Roi is {} bounds && (bounds[2] != width || bounds[3] != height))
            throw new InvalidDataException("记录的 ROI 宽高与实际图像尺寸不同。请检查采集配置。");
    }
}

internal static class CapturePairing
{
    private static readonly string[] Names =
        ["image_trigger", "pose_trigger", "exposure_ms", "pose_ms"];

    internal static string[] Columns(string header, int poseColumns)
    {
        var names = header.Split(',', StringSplitOptions.TrimEntries);
        var optional = names.Skip(poseColumns).Select(s => s.ToLowerInvariant()).ToArray();
        if (names.Length < poseColumns || optional.Except(Names).Any() ||
            optional.Distinct().Count() != optional.Length)
            throw new InvalidDataException("位姿 CSV 列数与位姿格式或同步列模板不符。");
        return optional;
    }

    internal static string Check(string[] optional, string[] fields, double maxSkew)
    {
        int start = fields.Length - optional.Length;
        string Read(string name)
        {
            int index = Array.IndexOf(optional, name);
            return index < 0 ? "" : fields[start+index];
        }
        var image = Read("image_trigger");
        var pose = Read("pose_trigger");
        var exposure = Read("exposure_ms");
        var poseTime = Read("pose_ms");
        var reports = new List<string>();
        if (image.Length > 0 || pose.Length > 0)
        {
            if (image.Length == 0 || image != pose)
                throw new InvalidDataException("图像和位姿的触发号缺失或不一致，已排除。");
            reports.Add($"触发号一致 {image}");
        }
        if (exposure.Length > 0 || poseTime.Length > 0)
        {
            if (!decimal.TryParse(exposure, NumberStyles.Float, CultureInfo.InvariantCulture, out var a) ||
                !decimal.TryParse(poseTime, NumberStyles.Float, CultureInfo.InvariantCulture, out var b))
                throw new InvalidDataException("曝光和位姿记录须同时提供同一时基的毫秒数。");
            double skew = (double)Math.Abs(a-b);
            if (skew > maxSkew)
                throw new InvalidDataException($"时间差 {skew:G} ms 超过容差 {maxSkew:G} ms，已排除。");
            reports.Add($"同一时基 Δt {skew:G} ms");
        }
        return reports.Count == 0 ? "时间未核验" : string.Join(" · ", reports);
    }
}
