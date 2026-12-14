
using System.IO;
using System.Windows.Media;
using System.Windows.Media.Imaging;

namespace HandEyes;

public partial class MainWindow
{
    // UI 线程持有选择状态。后台任务只读取冻结的图像，过期结果不允许回写。
    private bool decoding;
    private int imageGeneration, correctionGeneration;
    private readonly SemaphoreSlim decodeGate = new(2), correctGate = new(1);
    private Task decodeTask = Task.CompletedTask, correctTask = Task.CompletedTask;
    private (Camera Formal, Camera? Trial)? correctionKey;
    private readonly Dictionary<string, Task<BitmapSource?>> pendingPhotos = new();
    private WriteableBitmap? correctedView, trialView;

    internal async Task PreviewReady()
    {
        await decodeTask;
        await correctTask;
        UpdateLayout();
    }

    private void ClearPreviews()
    {
        decoding = false;
        imageGeneration++;
        pendingPhotos.Clear();
        correctedView = trialView = null;
        photoBitmap = null;
        photoPath = null;
        coverageCache = null;
        ResetComparisonCache();
        Photo.Compare(null, null);
        Photo.ShowImage(null);
    }

    private async Task<BitmapSource?> Decode(string path, int generation)
    {
        await decodeGate.WaitAsync();
        try
        {
            if (generation != imageGeneration) return null;
            return await Task.Run(() => Datasets.Image(path));
        }
        catch (Exception e) when (e is IOException or NotSupportedException or FileFormatException or UnauthorizedAccessException or ArgumentException)
        { return null; }
        finally { decodeGate.Release(); }
    }

    private void RequestImage(string? path)
    {
        Task<BitmapSource?>? prefetched = null;
        if (path == null || !pendingPhotos.Remove(path, out prefetched)) pendingPhotos.Clear();
        int version = ++imageGeneration;
        photoPath = path;
        photoBitmap = null;
        ResetComparisonCache();
        Photo.Compare(null, null);
        Photo.ShowImage(null);
        decoding = path != null;
        PreviewInfo.Text = decoding ? "读取图像…" : "无匹配帧";
        Photo.EmptyMessage = PreviewInfo.Text;
        decodeTask = Load();
        async Task Load()
        {
            if (path == null) return;
            await Task.Yield();
            var bitmap = prefetched == null ? null : await prefetched;
            if (version != imageGeneration) return;
            bitmap ??= await Decode(path, version);
            if (version != imageGeneration) return;
            decoding = false;
            photoBitmap = bitmap;
            Photo.EmptyMessage = bitmap == null ? "图像无法读取，请检查文件路径与格式。" : "";
            Photo.ShowImage(bitmap);
            if (Current == Lesson.Intrinsics && data?.ImagesOnly == false && cameraPanelReady)
            {
                PreviewInfo.Text = $"帧 {Selected?.Frame.Id} · {(bitmap == null ? "图像无法读取" : Selected?.Status)}";
                PreviewInfo.ToolTip = path;
                UpdateFrameDetails();
                RenderOverlays();
                RenderScene();
            }
            else RefreshLesson();
            // 在本次可见序列内预取，校正对照限制为一帧。大图保留当前帧即可。
            int index = FrameTable.SelectedIndex;
            long area = (long)(bitmap?.PixelWidth ?? 0) * (bitmap?.PixelHeight ?? 0);
            int depth = area is 0 or > 4000000 ? 0 : comparison == 0 && area <= 2500000 ? 2 : 1;
            var paths = new List<string>(depth);
            for (int j = 1; index >= 0 && j <= depth && index + j < FrameTable.Items.Count; j++)
                if (FrameTable.Items[index + j] is Observation next) paths.Add(next.Frame.Image);
            foreach (var old in pendingPhotos.Keys.Except(paths).ToArray()) pendingPhotos.Remove(old);
            foreach (var future in paths)
                if (!pendingPhotos.ContainsKey(future)) pendingPhotos.Add(future, Decode(future, version));
        }
    }

    private bool PrepareComparison(Camera camera)
    {
        var trial = comparison >= 2 && cameraReview is { } review ?
            (ShowingOriginalFit ? review.FiveTerms : review.Selected).Camera : null;
        if (correctionKey == (camera, trial)) return formalUndistorted != null && (trial == null || trialUndistorted != null);
        correctionKey = (camera, trial);
        var source = photoBitmap!;
        int version = ++correctionGeneration;
        correctTask = Correct();
        return false;

        async Task Correct()
        {
            await correctGate.WaitAsync();
            try
            {
                if (version != correctionGeneration) return;
                var formal = formalCacheCamera == camera ? formalUndistorted : null;
                var alternative = trialCacheCamera == trial ? trialUndistorted : null;
                if (formal == null)
                {
                    await Task.Run(() => Undistort(source, camera));
                    if (version != correctionGeneration) return;
                    formal = Publish(camera, ref correctedView);
                }
                if (trial != null && alternative == null)
                {
                    await Task.Run(() => Undistort(source, trial));
                    if (version != correctionGeneration) return;
                    alternative = Publish(trial, ref trialView);
                }
                if (version != correctionGeneration) return;
                (formalCacheCamera, formalUndistorted) = (camera, formal);
                (trialCacheCamera, trialUndistorted) = (trial, alternative);
                RenderOverlays();
            }
            catch (Exception e)
            {
                if (version == correctionGeneration) { correctionKey = null; Status.Text = "校正失败 · " + e.Message; }
            }
            finally
            {
                if (raw.Length > 16 * 1024 * 1024) { raw = []; corrected = []; }
                correctGate.Release();
            }
        }
    }

    // 校正任务由 correctGate 串行调度，限定一个输入和一个输出，避免各线程池重复保留大数组。
    private byte[] raw = [], corrected = [];
    private void Undistort(BitmapSource source, Camera camera)
    {
        if (source.PixelWidth != camera.Width || source.PixelHeight != camera.Height)
            throw new InvalidDataException("图像与相机尺寸不匹配。");
        var bgra = new FormatConvertedBitmap(source, PixelFormats.Bgra32, null, 0);
        int stride = checked(camera.Width * 4), size = checked(stride * camera.Height);
        if (raw.Length != size) raw = new byte[size];
        if (corrected.Length != size) corrected = new byte[size];
        bgra.CopyPixels(raw, stride, 0);
        if (Native.he_undistort(raw, camera.Width, camera.Height, camera.K, camera.D, corrected) != 1)
            throw new InvalidDataException("无法生成去畸变图。");
    }

    // 只在 UI 线程发布最新一帧。复用 WPF 显示表面，减少连续校正时的原生图像分配。
    private BitmapSource Publish(Camera camera, ref WriteableBitmap? view)
    {
        int w = camera.Width, h = camera.Height;
        if (view == null || view.PixelWidth != w || view.PixelHeight != h)
            view = new WriteableBitmap(w, h, 96, 96, PixelFormats.Bgra32, null);
        // 渲染线程尚未归还表面时使用独立快照，绝不在界面线程等待上一帧。
        if (!view.TryLock(new System.Windows.Duration(TimeSpan.Zero)))
        {
            var snapshot = BitmapSource.Create(w, h, 96, 96, PixelFormats.Bgra32, null, corrected, w * 4);
            snapshot.Freeze();
            return snapshot;
        }
        try { view.WritePixels(new System.Windows.Int32Rect(0, 0, w, h), corrected, w * 4, 0); }
        finally { view.Unlock(); }
        return view;
    }
}
