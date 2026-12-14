using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Interop;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Media.Media3D;
using Ellipse = System.Windows.Shapes.Ellipse;

namespace HandEyes;

public partial class MainWindow
{
    private static IEnumerable<T> Descendants<T>(DependencyObject parent) where T : DependencyObject
    {
        foreach (var child in LogicalTreeHelper.GetChildren(parent).OfType<DependencyObject>())
        {
            if (child is T match) yield return match;
            foreach (var nested in Descendants<T>(child)) yield return nested;
        }
    }

    internal async Task VerifyLearning(string folder)
    {
        Directory.CreateDirectory(folder);
        VerifyStartupBounds();
        VerifyMagnifiedPixels();
        var originalCamera = FormalCamera;
        SelfCheck.Require(Current == Lesson.Intrinsics, "样例应从第一步开始。");
        await Work(CheckImages);
        var quality = detections!.Quality;
        SelfCheck.Require(detections.Frames.All(frame => frame.Detected != null),"两套新默认样例应逐帧检出完整板点。");
        if (setup == Setup.EyeInHand)
            SelfCheck.Require(quality.Passed, "KUKA-1 样例应通过图像预检。");
        SelfCheck.Require(RunButton.IsEnabled && NextButton.IsEnabled &&
            Descendants<Button>(Inspector).Any(button => button.IsEnabled &&
                Equals(button.Content, originalCamera != null ? "用标定组重算" : "联合估计内参与畸变")),
            "样例应可进入内参估计。");
        await Work(EstimateCamera);
        SelfCheck.Require(intrinsicsFit != null &&
            ReferenceEquals(originalCamera ?? intrinsicsFit.Camera,FormalCamera),
            "估计结果的来源应与样例设置一致。");
        var training = detections.Training;
        SelectFrame(training[0]);
        comparison = 1;
        RefreshLesson();
        await PreviewReady();
        SelfCheck.Require(formalUndistorted != null, "已加载的正式内参应能生成去畸变预览。");
        var copy = Descendants<CopyText>(Inspector).First(t => t.Text.Length > 1);
        copy.Select(0,2);
        SelfCheck.Require(copy.IsReadOnly && copy.SelectedText.Length == 2, "检查结果文字应能选中。");
        copy.Select(0,0);
        UpdateLayout();
        Point cursor = new(90,60);
        var move = new Vector(18,-11);
        ZoomSceneAt(cursor,120);
        PanScene(move);
        SelfCheck.Require(coverageLayer != null &&
            (coverageLayer.RenderTransform.Transform(cursor) - (cursor + move)).Length < 1e-7 &&
            coverageZoom > 1, "覆盖图缩放锚点或平移量错误。");
        SceneResetClicked(this,new RoutedEventArgs());
        SelfCheck.Require(coverageZoom == 1 && coveragePan == default, "覆盖图未复位。");
        SavePreview(Path.Combine(folder,"camera.png"));

        Steps.SelectedIndex = (int)Lesson.Pnp;
        await Work(EnsurePnp);
        await PreviewReady();
        var frame = Selected ?? throw new InvalidDataException("没有选中的实拍帧。");
        SelfCheck.Require(frame.RotationVector?.Length == 3 && frame.Reprojected?.Length == frame.Detected?.Length &&
            frame.Reprojected != null, "缺少同一帧的 PnP 中间量。");
        VerifyProjection(frame, useRobotChain: false);
        var alternatives = Descendants<Button>(Inspector).Single(b => Equals(b.Content,"查看本帧两个候选"));
        alternatives.RaiseEvent(new RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent));
        SelfCheck.Require(Descendants<CopyText>(Inspector).Any(t => t.Text.Contains("候选 2 ·")),
            "实拍平面位姿双解诊断未显示两项残差。");
        var first = new Point(frame.Detected![0],frame.Detected[1]);
        UpdateLayout();
        Photo.Fit();
        var anchor = Photo.DisplayPosition(first);
        Photo.ScrollZoom(anchor,240);
        SelfCheck.Require((Photo.DisplayPosition(first)-anchor).Length < 1e-7, "滚轮缩放未锁定鼠标下的图像像素。");
        Photo.PanBy(new Vector(18,11));
        SelfCheck.Require((Photo.ImagePosition(Photo.DisplayPosition(first))-first).Length < 1e-7, "平移后像素映射不一致。");
        Photo.ActualPixels();
        SelfCheck.Require(Math.Abs(Photo.PixelScale-1) < 1e-8, "1:1 应为一个图像像素对应一个屏幕物理像素。");
        Photo.Fit();
        var second = new Point(frame.Detected[2],frame.Detected[3]);
        SelfCheck.Require(Photo.Pick(Photo.DisplayPosition(second)) && point == 1 && Photo.SelectedPoint == 1,
            "照片与点的命中测试坐标不一致。");
        double width = Width;
        Width = MinWidth;
        UpdateLayout();
        Photo.Fit();
        SelfCheck.Require((Photo.ImagePosition(Photo.DisplayPosition(second))-second).Length < 1e-7 &&
            Photo.Pick(Photo.DisplayPosition(second)) && Photo.SelectedPoint == 1,
            "缩小窗口后，图像与标记坐标必须继续一致。");
        Width = width;
        SavePreview(Path.Combine(folder,"pnp.png"));
        foreach (double dpi in new[] { 1.0, 1.25, 1.5 })
        {
            var view = new PhotoViewport();
            VisualTreeHelper.SetRootDpi(view, new DpiScale(dpi,dpi));
            view.ShowImage(photoBitmap);
            view.Measure(new Size(620,300));
            view.Arrange(new Rect(0,0,620,300));
            view.ActualPixels();
            SelfCheck.Require(Math.Abs(view.PixelScale-1) < 1e-8 &&
                (view.ImagePosition(view.DisplayPosition(second))-second).Length < 1e-7,
                $"{dpi:P0} DPI 下物理像素与图像坐标不一致。");
        }

        Steps.SelectedIndex = (int)Lesson.Robot;
        SelfCheck.Require(ReferenceEquals(frame,Selected) && point == 1 && frame.Frame.Input?.File.Length > 0,
            "切换步骤未保留实拍帧与板点，或缺少原始位姿记录。");
        fkDemo = true;
        RefreshLesson();
        var joint = Descendants<Slider>(Inspector)
            .First(s => s.Name == "TeachingJoint1");
        var poseBefore = LessonGeometry.ForwardKinematics(angles,toolOffset).BaseFromTool;
        joint.Value += 15;
        var poseAfter = LessonGeometry.ForwardKinematics(angles,toolOffset).BaseFromTool;
        SelfCheck.Require(Geometry.Difference(poseBefore,poseAfter).Mm > 0.01 && fkDetails!.Children.Count > 1,
            "关节滑块没有更新工具位姿和矩阵。");
        SavePreview(Path.Combine(folder,"robot.png"));

        Steps.SelectedIndex = (int)Lesson.HandEye;
        await Work(EnsureHandEye);
        var check = LessonGeometry.RotationCheck(handEye!.Extrinsic);
        SelfCheck.Require(Math.Abs(check.Determinant-1) < 1e-6 &&
            check.Orthogonality.Select((v,i) => Math.Abs(v-(i % 4 == 0 ? 1 : 0))).Max() < 1e-6,
            "手眼刚体矩阵检查失败。");
        transformPoint = true;
        RefreshLesson();
        SavePreview(Path.Combine(folder,"rigid.png"));

        Steps.SelectedIndex = (int)Lesson.Validation;
        await Work(_ => EnsureVerification());
        var heldOut = result!.Holdout.First();
        SelectFrame(heldOut);
        SelfCheck.Require(!reveal && PredictionLayer.IsChecked == true && DetectedLayer.IsEnabled == false &&
            Photo.SelectedPoint == 1, "留出帧未先显示独立预测，或板点选择丢失。");
        VerifyProjection(heldOut, useRobotChain: true);
        await PreviewReady();
        var scale = SceneProjection().Scale;
        Point origin = OriginOnScreen();
        ZoomSceneAt(cursor,120);
        PanScene(move);
        SelfCheck.Require((OriginOnScreen() - (cursor + (origin-cursor)*1.2 + move)).Length < 1e-6 &&
            SceneProjection().Scale > scale, "三维视图缩放锚点或平移量错误。");
        SceneResetClicked(this,new RoutedEventArgs());
        SelectFrame(result.Holdout.Skip(1).First());
        await PreviewReady();
        SelfCheck.Require(scale == SceneProjection().Scale && OriginOnScreen() == origin, "切换实拍帧后基座原点或比例发生变化。");
        SelectFrame(heldOut);
        await PreviewReady();
        SavePreview(Path.Combine(folder,"predict.png"));
        NextButton.RaiseEvent(new RoutedEventArgs(System.Windows.Controls.Primitives.ButtonBase.ClickEvent));
        SelfCheck.Require(reveal && DetectedLayer.IsChecked == true && PnpLayer.IsEnabled,
            "显示实测未揭示照片检测和 PnP 观测。");
        SelfCheck.Require(scale == SceneProjection().Scale && OriginOnScreen() == origin, "加入 PnP 板后基座原点或比例发生变化。");
        SavePreview(Path.Combine(folder,"compare.png"));
        var originalFit = handEye;
        var originalPrediction = heldOut.Predicted;
        InspectorTabs.SelectedIndex = 1;
        await Work(_ => CompareAccuracy(AccuracyTrial.FixedK3));
        SelfCheck.Require(accuracyResults[AccuracyTrial.FixedK3].CameraTrainingRms.HasValue,
            "带采集质量提示的样例应可运行固定 k3 对照。");
        await Work(_ => CompareAccuracy(AccuracyTrial.Horaud));

        foreach(var variant in new[]{AccuracyTrial.Tsai,AccuracyTrial.Andreff,AccuracyTrial.Daniilidis,AccuracyTrial.Robust})
        {
            await Work(_=>CompareAccuracy(variant));
            var experiment=accuracyResults[variant];
            SelfCheck.Require(experiment.Shared==result!.Holdout.Count() && double.IsFinite(experiment.Candidate.ChainPx),
                $"{variant} 验证样本不足。");
        }
        stability=(result!,await Task.Run(()=>Resample(result!,default)));
        SelfCheck.Require(stability.Value.Value.Rows.Length>0,"重采样诊断失败。");
        methodState=null;
        RefreshLesson();
        var solver = accuracyResults[AccuracyTrial.Horaud];
        SelfCheck.Require(solver.Shared > 0 && Math.Abs(solver.Baseline.PnpPx - solver.Candidate.PnpPx) < 1e-9
            && ReferenceEquals(originalFit, handEye)
            && ReferenceEquals(originalPrediction, heldOut.Predicted), "精度试验改变了正式标定结果。");
        SavePreview(Path.Combine(folder,"methods.png"));
        InspectorTabs.SelectedIndex = 0;
        File.WriteAllText(Path.Combine(folder,"learning.txt"),
            string.Join(Environment.NewLine, quality.Items.Select(i => $"{i.Name}：{i.Passed}，{i.Reading}")) + "\n" +
            $"Horaud（共同 {solver.Shared} 帧）{solver.Candidate}\n试算参考差 (mm, °) {solver.TrialReference}");
    }

    private static void VerifyMagnifiedPixels()
    {
        // 放大一条真实黑白边界，并从渲染结果回读像素；线性插值会在边界两侧产生灰色。
        var view = new PhotoViewport();
        VisualTreeHelper.SetRootDpi(view, new DpiScale(1,1));
        view.ShowImage(BitmapSource.Create(2,2,96,96,PixelFormats.Gray8,null,new byte[] {0,255,0,255},2));
        view.Measure(new Size(64,64));
        view.Arrange(new Rect(0,0,64,64));
        view.Fit();
        view.UpdateLayout();
        var rendered = new RenderTargetBitmap(64,64,96,96,PixelFormats.Pbgra32);
        rendered.Render(view);
        var scan = new byte[64*4];
        rendered.CopyPixels(new Int32Rect(0,32,64,1),scan,64*4,0);
        for (int x = 1; x < 63; x++)
            SelfCheck.Require(scan[4*x] == (x < 32 ? 0 : 255), "图像放大后出现插值过渡。");
    }

    private void VerifyStartupBounds()
    {
        var hwnd = new WindowInteropHelper(this).Handle;
        var monitor = NativeWindow.MonitorFromWindow(hwnd,NativeWindow.NearestMonitor);
        SelfCheck.Require(TryMonitorArea(monitor,out var work) &&
            NativeWindow.GetWindowRect(hwnd,out var window) && work.Contains(window),
            "启动窗口被工作区裁切。");
        var compact = new NativeWindow.Bounds(-1366,0,0,728);
        SelfCheck.Require(compact.Contains(StartupBounds(compact,1.25)), "副屏高 DPI 的启动位置超出工作区。");
    }

    private void VerifyProjection(Observation obs, bool useRobotChain)
    {
        var actualPixels = (useRobotChain ? obs.Predicted : obs.Reprojected)
            ?? throw new InvalidDataException("图上没有可验证的投影。");
        var board = data!.Board.Points;
        for (int i = 0; i < actualPixels.Length/2; i++)
        {
            var p = new Point3D(board[3*i],board[3*i+1],board[3*i+2]);
            var xyz = useRobotChain
                ? RobotProjectionChain.Follow(setup,obs.Frame.Robot,handEye!,p).CameraPoint
                : LessonGeometry.Transform(obs.CameraFromBoard!,p);
            var trace = ProjectionSteps.FromCamera(xyz,FormalCamera!)
                ?? throw new InvalidDataException("投影推导无法得到像素。");
            SelfCheck.Require((trace.Pixel-new Point(actualPixels[2*i],actualPixels[2*i+1])).Length < 1e-6,
                "界面展示的计算和 OpenCV 叠图坐标不一致。");
            var direct = new double[2];
            SelfCheck.Require(Native.he_project([xyz.X,xyz.Y,xyz.Z],1,Geometry.Identity(),FormalCamera!.K,
                FormalCamera.D,direct) == 1 && (trace.Pixel-new Point(direct[0],direct[1])).Length < 1e-6,
                "相机坐标用零旋转、零平移直接投影应与板点整链投影相同。");
        }
    }

    private Point OriginOnScreen()
    {
        UpdateLayout();
        var dot = Scene.Children.OfType<Ellipse>().Single(e => Equals(e.Tag,"坐标原点"));
        return new(Canvas.GetLeft(dot)+dot.Width/2,Canvas.GetTop(dot)+dot.Height/2);
    }
}
