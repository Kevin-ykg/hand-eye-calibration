using System.Windows;
using System.Windows.Input;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using System.Windows.Shapes;

namespace HandEyes;

public partial class MainWindow
{
    private record SceneAxes(string Label, double[] BaseFromFrame, bool Highlight = false, Brush? Accent = null);
    private Dataset? extentDataset;
    private HandEyeFit? extentFit;
    private bool extentObserved;
    private Point3D[] basePositions = [new(0,0,0)];
    private Point3D[] cameraPositions = [new(0,0,0)];
    private static readonly Point3D[] TeachingExtent =
        (from x in new[] { -900,900 }
         from y in new[] { -900,900 }
         from z in new[] { -520,950 }
         select new Point3D(x,y,z)).ToArray();
    private double sceneZoom = 1;
    private double coverageZoom = 1;
    private Vector scenePan, coveragePan;
    private Canvas? coverageLayer;
    private MouseButton? dragButton;
    private bool panGesture;

    private void RefreshSceneVisibility()
    {
        bool validation = Current == Lesson.Validation && result != null;
        ShowChart.Visibility = validation ? Visibility.Visible : Visibility.Collapsed;
        ShowChart.IsChecked = validation && chartVisible;
        Scene.Visibility = validation && chartVisible ? Visibility.Collapsed : Visibility.Visible;
        Chart.Visibility = validation && chartVisible ? Visibility.Visible : Visibility.Collapsed;
        Metric.Visibility=validation ? Visibility.Visible : Visibility.Collapsed;
        bool cameraChart=Current==Lesson.Intrinsics && cameraReview!=null;
        Analysis.Visibility=cameraChart ? Visibility.Visible : Visibility.Collapsed;
        Heat.Visibility=Current==Lesson.Intrinsics && (!cameraChart || Analysis.SelectedIndex==0) ? Visibility.Visible : Visibility.Collapsed;
        FrameTable.Columns[5].Visibility=validation ? Visibility.Collapsed : Visibility.Visible;
        FrameTable.Columns[4].Visibility=FrameTable.Columns[2].Visibility = FrameTable.Columns[3].Visibility =
            validation && reveal ? Visibility.Visible : Visibility.Collapsed;
        ResetSceneView.Visibility = ShowChart.IsChecked != true
            ? Visibility.Visible : Visibility.Collapsed;
        SceneTitle.Text = ShowChart.IsChecked == true ? "验证误差"
            : Current == Lesson.Intrinsics ? "标定组的角点覆盖 · 当前帧用蓝点标记"
            : IsCameraReference() ? "相机参照 · 固定相机原点"
            : Current == Lesson.Validation && reveal ? "基座参照 · 橙色预测板 / 蓝色 PnP 板"
            : Current == Lesson.Robot && fkDemo ? "基座参照 · UR5 教学连杆"
            : "基座参照 · 切换帧时保持原点和比例";
        Scene.ToolTip = SceneTitle.ToolTip = Current == Lesson.Intrinsics
            ? "拖动平移 · 滚轮以鼠标位置缩放 · 双击复位"
            : "左键旋转 · 右键或 Shift + 左键平移 · 滚轮以鼠标位置缩放 · 双击复位。X 红、Y 绿、Z 蓝。";
        if(cameraChart && Analysis.SelectedIndex>0)
            SceneTitle.Text=Analysis.SelectedIndex==1?"重投影 RMS (px)":"理想位置 → 畸变位置";
        RenderScene();
        RenderChart();
    }

    private void SceneResized(object sender, SizeChangedEventArgs e) => RenderScene();

    private void SceneResetClicked(object sender, RoutedEventArgs e)
    {
        if (Current == Lesson.Intrinsics) { coverageZoom = 1; coveragePan = default; }
        else { (yaw,pitch) = (-.65,.62); sceneZoom = 1; scenePan = default; }
        RenderScene();
    }

    private void SceneWheel(object sender, MouseWheelEventArgs e)
    {
        ZoomSceneAt(e.GetPosition(Scene), e.Delta);
        e.Handled = true;
    }

    private Point CoverageCenter => new(Scene.ActualWidth / 2, Scene.ActualHeight / 2);

    private void ZoomSceneAt(Point cursor, int delta)
    {
        double factor = Math.Pow(1.2, delta / 120.0);
        if (Current == Lesson.Intrinsics)
        {
            double next = Math.Clamp(coverageZoom * factor, .25, 16);
            coveragePan += (cursor - (CoverageCenter + coveragePan)) * (1 - next / coverageZoom);
            coverageZoom = next;
            UpdateCoverageTransform();
        }
        else
        {
            double next = Math.Clamp(sceneZoom * factor, .25, 12);
            scenePan += (cursor - SceneProjection().Anchor) * (1 - next / sceneZoom);
            sceneZoom = next;
            RenderScene();
        }
    }

    private void PanScene(Vector move)
    {
        if (Current == Lesson.Intrinsics) { coveragePan += move; UpdateCoverageTransform(); }
        else { scenePan += move; RenderScene(); }
    }

    // 覆盖图仅更新显示矩阵，拖动不会重复创建几千个检测点。
    private void UpdateCoverageTransform()
    {
        if (coverageLayer == null) return;
        var center = CoverageCenter;
        coverageLayer.RenderTransform = new MatrixTransform(coverageZoom, 0, 0, coverageZoom,
            center.X * (1 - coverageZoom) + coveragePan.X, center.Y * (1 - coverageZoom) + coveragePan.Y);
    }

    private void SceneDown(object sender, MouseButtonEventArgs e)
    {
        if (e.ChangedButton is not (MouseButton.Left or MouseButton.Right)) return;
        if (e.ClickCount == 2 && e.ChangedButton == MouseButton.Left)
        { SceneResetClicked(sender,e); e.Handled = true; return; }
        dragButton = e.ChangedButton;
        panGesture = Current == Lesson.Intrinsics || dragButton == MouseButton.Right ||
            Keyboard.Modifiers.HasFlag(ModifierKeys.Shift);
        lastDrag = e.GetPosition(Scene);
        Scene.CaptureMouse();
        Scene.Cursor = panGesture ? Cursors.SizeAll : Cursors.Hand;
        e.Handled = true;
    }

    private void SceneMove(object sender, MouseEventArgs e)
    {
        if (lastDrag is not {} previous || !Scene.IsMouseCaptured) return;
        var next = e.GetPosition(Scene);
        if (panGesture) PanScene(next - previous);
        else
        {
            yaw += (next.X-previous.X)*.012;
            pitch = Math.Clamp(pitch+(next.Y-previous.Y)*.012,-1.5,1.5);
            RenderScene();
        }
        lastDrag = next;
    }

    private void SceneUp(object sender, MouseButtonEventArgs e)
    {
        if (e.ChangedButton != dragButton) return;
        Scene.ReleaseMouseCapture();
        e.Handled = true;
    }

    private void SceneCaptureLost(object sender, MouseEventArgs e)
    {
        dragButton = null;
        lastDrag = null;
        Scene.Cursor = null;
    }

    private bool IsCameraReference()
    {
        if (handEye != null || Selected is not { CameraFromBoard: not null } obs) return false;
        if (Current == Lesson.Pnp) return true;
        if (Current != Lesson.HandEye) return false;
        var matrices = HandEyeMatrices(obs);
        return matrixChoice < matrices.Count && matrices[matrixChoice].From == "PnP 板";
    }

    private IReadOnlyList<Point3D> ScenePositions()
    {
        // 定标范围来自整组数据。切换单帧与叠图时不重新居中，也不改变比例。
        if (!ReferenceEquals(extentDataset,data) || !ReferenceEquals(extentFit,handEye) || extentObserved != observed)
        {
            (extentDataset,extentFit,extentObserved) = (data,handEye,observed);
            var bases = new List<Point3D> { new(0,0,0) };
            var cameras = new List<Point3D> { new(0,0,0) };
            static Point3D Offset(double[] pose) => new(pose[3],pose[7],pose[11]);
            foreach (var frame in data?.Frames ?? [])
            {
                if (frame.BaseFromEnd is not {} baseFromEnd) continue;
                bases.Add(Offset(baseFromEnd));
                if (data?.ToolFrames?.FlangeFromTool is {} offset)
                    bases.Add(Offset(Geometry.Multiply(baseFromEnd,offset)));
                if (handEye is not {} fit) continue;
                bool onHand = setup == Setup.EyeInHand;
                var camera = onHand ? Geometry.Multiply(baseFromEnd,fit.Extrinsic) : fit.Extrinsic;
                var board = onHand ? fit.BoardMount : Geometry.Multiply(baseFromEnd,fit.BoardMount);
                bases.Add(Offset(camera));
                bases.Add(Offset(board));
            }
            foreach (var observation in detections?.Frames ?? [])
            {
                if (observation.CameraFromBoard is not {} board) continue;
                cameras.Add(Offset(board));
                if (handEye is not {} fit) continue;
                var camera = setup == Setup.EyeInHand
                    ? Geometry.Multiply(observation.Frame.Robot,fit.Extrinsic) : fit.Extrinsic;
                bases.Add(Offset(Geometry.Multiply(camera,board)));
            }
            basePositions = bases.ToArray();
            cameraPositions = cameras.ToArray();
        }
        if (Current == Lesson.Robot && fkDemo) return TeachingExtent;
        return IsCameraReference() ? cameraPositions : basePositions;
    }

    private void RenderScene()
    {
        if (Scene == null || Scene.Visibility==Visibility.Collapsed) return;
        Scene.Children.Clear();
        coverageLayer = null;
        if (Scene.ActualWidth < 80 || Scene.ActualHeight < 70) return;
        if (Current == Lesson.Intrinsics)
        {
            if(cameraReview!=null && Analysis.SelectedIndex>0)DrawCameraAnalysis(cameraReview.Selected);
            else DrawCameraCoverage();
            return;
        }
        var systems = new List<SceneAxes>();
        List<double[]> links = [];
        Point3D? demoPoint = null;
        if (Current == Lesson.Robot && fkDemo)
        {
            var chain = LessonGeometry.ForwardKinematics(angles,toolOffset);
            links = chain.Cumulative.Append(chain.BaseFromTool).ToList();
            systems.Add(new("基座", links[0]));
            if (linkChoice < 6)
                systems.Add(new($"关节 {linkChoice+1}", links[linkChoice+1], true));
            systems.Add(new("法兰", links[6], linkChoice == 6));
            systems.Add(new("工具", links[7], linkChoice == 6, Brushes.Teal));
        }
        else if (Selected is {} obs && obs.Frame.BaseFromEnd is {} baseFromRobot)
        {
            var matrices = Current == Lesson.HandEye ? HandEyeMatrices(obs) : [];
            var selected = matrices.Count > matrixChoice ? matrices[matrixChoice] : null;
            bool Highlight(string name) => selected != null && (selected.From == name || selected.To == name);
            var endName = data!.EndName;
            systems.Add(new("基座",Geometry.Identity(),Highlight("基座")));
            systems.Add(new(endName,baseFromRobot,Highlight(endName)));
            if (data.ToolFrames?.FlangeFromTool is {} offset)
                systems.Add(new("TCP",Geometry.Multiply(baseFromRobot,offset),Highlight("TCP"),Brushes.Teal));
            if (handEye is {} fit)
            {
                bool onHand = setup == Setup.EyeInHand;
                var camera = onHand ? Geometry.Multiply(baseFromRobot,fit.Extrinsic) : fit.Extrinsic;
                systems.Add(new("相机",camera,Highlight("相机")));
                if (Current == Lesson.HandEye && Highlight("固定板"))
                    systems.Add(new("固定板",onHand ? fit.BoardMount : Geometry.Multiply(baseFromRobot,fit.BoardMount),Highlight("固定板")));
                if (Current == Lesson.Validation && obs.PredictedPose is {} predicted)
                    systems.Add(new("预测板",Geometry.Multiply(camera,predicted),true,Brushes.DarkOrange));
                bool showBoard = Current == Lesson.Pnp || Current == Lesson.Validation && reveal || Highlight("PnP 板");
                if (showBoard && obs.CameraFromBoard is {} measured)
                    systems.Add(new("PnP 板",Geometry.Multiply(camera,measured),Highlight("PnP 板"),Brushes.RoyalBlue));
            }
            else if (obs.CameraFromBoard is {} board)
            {
                // 未求手眼时相机和机器人尚无共同坐标系，PnP 步骤以相机原点显示板位姿。
                if (IsCameraReference())
                {
                    systems.Clear();
                    systems.Add(new("相机",Geometry.Identity(),Highlight("相机")));
                    systems.Add(new("PnP 板",board,Highlight("PnP 板"),Brushes.RoyalBlue));
                }
            }
            if (selected != null && transformPoint)
            {
                var target = systems.FirstOrDefault(s => s.Label == selected.To);
                if (target != null)
                    demoPoint = LessonGeometry.Transform(target.BaseFromFrame,
                        LessonGeometry.Transform(selected.Matrix,new(0,0,100)));
            }
        }

        if (systems.Count == 0)
        {
            AddText(Scene,"选择实拍帧后查看坐标轴",new(14,11));
            return;
        }
        var view = SceneProjection();
        Point Project(Point3D p) => view.Anchor + ProjectMillimetres(p)*view.Scale;
        if (!IsCameraReference()) DrawBaseGrid(view.GridStep,Project);
        double gauge = 25/view.Scale;

        var projected = systems.Select(axis =>
        {
            double[] m = axis.BaseFromFrame;
            Point from = Project(new(m[3],m[7],m[11]));
            var ends = Enumerable.Range(0,3).Select(i =>
                Project(new(m[3]+gauge*m[i],m[7]+gauge*m[4+i],m[11]+gauge*m[8+i]))).ToArray();
            return (axis, From:from, Ends:ends);
        }).ToArray();
        var joints = links.Select(m => Project(new(m[3],m[7],m[11]))).ToArray();
        Point? marker = demoPoint is {} p ? Project(p) : null;
        for (int i = 1; i < joints.Length; i++)
        {
            bool chosen = linkChoice + 1 == i;
            AddLine(Scene, joints[i-1],joints[i], chosen ? Brushes.Teal : Brushes.SlateGray, chosen ? 6 : 4);
        }
        foreach (Point p2 in joints) Dot(p2,Brushes.DarkSlateGray,3);
        Brush[] colors = [Brushes.Crimson,Brushes.SeaGreen,Brushes.RoyalBlue];
        var prediction = projected.FirstOrDefault(s => s.axis.Label == "预测板");
        var measurement = projected.FirstOrDefault(s => s.axis.Label == "PnP 板");
        if (Current == Lesson.Validation && reveal && prediction.axis != null && measurement.axis != null)
            AddLine(Scene,prediction.From,measurement.From,Brushes.DarkOrange,2,true);
        var labelBounds = new List<Rect>();
        foreach (var (axis, from, ends) in projected.OrderBy(s => s.axis.Highlight))
        {
            var start = from;
            bool reference = axis.Label == "基座" || IsCameraReference() && axis.Label == "相机";
            for (int i=0;i<3;i++)
                AddLine(Scene,start,ends[i],colors[i],reference || axis.Highlight ? 3 : 1.5,
                    axis.Label == "PnP 板" && Current == Lesson.Validation);
            if (reference)
            {
                Dot(start,Brushes.DarkSlateGray,3.5).Tag = "坐标原点";
                for (int i = 0; i < 3; i++)
                    AddText(Scene,"XYZ"[i].ToString(),ends[i]+new Vector(2,-9),colors[i]);
            }
            else if (axis.Accent != null || axis.Highlight) Dot(start,axis.Accent ?? Brushes.Teal,3.5);
            double labelY = axis.Label == "预测板" ? -21 : 4;
            double labelWidth = axis.Label.Length*10+8;
            var bounds = new Rect(Math.Clamp(start.X+5, 0, Math.Max(0,Scene.ActualWidth-labelWidth)),
                Math.Clamp(start.Y+labelY,0,Scene.ActualHeight-16),labelWidth,16);
            while (labelBounds.Any(b => b.IntersectsWith(bounds)) && bounds.Bottom+17 < Scene.ActualHeight)
                bounds.Offset(0,17);
            labelBounds.Add(bounds);
            AddText(Scene,axis.Label,bounds.TopLeft,axis.Accent ?? (axis.Highlight ? Brushes.Teal : null));
        }
        if (marker is {} dot)
        {
            Dot(dot,Brushes.Teal,4.5);
            AddText(Scene,"变换后的点",dot+new Vector(6,-13),Brushes.Teal);
        }
    }

    private Vector ProjectMillimetres(Point3D p) => new(
        Math.Cos(yaw)*p.X-Math.Sin(yaw)*p.Y,
        -Math.Cos(pitch)*p.Z+Math.Sin(pitch)*(Math.Sin(yaw)*p.X+Math.Cos(yaw)*p.Y));

    private (Point Anchor, double Scale, double GridStep) SceneProjection()
    {
        var points = ScenePositions().Select(ProjectMillimetres).ToArray();
        double minX = points.Min(p => p.X), maxX = points.Max(p => p.X);
        double minY = points.Min(p => p.Y), maxY = points.Max(p => p.Y);
        double width = Math.Max(180,maxX-minX), height = Math.Max(180,maxY-minY);
        double scale = Math.Min(Math.Max(1,Scene.ActualWidth-80)/width,Math.Max(1,Scene.ActualHeight-62)/height);
        // 批量边界确保换帧时基准不跳动，鼠标视图变换仅改变绘图位置。
        var anchor = new Point(Scene.ActualWidth/2-(minX+maxX)*scale/2,
            Scene.ActualHeight/2-(minY+maxY)*scale/2);
        double length = Math.Max(width,height);
        double gridStep = length < 450 ? 100 : length < 1350 ? 250 : length < 2800 ? 500 : 1000;
        return (anchor + scenePan,scale*sceneZoom,gridStep);
    }

    private void DrawBaseGrid(double step, Func<Point3D,Point> project)
    {
        double extent = 2*step;
        for (int i = -2; i <= 2; i++)
        {
            double offset = i*step;
            Brush brush = i == 0 ? Brushes.LightSlateGray : Brushes.LightSteelBlue;
            AddLine(Scene,project(new(offset,-extent,0)),project(new(offset,extent,0)),brush,1);
            AddLine(Scene,project(new(-extent,offset,0)),project(new(extent,offset,0)),brush,1);
        }
        AddText(Scene,$"基座 XY 平面 · 网格 {step:G} mm",new(10,Scene.ActualHeight-17));
    }

    private (Detections Source,double Scale,bool Heat,DrawingGroup Drawing)? coverageCache;
    private bool heatMap;
    private void DrawCameraAnalysis(IntrinsicsFit fit)
    {
        if(Analysis.SelectedIndex==1)
        {
            double step=(Scene.ActualWidth-38)/fit.FrameRms.Count;
            double maximum=Math.Max(.001,fit.FrameRms.Values.Max());
            int i=0;
            AddText(Scene,$"{maximum:F2}",new(0,1));
            foreach(var f in detections!.Training)
            {
                if(!fit.FrameRms.TryGetValue(f.Frame.Id,out var rms))continue;
                double h=Math.Max(1,rms/maximum*(Scene.ActualHeight-30));
                var bar=new Rectangle { Width=Math.Max(1,step-2),Height=h,Fill=Selected==f?Brushes.DarkOrange:Tea,
                    ToolTip=$"{f.Frame.Id}   {rms:F4} px",Cursor=Cursors.Hand };
                bar.MouseLeftButtonDown+=(_,e)=>{e.Handled=true;SelectFrame(f);};
                Canvas.SetLeft(bar,34+step*i);Canvas.SetTop(bar,Scene.ActualHeight-22-h);
                Scene.Children.Add(bar);
                if(step>f.Frame.Id.Length*8+5) AddText(Scene,f.Frame.Id,new(34+i*step,Scene.ActualHeight-20));
                i++;
            }
            return;
        }

        // 使用原始内参将归一化射线重新投影，显示从理想像素到原图的位移。
        var c=fit.Camera;
        double scale=Math.Min((Scene.ActualWidth-28)/c.Width,(Scene.ActualHeight-36)/c.Height);
        var start=new Point((Scene.ActualWidth-c.Width*scale)/2,8);
        double max=0;
        for(int i=0;i<=16;i++)
            for(int j=0;j<=10;j++)
            {
                var uv=new Point(i*(c.Width-1)/16d,j*(c.Height-1)/10d);
                var p=ProjectionSteps.FromCamera(new((uv.X-c.K[2])/c.K[0],(uv.Y-c.K[5])/c.K[4],1),c);
                if(p==null)continue;
                var v=p.Pixel-uv;
                max=Math.Max(max,v.Length);
                var a=start+(Vector)uv*scale;
                var b=a+v*scale;
                AddLine(Scene,a,b,Tea,1.4);
                Dot(b,Brushes.DarkOrange,1.5);
            }
        AddText(Scene,$"采样最大位移 {max:F2} px · 橙点为原图位置",new(9,Scene.ActualHeight-20));
    }

    private void DrawCameraCoverage()
    {
        if (detections is not {} captured || captured.Training is not { Length: > 0 } training ||
            captured.Width == 0 || captured.Height == 0)
        {
            AddText(Scene,"检测标定板后显示采样点覆盖。",new(14,11));
            return;
        }
        double scale = Math.Min((Scene.ActualWidth-34)/captured.Width,(Scene.ActualHeight-29)/captured.Height);
        var origin = new Point((Scene.ActualWidth-captured.Width*scale)/2,8);
        var field = new Rectangle { Width=captured.Width*scale, Height=captured.Height*scale,
            Fill=Brushes.White,Stroke=Brushes.LightSlateGray,StrokeThickness=1 };
        System.Windows.Controls.Canvas.SetLeft(field,origin.X);
        System.Windows.Controls.Canvas.SetTop(field,origin.Y);
        var layer = new Canvas { IsHitTestVisible = false };
        coverageLayer = layer;
        layer.Children.Add(field);
        Scene.Children.Add(layer);
        // 整批观测绘入冻结的绘图组，切帧只重画选中层，避免创建数千个控件。
        void Draw(DrawingContext dc,double[] xy,Brush brush,double radius)
        {
            for(int i=0;i<xy.Length;i+=2)
                dc.DrawEllipse(brush,null,new(xy[i]*scale,xy[i+1]*scale),radius,radius);
        }
        if(coverageCache is not {} cached || cached.Source!=captured || cached.Scale!=scale || cached.Heat!=heatMap)
        {
            var background=new DrawingGroup();
            using(var dc=background.Open())
            {
                if(!heatMap)
                    foreach(var frame in training) Draw(dc,frame.Detected!,Brushes.LightSeaGreen,1);
                else
                {
                    int[] density=new int[12*8];
                    foreach(var frame in training)
                    {
                        var xy=frame.Detected!;
                        for(int i=0;i<xy.Length;i+=2)
                            density[Math.Clamp((int)(xy[i]*12/captured.Width),0,11)+12*Math.Clamp((int)(xy[i+1]*8/captured.Height),0,7)]++;
                    }
                    double dx=field.Width/12,dy=field.Height/8,max=density.Max();
                    for(int i=0;i<density.Length;i++)
                        dc.DrawRectangle(new SolidColorBrush(Color.FromArgb((byte)(230*Math.Sqrt(density[i]/max)),0,133,134)),null,
                            new Rect(i%12*dx,i/12*dy,dx,dy));
                }
            }
            background.Freeze();
            coverageCache=(captured,scale,heatMap,background);
        }
        var drawing = new DrawingGroup();
        using(var dc=drawing.Open())
        {
            dc.PushClip(new RectangleGeometry(new Rect(0,0,field.Width,field.Height)));
            dc.DrawRectangle(Brushes.White,null,new Rect(0,0,field.Width,field.Height));
            dc.DrawDrawing(coverageCache.Value.Drawing);
            if(Selected is { HeldOut:false,Excluded:false,Detected:{} points }) Draw(dc,points,Brushes.RoyalBlue,1.65);
            dc.Pop();
        }
        drawing.Freeze();
        var image=new Image { Source=new DrawingImage(drawing), Width=field.Width,Height=field.Height };
        Canvas.SetLeft(image,origin.X); Canvas.SetTop(image,origin.Y);
        layer.Children.Add(image);
        UpdateCoverageTransform();
        AddText(Scene,$"{training.Length} 张有效标定图 · 拖动平移 · 滚轮缩放" + (heatMap ? " · 深色较密" : ""),new(8,Scene.ActualHeight-18));
    }

    private Ellipse Dot(Point point, Brush fill, double radius, Canvas? layer = null)
    {
        var dot = new Ellipse { Width = radius*2,Height = radius*2,Fill = fill };
        System.Windows.Controls.Canvas.SetLeft(dot,point.X-radius);
        System.Windows.Controls.Canvas.SetTop(dot,point.Y-radius);
        (layer ?? Scene).Children.Add(dot);
        return dot;
    }
}
