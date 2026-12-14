using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Input;
using System.Windows.Media.Media3D;
using System.Windows.Threading;

namespace HandEyes;

internal sealed partial class WorkcellWindow
{
    private readonly Viewport3D viewport = new() { ClipToBounds = true, MinHeight = 110 };
    private readonly Model3DGroup sceneModels = new();
    private readonly PerspectiveCamera viewCamera = new() { FieldOfView = 50 };
    private readonly Slider timeline = new() { Minimum = 0, IsSnapToTickEnabled = true, TickFrequency = 1 };
    private readonly Slider azimuth = new() { Minimum = -180, Maximum = 180, Value = -125, Width = 110 };
    private readonly Slider elevation = new() { Minimum = 0, Maximum = 89.9, Value = 35, Width = 110 };
    private readonly Slider zoom = new() { Minimum = .55, Maximum = 2.8, Value = 1, Width = 85 };
    private readonly DispatcherTimer playback = new() { Interval = TimeSpan.FromMilliseconds(30) };
    private readonly CopyText playbackStatus = Readout(), motionFrameText = Readout();
    private readonly ComboBox motionMode = Choices("夹爪路径预览","教学 UR5 整臂");
    private readonly ComboBox axesView = Choices("抓取与路径","相机与工件","工具与法兰");
    private readonly Expander armOptions = new() { Header = "UR5 起始关节与障碍物", Visibility = Visibility.Collapsed };
    private readonly TextBox startJoints = new() { Text = "0 -80 95 65 75 0" };
    private readonly TextBox obstacles = new();
    private MotionResult? motion;
    private Point3D viewFocus = new(-220,-65,180);
    private double viewDistance = 1650;
    private SceneBox[] motionBoxes = [];

    private UIElement MotionView()
    {
        var layout = new DockPanel { Margin = new Thickness(10) };
        var top = new StackPanel();
        var options = new StackPanel { Margin = new Thickness(8) };
        Add(options,"起始六轴角度 (°)",startJoints);
        Add(options,"障碍物范围 (mm)",obstacles,2);
        options.Children.Add(Caption("每行写 名称 xmin ymin zmin xmax ymax zmax。坐标以 UR5 教学基座为参考。"));
        armOptions.Content = options;
        top.Children.Add(Row(Caption("显示方式"),motionMode,Button("播放",() =>
        {
            if (motion is not { Frames.Count: > 0 }) throw new InvalidDataException("请先计算抓取并生成轨迹。");
            if (timeline.Value >= timeline.Maximum) timeline.Value = 0;
            playback.Start();
        }), Button("暂停",playback.Stop),Button("上一步",() => timeline.Value--),
            Button("下一步",() => timeline.Value++)));
        var speed=Choices("0.5×","1×","2×");
        speed.SelectedIndex=1;
        speed.SelectionChanged+=(_,_)=>playback.Interval=TimeSpan.FromMilliseconds(60>>speed.SelectedIndex);
        void View(double a,double e){azimuth.Value=a;elevation.Value=e;zoom.Value=1;PositionView();}
        var bar=(WrapPanel)top.Children[0];
        bar.Children.Add(speed);
        bar.Children.Add(Button("等轴测",()=>View(-125,35)));
        bar.Children.Add(Button("俯视",()=>View(-90,89.9)));
        bar.Children.Add(Button("正视",()=>View(-90,0)));
        bar.Children.Add(Button("侧视",()=>View(0,0)));
        bar.Children.Add(Button("进入",()=>Jump("进入")));
        bar.Children.Add(Button("闭爪",()=>Jump("闭爪")));
        bar.Children.Add(Button("撤离",()=>Jump("撤离")));
        void Jump(string stage)
        {
            if(motion==null)return;
            int i=motion.Frames.ToList().FindIndex(f=>f.Stage.Contains(stage));
            if(i>=0){playback.Stop();timeline.Value=i;}
        }
        top.Children.Add(timeline);
        top.Children.Add(playbackStatus);
        top.Children.Add(new Expander { Header = "视角与坐标轴",
            Content = Row(Caption("方位"),azimuth,Caption("俯仰"),elevation,Caption("距离"),zoom,axesView) });
        options.Children.Add(Button("重新检查 UR5",PrepareMotion,playbackStatus));
        top.Children.Add(armOptions);
        DockPanel.SetDock(top,Dock.Top);
        layout.Children.Add(top);
        DockPanel.SetDock(motionFrameText,Dock.Bottom);
        layout.Children.Add(motionFrameText);
        var backdrop = new Border { Background = new SolidColorBrush(Color.FromRgb(226,236,246)), Child = viewport };
        layout.Children.Add(backdrop);
        Point drag=default;
        backdrop.MouseLeftButtonDown+=(_,e)=>{ drag=e.GetPosition(backdrop); backdrop.CaptureMouse(); };
        backdrop.MouseLeftButtonUp+=(_,_)=>backdrop.ReleaseMouseCapture();
        backdrop.MouseMove+=(_,e)=>{
            if(!backdrop.IsMouseCaptured)return;
            var p=e.GetPosition(backdrop);
            azimuth.Value=((azimuth.Value+(p.X-drag.X)*.45+540)%360)-180;
            elevation.Value+=(p.Y-drag.Y)*.35;
            drag=p;
        };
        backdrop.MouseWheel+=(_,e)=>{zoom.Value*=Math.Pow(.85,e.Delta/120d);e.Handled=true;};
        viewport.SizeChanged+=(_,_)=>PositionView();
        viewport.Camera = viewCamera;
        viewport.Children.Add(new ModelVisual3D { Content = new AmbientLight(Color.FromRgb(150,150,150)) });
        viewport.Children.Add(new ModelVisual3D { Content = new DirectionalLight(Colors.White,new(-1,-2,-3)) });
        viewport.Children.Add(new ModelVisual3D { Content = sceneModels });
        playback.Tick += (_,_) => AdvancePlayback();
        timeline.ValueChanged += (_,_) => RenderMotion();
        axesView.SelectionChanged += (_,_) => RenderMotion();
        motionMode.SelectionChanged += (_,_) =>
        {
            armOptions.Visibility = motionMode.SelectedIndex == 1 ? Visibility.Visible : Visibility.Collapsed;
            if (!updating && candidate != null) Act(PrepareMotion,playbackStatus);
        };
        foreach (var slider in new[] {azimuth,elevation,zoom}) slider.ValueChanged += (_,_) => PositionView();
        void ArmChanged()
        {
            if (updating || motionMode.SelectedIndex != 1 || candidate == null) return;
            ResetMotion();
            playbackStatus.Text = "UR5 参数已修改。请点击「重新检查 UR5」。";
        }
        startJoints.TextChanged += (_,_) => ArmChanged();
        obstacles.TextChanged += (_,_) => ArmChanged();
        PositionView();
        return layout;
    }

    private void AdvancePlayback()
    {
        if (timeline.Value < timeline.Maximum) timeline.Value++;
        else playback.Stop();
    }

    private void ResetMotion()
    {
        playback.Stop();
        motion = null;
        motionBoxes = [];
        timeline.Value = 0;
        timeline.Maximum = 0;
        partIndex=0;
        sceneModels.Children.Clear();
        motionFrameText.Text = "";
        playbackStatus.Text = "先在「抓取换算」计算抓取目标。";
    }

    private void PrepareMotion()
    {
        ResetMotion();
        if (candidate is not {} grasp) return;
        bool usingSample = calibrationCheck || sampleFeatures?.FrameId == grasp.FrameId;
        var part = usingSample ? samplePart : null;
        if (motionMode.SelectedIndex == 0)
        {
            motion = WorkcellMotion.PreviewToolPath(grasp,part);
            motionBoxes = usingSample ? sampleBoxes : [];
            var points = new[] {grasp.BaseFromGraspTcp,grasp.BaseFromPreTcp,grasp.BaseFromRetreatTcp,
                grasp.BaseFromGraspFlange,grasp.BaseFromPreFlange,grasp.BaseFromRetreatFlange}
                .OfType<double[]>().Select(GraspGeometry.Origin).ToArray();
            viewFocus = new((points.Min(p => p.X)+points.Max(p => p.X))/2,
                (points.Min(p => p.Y)+points.Max(p => p.Y))/2,(points.Min(p => p.Z)+points.Max(p => p.Z))/2);
            viewDistance = Math.Max(570,6*(points.Max(p => (p-viewFocus).Length)+45));
            playbackStatus.Text = "预抓取 → 直线进入 → 闭爪 → 撤离。当前显示 TCP 路径，整臂可达性需单独检查。";
        }
        else
        {
            if (calculatedSettings?.FlangeFromGraspTcp is not {} tool)
            {
                playbackStatus.Text = "检查 UR5 需要步骤 3 的 TCP 安装位姿。夹爪路径可直接播放。";
                return;
            }
            motionBoxes = (usingSample ? sampleBoxes : []).Concat(ReadObstacleBoxes()).ToArray();
            motion = WorkcellMotion.Plan(grasp,tool,VectorValues(startJoints.Text,6,"起始关节角"),
                motionBoxes,part,samplePartSize);
            var target = GraspGeometry.Origin(grasp.BaseFromGraspTcp!);
            viewFocus = ((Vector3D)target).Length > 1250 ? new(-220,-65,180) :
                new(target.X*.5,target.Y*.5,Math.Max(230,Math.Clamp(target.Z,100,550)*.5+110));
            // 对全部轨迹采样求空间范围，保持播放期间相机不动。
            var positions=motion.Frames.SelectMany(f=>f.Joints==null ? new[]{f.Tcp} :
                WorkcellMotion.Chain(f.Joints).Append(f.Tcp)).Select(GraspGeometry.Origin)
                .Append(new Point3D()).Concat(motionBoxes.SelectMany(b=>new[]{b.Min,b.Max})).ToArray();
            viewFocus=new((positions.Min(p=>p.X)+positions.Max(p=>p.X))/2,
                (positions.Min(p=>p.Y)+positions.Max(p=>p.Y))/2,(positions.Min(p=>p.Z)+positions.Max(p=>p.Z))/2);
            viewDistance=Math.Max(900,(positions.Max(p=>(p-viewFocus).Length)+65)*3.55);
            playbackStatus.Text = motion.Issue is {} issue ?
                $"{issue}。切回「夹爪路径预览」可查看原坐标的完整进退动作。" :
                "教学 UR5 整臂轨迹已生成。" + (motionBoxes.Length > 0 ? $"已检查 {motionBoxes.Length} 个场景箱体。" : "已检查关节限位。");
        }
        PositionView();
        timeline.Maximum = Math.Max(0,motion.Frames.Count-1);
        RenderMotion();
    }

    private IEnumerable<SceneBox> ReadObstacleBoxes()
    {
        foreach (var line in obstacles.Text.Split('\n',StringSplitOptions.RemoveEmptyEntries)
            .Where(line => !string.IsNullOrWhiteSpace(line)))
        {
            var parts = line.Split((char[]?)null,StringSplitOptions.RemoveEmptyEntries);
            var v = VectorValues(string.Join(" ",parts.Skip(1)),6,"障碍物范围");
            if (v[0] >= v[3] || v[1] >= v[4] || v[2] >= v[5])
                throw new InvalidDataException("障碍物各轴的最大值须大于最小值。");
            yield return new(parts[0],new(v[0],v[1],v[2]),new(v[3],v[4],v[5]));
        }
    }

    private void PositionView()
    {
        double yaw = azimuth.Value*Math.PI/180, pitch = elevation.Value*Math.PI/180;
        var pivot = viewFocus;
        double aspect=viewport.ActualWidth/Math.Max(1,viewport.ActualHeight);
        double distance = viewDistance*zoom.Value*Math.Max(1,aspect/1.48);
        var v = distance*new Vector3D(Math.Cos(yaw)*Math.Cos(pitch),Math.Sin(yaw)*Math.Cos(pitch),Math.Sin(pitch));
        viewCamera.Position = pivot+v;
        viewCamera.LookDirection = -v;
        viewCamera.UpDirection = new(0,0,1);
    }

    private void RenderMotion()
    {
        partIndex=0;
        if (motion is not { Frames.Count: > 0 } trajectory || candidate == null) return;
        int index = (int)timeline.Value;
        var current = trajectory.Frames[index];
        var chain = current.Joints == null ? null : WorkcellMotion.Chain(current.Joints);
        var pick = GraspGeometry.Origin(candidate.BaseFromGraspTcp!);
        var pre = GraspGeometry.Origin(candidate.BaseFromPreTcp!);
        var end = GraspGeometry.Origin(candidate.BaseFromRetreatTcp!);
        foreach (var box in motionBoxes)
            Box(box.Min,box.Max,index == trajectory.Frames.Count-1 &&
                trajectory.Issue?.Contains($"与{box.Name}干涉") == true ? Colors.IndianRed :
                box.Name == "台面" ? Colors.LightSteelBlue : Colors.BurlyWood);
        if (chain != null)
        {
            for(int n=-6;n<=6;n++)
            {
                Rod(new(-600,n*100,-20),new(600,n*100,-20),.8,Colors.LightSlateGray);
                Rod(new(n*100,-600,-20),new(n*100,600,-20),.8,Colors.LightSlateGray);
            }
            Rod(new(0,0,-18),new(0,0,0),65,Colors.SlateGray);
            for (int i = 0; i < 6; i++)
            {
                var a = GraspGeometry.Origin(chain[i]);
                var b = GraspGeometry.Origin(chain[i+1]);
                Rod(a,b,i == 0 ? 30 : 22,i % 2 == 0 ? Colors.SteelBlue : Colors.LightSlateGray);
                var axis=GraspGeometry.Axis(chain[i+1],2);
                Rod(b-axis*34,b+axis*34,34,Colors.SlateGray);
                Rod(b+axis*34,b+axis*36,28,Colors.LightSkyBlue);
            }
        }
        var tcp = GraspGeometry.Origin(current.Tcp);
        var z = GraspGeometry.Axis(current.Tcp,2);
        var x = GraspGeometry.Axis(current.Tcp,0);
        var flangePose = chain?[6];
        if (flangePose == null && calculatedSettings?.FlangeFromGraspTcp is {} tool)
            flangePose = Geometry.Multiply(current.Tcp,Geometry.Inverse(tool));
        Rod(flangePose != null ? GraspGeometry.Origin(flangePose) : tcp-65*z,tcp-15*z,12,Colors.DarkSlateGray);
        double width = 29-8*current.Closure;
        Rod(tcp-19*z-width*x,tcp-19*z+width*x,5,Colors.DarkSlateGray);
        foreach (int side in new[] {-1,1})
        {
            var jaw = tcp+side*width*x;
            Rod(jaw-20*z,jaw+3*z,4,Colors.DarkSlateGray);
        }
        if (current.Part != null) Part(current.Part,samplePartSize,Colors.MediumSlateBlue);
        else
        {
            var r = new Vector3D(5,5,5);
            Box(pick-r,pick+r,Colors.MediumSlateBlue);
        }
        Rod(pre,pick,2,Colors.SeaGreen);
        Rod(pick,end,1.2,Colors.Coral);
        var marker = new Vector3D(4,4,4);
        Box(pre-marker,pre+marker,Colors.SeaGreen);
        Box(end-marker,end+marker,Colors.Coral);
        if (chain != null) Axes(Geometry.Identity(),42);
        Axes(current.Tcp,32);
        if (axesView.SelectedIndex == 1)
        {
            if (calculatedSettings is {} settings)
            {
                var camera = settings.BaseFromCamera(candidate.FrameId,exposure);
                Part(camera,new(65,42,35),Colors.DarkSlateGray);
                Axes(camera,65);
            }
            if (current.Part is {} item) Axes(item,55);
            else if (candidate.BaseFromWorkpiece is {} workpiece) Axes(workpiece,55);
        }
        if (axesView.SelectedIndex == 2 && flangePose != null) Axes(flangePose,40);
        if (trajectory.Issue != null && index == trajectory.Frames.Count-1)
        {
            var r = new Vector3D(8,8,8);
            Box(tcp-r,tcp+r,Colors.Crimson);
        }
        while(sceneModels.Children.Count>partIndex) sceneModels.Children.RemoveAt(sceneModels.Children.Count-1);
        var joints = current.Joints == null ? "" : $"  ·  关节角 {string.Join("  ",current.Joints.Select(a => $"{a:F1}°"))}";
        motionFrameText.Text = $"{current.Stage}  ·  采样 {index+1}/{trajectory.Frames.Count}{joints}\n" +
            $"基座系 TCP ({tcp.X:F2}, {tcp.Y:F2}, {tcp.Z:F2}) mm · {EulerText(current.Tcp)}°";
        if (flangePose != null)
        {
            var flange = GraspGeometry.Origin(flangePose);
            motionFrameText.Text += $"     法兰 ({flange.X:F2}, {flange.Y:F2}, {flange.Z:F2}) mm · {EulerText(flangePose)}°";
        }
    }

    private void Axes(double[] matrix,double length)
    {
        var p = GraspGeometry.Origin(matrix);
        Rod(p,p+length*GraspGeometry.Axis(matrix,0),2,Colors.Crimson);
        Rod(p,p+length*GraspGeometry.Axis(matrix,1),2,Colors.ForestGreen);
        Rod(p,p+length*GraspGeometry.Axis(matrix,2),2,Colors.RoyalBlue);
    }

    private void Rod(Point3D a,Point3D b,double radius,Color color)
    {
        var z = b-a;
        if (z.Length < .001) return;
        double length = z.Length;
        z.Normalize();
        var x = Vector3D.CrossProduct(z,Math.Abs(z.Z) > .8 ? new(0,1,0) : new(0,0,1));
        x.Normalize();
        var y = Vector3D.CrossProduct(z,x);
        Part(GraspGeometry.Pose(a+(b-a)/2,x,y,z),new(2*radius,2*radius,length),color,true);
    }

    private void Box(Point3D min,Point3D max,Color color)
    {
        var center = min+(max-min)/2;
        Part(GraspGeometry.PoseSix([center.X,center.Y,center.Z,0,0,0]),max-min,color);
    }

    private int partIndex;
    private static readonly MeshGeometry3D Cylinder=MakeMesh(true), Cube=MakeMesh(false);
    private readonly Dictionary<Color,Material> materials=new();

    private static MeshGeometry3D MakeMesh(bool round)
    {
        var mesh=new MeshGeometry3D();
        if(round)
        {
            const int n=24;
            for(int i=0;i<n;i++)
            {
                double a=2*Math.PI*i/n,x=.5*Math.Cos(a),y=.5*Math.Sin(a);
                mesh.Positions.Add(new(x,y,-.5)); mesh.Positions.Add(new(x,y,.5));
                int j=2*i,k=2*((i+1)%n);
                foreach(int index in new[]{j,k,j+1,k,k+1,j+1,2*n,k,j,2*n+1,j+1,k+1}) mesh.TriangleIndices.Add(index);
            }
            mesh.Positions.Add(new(0,0,-.5)); mesh.Positions.Add(new(0,0,.5));
        }
        else
        {
            for(int i=0;i<8;i++) mesh.Positions.Add(new(i%2-.5,(i/2)%2-.5,i/4-.5));
            foreach(int index in new[]{0,2,1,1,2,3,4,5,6,5,7,6,0,1,4,1,5,4,
                2,6,3,3,6,7,0,4,2,2,4,6,1,3,5,3,7,5}) mesh.TriangleIndices.Add(index);
        }
        mesh.Freeze();
        return mesh;
    }

    // WPF 三维矩阵使用行向量，按局部轴缩放后将列向量位姿转置。
    private void Part(double[] p,Vector3D size,Color color,bool round=false)
    {
        if(!materials.TryGetValue(color,out var material))
        {
            material=new DiffuseMaterial(new SolidColorBrush(color));
            material.Freeze();
            materials.Add(color,material);
        }
        if(partIndex==sceneModels.Children.Count)
            sceneModels.Children.Add(new GeometryModel3D{Transform=new MatrixTransform3D()});
        var model=(GeometryModel3D)sceneModels.Children[partIndex++];
        var mesh=round?Cylinder:Cube;
        if(model.Geometry!=mesh)model.Geometry=mesh;
        if(model.Material!=material)model.Material=material;
        var transform=(MatrixTransform3D)model.Transform;
        var matrix=new Matrix3D(
            size.X*p[0],size.X*p[4],size.X*p[8],0,
            size.Y*p[1],size.Y*p[5],size.Y*p[9],0,
            size.Z*p[2],size.Z*p[6],size.Z*p[10],0,
            p[3],p[7],p[11],1);
        if(transform.Matrix!=matrix)transform.Matrix=matrix;
    }
}
