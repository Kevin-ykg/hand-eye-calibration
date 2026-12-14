using System.Windows.Controls;

namespace HandEyes;

public partial class MainWindow
{
    private void AddPnpDiagnostics(Observation obs, Camera camera)
    {
        Section("平面位姿双解诊断");
        var panel = SectionBody;
        var detail = Body(panel,"IPPE 候选只用于诊断。可用独立视角或已知板法向核对。");
        ButtonIn(panel,"查看本帧两个候选",(_,_) =>
        {
            var poses = new double[32];
            var errors = new double[2];
            var board = data!.Board;
            int count = Native.he_pnp_alternatives(board.Points,obs.Detected!,board.Count,camera.K,camera.D,poses,errors);
            if (count < 2)
            {
                detail.Text = count == 1 ? $"仅一个有效候选 · {errors[0]:F3} px" : "本帧没有有效 IPPE 候选。";
                return;
            }
            var (mm,deg) = Geometry.Difference(poses[..16],poses[16..]);
            var a=GraspGeometry.Axis(poses[..16],2);
            var b=GraspGeometry.Axis(poses[16..],2);
            var arrow=new Canvas { Height=102, Background=Panel };
            var center=new System.Windows.Point(84,52);
            AddLine(arrow,new(34,52),new(135,52),Muted,1);
            AddLine(arrow,new(84,3),new(84,100),Muted,1);
            void Normal(System.Windows.Media.Media3D.Vector3D v,System.Windows.Media.Brush color,int i)
            {
                var tip=center+new System.Windows.Vector(v.X*48,v.Y*48);
                AddLine(arrow,center,tip,color,2);
                Dot(tip,color,4,arrow);
                AddText(arrow,$"法向 {i}   Z {v.Z:F2}",new(143,12+i*22),color);
            }
            Normal(a,Tea,1);
            Normal(b,System.Windows.Media.Brushes.DarkOrange,2);
            if(panel.Children.OfType<Canvas>().FirstOrDefault() is {} previous)panel.Children.Remove(previous);
            panel.Children.Add(arrow);
            bool similar = Math.Abs(errors[0]-errors[1]) <= .25 && deg >= 5;
            detail.Text = $"候选 1 · {errors[0]:F3} px\n候选 2 · {errors[1]:F3} px\n" +
                $"相互差异 {mm:F2} mm · {deg:F2}°" + (similar ? "\n像素误差接近而姿态差较大，请核对。" : "") +
                $"\n\n板 → 相机 · 候选 1\n{Geometry.Show(poses[..16])}\n\n候选 2\n{Geometry.Show(poses[16..])}";
        });
    }

    private void AddMotionDiagnostics()
    {
        if (detections == null) return;
        var train = detections.Training;
        if (observed) train = train.Where(o => o.CameraFromBoard != null).ToArray();
        var degrees = new double[3];
        if (train.Length < 4 || Native.he_rotation_excitation(train.SelectMany(o => o.Frame.Robot).ToArray(),
            train.Length,setup == Setup.EyeToHand ? 1 : 0,degrees) != 1) return;
        Section("机器人转轴丰富程度");
        Body(SectionBody,$"有效标定帧 {train.Length} · 三个主方向综合旋转量 " +
            $"{degrees[0]:F1}° / {degrees[1]:F1}° / {degrees[2]:F1}°\n" +
            "第二主方向低于约 1° 会停止手眼求解。接近下限时，请增加另一条独立转轴的视角。");
    }

    private void AddValidationDiagnostics(Observation[] holdout)
    {
        var camera = result!.Camera;
        var sum = new double[9];
        var count = new int[9];
        foreach (var frame in holdout)
        {
            var p = frame.Detected!;
            var q = frame.Predicted!;
            for (int i = 0; i < p.Length; i+=2)
            {
                int column = Math.Clamp((int)(p[i]*3/camera.Width),0,2);
                int row = Math.Clamp((int)(p[i+1]*3/camera.Height),0,2);
                int zone = row*3+column;
                sum[zone] += Math.Pow(p[i]-q[i],2)+Math.Pow(p[i+1]-q[i+1],2);
                count[zone]++;
            }
        }
        var panel = new StackPanel();
        string[] names = ["左上","上中","右上","左中","中心","右中","左下","下中","右下"];
        for (int i = 0; i < 9; i++)
            Body(panel,count[i] > 0 ? $"{names[i]} · {Math.Sqrt(sum[i]/count[i]):F2} px · {count[i]} 点" : $"{names[i]} · 无留出观测");
        Body(panel,"异常帧与残差最高的留出帧");
        var anomalies = result.Frames.Where(o => o.Detected == null || o.CameraFromBoard == null || o.Predicted == null);
        foreach (var frame in anomalies.Concat(holdout.OrderByDescending(o => o.Pixels).Take(5)))
            ButtonIn(panel,$"{frame.Frame.Id} · {frame.Group} · " +
                (frame.Pixels is {} px ? $"{px:F2} px" : frame.Status),(_,_) => SelectFrame(frame));
        SectionBody.Children.Add(new Expander { Header = "画幅分区残差与异常帧", Content = panel });
    }
}
