using System.IO;

namespace HandEyes;

internal static class SelfCheck
{
    public static void Execute()
    {
        VerifyImageQualityGate();
        var expected = Geometry.AxisAngle(0, 0, 1, .3);
        expected[3] = 63; expected[7] = -18; expected[11] = 96;
        var fixedMount = Geometry.AxisAngle(0, 1, 0, .4);
        fixedMount[3] = 400; fixedMount[11] = 700;
        var robot = Enumerable.Range(0, 9).Select(i =>
        {
            var r = Geometry.Multiply(Geometry.AxisAngle(1,0,0, .09*i), Geometry.AxisAngle(0,1,0, .045*i*i));
            r[3] = 300 + 20*i; r[7] = 170 - 8*i; r[11] = 130 + 3*i*i;
            return r;
        }).ToArray();

        foreach (Setup mode in Enum.GetValues<Setup>())
        {
            var board = robot.Select(g => Geometry.Multiply(
                Geometry.Inverse(Geometry.Multiply(Calibration.RobotFactor(mode,g),expected)), fixedMount)).ToArray();
            var (mm, deg) = Geometry.Difference(expected, Calibration.Solve(mode, robot, board));
            Require(mm < 1e-5 && deg < 1e-4, $"合成数据坐标链失败 {mode} {mm} {deg}");
            // 同一批机器人运动可由控制器以法兰或偏置后的 TCP 记录，两条路径应预测同一块板。
            var flangeFromTool = Geometry.AxisAngle(1,0,0,.43);
            flangeFromTool[3] = 42; flangeFromTool[7] = -17; flangeFromTool[11] = 90;
            var config = new RobotFrames(RecordedEnd.Tcp,flangeFromTool);
            var tcpRecords = robot.Select(g => Geometry.Multiply(g,flangeFromTool)).ToArray();
            var normalized = tcpRecords.Select(config.Normalize).ToArray();
            var fromFlange = Calibration.Solve(mode,normalized,board);
            var (flangeMm,flangeDeg) = Geometry.Difference(fromFlange,expected);
            Require(flangeMm < 1e-5 && flangeDeg < 1e-4, $"TCP 位姿还原法兰后手眼结果改变 {mode}");
            var fromTcp = Calibration.Solve(mode,tcpRecords,board);
            bool onHand = mode == Setup.EyeInHand;
            var mounted = onHand ? fromTcp : Geometry.Multiply(
                Geometry.Multiply(Geometry.Inverse(tcpRecords[0]),fromTcp),board[0]);
            var toolMount = config.ToolFromMounted(onHand ? expected : fixedMount)!;
            var (toolMm,toolDeg) = Geometry.Difference(mounted,toolMount);
            Require(toolMm < 1e-5 && toolDeg < 1e-4, $"工具上的安装变换方向错误 {mode}");
            var i = new Observation(new Frame("i", "", robot[0]), false) { CameraFromBoard = board[0] };
            var j = new Observation(new Frame("j", "", robot[3]), false) { CameraFromBoard = board[3] };
            var (a,b) = LessonGeometry.RelativeMotion(mode,i,j);
            var (pairMm,pairDeg) = Geometry.Difference(Geometry.Multiply(a,expected),Geometry.Multiply(expected,b));
            Require(pairMm < 1e-8 && pairDeg < 1e-4, $"教学相对运动 AX = XB 方向错误 {mode}");

            var wrongDirection = robot.Select(Geometry.Inverse).ToArray();
            Require(Geometry.Difference(expected, Calibration.Solve(mode, wrongDirection, board)).Mm > 10,
                "合成数据取反检查失败。");
            var wrongUnits = robot.Select(g => g.Select((v,i) => i is 3 or 7 or 11 ? v/1000 : v).ToArray()).ToArray();
            Require(Geometry.Difference(expected, Calibration.Solve(mode, wrongUnits, board)).Mm > 10,
                "合成数据长度单位检查失败。");
        }
        var singleAxis = Enumerable.Range(0, 9).Select(i => Geometry.AxisAngle(0,0,1,.11*i)).ToArray();
        bool rejected = false;
        try { Calibration.Solve(Setup.EyeInHand, singleAxis, singleAxis); }
        catch (InvalidDataException e) when (e.Message.Contains("激励不足")) { rejected = true; }
        Require(rejected, "单轴运动应被判为退化。");

        var zero = LessonGeometry.ForwardKinematics(new double[6],new double[3]);
        var flange = LessonGeometry.Transform(zero.Cumulative[6],new(0,0,0));
        Require(Math.Abs(flange.X+817.25) < 1e-6 && Math.Abs(flange.Y+191.45) < 1e-6 &&
            Math.Abs(flange.Z+5.491) < 1e-6, "UR5 零关节角的标称 DH 位置错误。");
        var tcp = LessonGeometry.ForwardKinematics(new double[6],[0,0,100]);
        var tool = LessonGeometry.Transform(tcp.BaseFromTool,new(0,0,0));
        Require(Math.Abs(tool.X-flange.X) < 1e-6 && Math.Abs(tool.Y-flange.Y+100) < 1e-6 &&
            Math.Abs(tool.Z-flange.Z) < 1e-6, "工具偏置应沿法兰 Z 轴。");
        var (gram,determinant) = LessonGeometry.RotationCheck(tcp.BaseFromTool);
        Require(Math.Abs(determinant-1) < 1e-10 && gram.Select((v,i) => Math.Abs(v-(i % 4 == 0 ? 1 : 0))).Max() < 1e-10,
            "正运动学输出应为刚体变换。");

        var frames = robot.Select((g,i) => new Frame(i.ToString(), "", g)).ToList();
        frames.Add(new Frame("same", "", robot[2]));
        var groups = Calibration.Split(frames);
        Require(groups[2].HeldOut && groups[^1].HeldOut, "同一姿态拆到了两组。");

        string scratch = Path.Combine(Path.GetTempPath(), "HandEyes-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(scratch);
        try
        {
            File.WriteAllText(Path.Combine(scratch,"000.png"), "");
            File.WriteAllText(Path.Combine(scratch,"001.png"), "");
            string csv = Path.Combine(scratch,"poses.csv");
            File.WriteAllText(csv,"id,x,y,z,rx,ry,rz\n000,1,2,3,0,0,0\n002,1,2,3,0,0,0\n");
            var dataset = Datasets.Import(scratch, csv, new(new(4,3,50,false), PoseFormat.RotationVector,
                true, false, false, "XYZ", false, null));
            Require(dataset.Frames.Count == 1 && dataset.Frames[0].Robot[3] == 1000 &&
                dataset.Frames[0].Input?.Sync == "时间未核验" && dataset.Issues.Count == 2,
                "图像、位姿错配、旧版时间状态或单位转换检查失败。");
            File.WriteAllText(csv,"id,x,y,z,rx,ry,rz,image_trigger,pose_trigger,exposure_ms,pose_ms\n" +
                "000,1,2,3,0,0,0,a,a,300,302\n001,1,2,3,0,0,0,b,c,500,501\n" +
                "002,1,2,3,0,0,0,,,800,900\n");
            var timed = Datasets.Import(scratch,csv,new(new(4,3,50,false),PoseFormat.RotationVector,
                true,false,false,"XYZ",false,null));
            Require(timed.Frames.Count == 1 && timed.Frames[0].Input!.Sync.Contains("Δt 2") &&
                timed.Issues.Any(s => s.Contains("触发号")) && timed.Issues.Any(s => s.Contains("超过容差")),
                "曝光与位姿的同步核验失败。");
            string cameraPath = Path.Combine(scratch,"camera.json");
            const string cameraJson = "{\"Width\":640,\"Height\":480,\"K\":[500,0,320,0,500,240,0,0,1],\"D\":[0,0,0,0]";
            try
            {
                File.WriteAllText(cameraPath,cameraJson+"}");
                Require(Datasets.ReadCamera(cameraPath).D.Length == 8,"旧版相机 JSON 未兼容。");
                File.WriteAllText(cameraPath,cameraJson+",\"distortion_model\":\"equidistant\"}");
                bool rejectedModel = false;
                try { Datasets.ReadCamera(cameraPath); }
                catch (InvalidDataException e) when (e.Message.Contains("不兼容")) { rejectedModel = true; }
                Require(rejectedModel,"鱼眼系数被误当成针孔畸变。");
            }
            finally { File.Delete(cameraPath); }
        }
        finally
        {
            File.Delete(Path.Combine(scratch,"000.png"));
            File.Delete(Path.Combine(scratch,"001.png"));
            File.Delete(Path.Combine(scratch,"poses.csv"));
            Directory.Delete(scratch);
        }
    }

    private static void VerifyImageQualityGate()
    {
        // 满足覆盖条件的图像，故意把两个倾角绑在同一条轴上、保持等距，并模糊一帧。
        double[] xy = [5,5,10,10,15,15, 46,46,48,48,50,50, 83,83,88,88,92,92];
        var frames = Enumerable.Range(0,8).Select(i =>
            new Observation(new Frame(i.ToString(),"",Geometry.Identity()), false)
            { Detected = xy, Quality = new(i==2 ? 6 : 2, 5*i, 5*i, 500) }).ToList();
        var result = CameraImageQuality.Check(frames,100,100);
        bool Pass(string name) => result.Items.Single(item => item.Name == name).Passed;
        Require(Pass("中心与四边覆盖") && !Pass("多轴倾斜") && !Pass("远近距离") && !Pass("板面清晰度"),
            "预检应分别识别单轴、等距和模糊样本。");
        foreach (var (f,i) in frames.Select((f,i) => (f,i)))
            f.Quality = new(2, i%2==0 ? -15 : 15, i%4<2 ? -15 : 15, i%2==0 ? 450 : 550);
        frames.Add(new Observation(new Frame("留出","",Geometry.Identity()), true));
        Require(CameraImageQuality.Check(frames,100,100).Passed,"留出帧不得影响标定组的质量判断。");
    }

    internal static void Require(bool check, string message)
    {
        if (!check) throw new InvalidDataException(message);
    }
}

