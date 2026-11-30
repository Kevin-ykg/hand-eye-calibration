using System.IO;

namespace HandEyes;

internal static class SelfCheck
{
    public static void Execute()
    {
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
                dataset.Issues.Count == 2, "图像、位姿错配或单位转换检查失败。");
        }
        finally
        {
            File.Delete(Path.Combine(scratch,"000.png"));
            File.Delete(Path.Combine(scratch,"001.png"));
            File.Delete(Path.Combine(scratch,"poses.csv"));
            Directory.Delete(scratch);
        }
    }

    internal static void Require(bool check, string message)
    {
        if (!check) throw new InvalidDataException(message);
    }
}

