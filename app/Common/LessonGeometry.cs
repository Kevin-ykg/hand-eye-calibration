using System.Windows.Media.Media3D;

namespace HandEyes;

internal record DirectedPose(string From, string To, double[] Matrix);
internal record DhJoint(double A, double D, double AlphaDegrees);
internal record RobotChain(double[][] Local, double[][] Cumulative, double[] ToolOffset, double[] BaseFromTool);

internal static class LessonGeometry
{
    // UR5 标称标准 DH 参数，长度从厂商给出的米换为毫米。
    public static IReadOnlyList<DhJoint> Ur5 { get; } =
        [new(0,89.159,90), new(-425,0,0), new(-392.25,0,0),
         new(0,109.15,90), new(0,94.65,-90), new(0,82.3,0)];

    public static RobotChain ForwardKinematics(double[] degrees, double[] offset)
    {
        var local = new double[6][];
        var cumulative = new double[7][];
        cumulative[0] = Geometry.Identity();
        for (int i = 0; i < local.Length; i++)
        {
            var joint = Ur5[i];
            double q = degrees[i]*Math.PI/180;
            var m = Geometry.Multiply(Geometry.AxisAngle(0,0,1,q),
                Geometry.AxisAngle(1,0,0,joint.AlphaDegrees*Math.PI/180));
            // 标准 DH 的顺序为 Rz(q) Tz(d) Tx(a) Rx(alpha)。
            m[3] = joint.A*Math.Cos(q); m[7] = joint.A*Math.Sin(q); m[11] = joint.D;
            local[i] = m;
            cumulative[i+1] = Geometry.Multiply(cumulative[i], m);
        }
        var tool = Geometry.Identity();
        tool[3] = offset[0]; tool[7] = offset[1]; tool[11] = offset[2];
        return new(local, cumulative, tool, Geometry.Multiply(cumulative[6], tool));
    }

    public static (double[] A, double[] B) RelativeMotion(Setup setup, Observation i, Observation j)
    {
        var qi = Calibration.RobotFactor(setup, i.Frame.Robot);
        var qj = Calibration.RobotFactor(setup, j.Frame.Robot);
        return (Geometry.Multiply(Geometry.Inverse(qj), qi),
            Geometry.Multiply(j.CameraFromBoard!, Geometry.Inverse(i.CameraFromBoard!)));
    }

    public static Point3D Transform(double[] m, Point3D p) => new(
        m[0]*p.X + m[1]*p.Y + m[2]*p.Z + m[3],
        m[4]*p.X + m[5]*p.Y + m[6]*p.Z + m[7],
        m[8]*p.X + m[9]*p.Y + m[10]*p.Z + m[11]);

    public static (double[] Orthogonality, double Determinant) RotationCheck(double[] m)
    {
        var gram = new double[9];
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++)
                for (int k = 0; k < 3; k++)
                    gram[r*3+c] += m[4*k+r]*m[4*k+c];
        var determinant = m[0]*(m[5]*m[10]-m[6]*m[9])
            - m[1]*(m[4]*m[10]-m[6]*m[8]) + m[2]*(m[4]*m[9]-m[5]*m[8]);
        return (gram, determinant);
    }
}
