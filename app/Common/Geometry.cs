using System.Globalization;
using System.IO;

namespace HandEyes;

internal static class Geometry
{
    public static double[] Identity() => [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1];

    // T_A_B 将 B 中的列向量转换到 A，平移统一为 mm。
    public static double[] Multiply(double[] a, double[] b)
    {
        var result = new double[16];
        for (int r = 0; r < 4; r++)
            for (int c = 0; c < 4; c++)
                for (int k = 0; k < 4; k++)
                    result[4*r+c] += a[4*r+k] * b[4*k+c];
        return result;
    }

    public static double[] Inverse(double[] pose)
    {
        var result = Identity();
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++)
            {
                result[4*r+c] = pose[4*c+r];
                result[4*r+3] -= pose[4*c+r] * pose[4*c+3];
            }
        return result;
    }

    public static (double Mm, double Deg) Difference(double[] a, double[] b)
    {
        var delta = Multiply(Inverse(a), b);
        var mm = Math.Sqrt(delta[3]*delta[3] + delta[7]*delta[7] + delta[11]*delta[11]);
        var cos = Math.Clamp((delta[0] + delta[5] + delta[10] - 1) / 2, -1, 1);
        return (mm, Math.Acos(cos) * (180 / Math.PI));
    }

    public static double[] AxisAngle(double x, double y, double z, double angle)
    {
        var c = Math.Cos(angle);
        var s = Math.Sin(angle);
        var d = 1 - c;
        return [c+x*x*d, x*y*d-z*s, x*z*d+y*s, 0,
                y*x*d+z*s, c+y*y*d, y*z*d-x*s, 0,
                z*x*d-y*s, z*y*d+x*s, c+z*z*d, 0, 0,0,0,1];
    }

    public static double[] Average(IReadOnlyList<double[]> poses)
    {
        var meanRotation = new System.Windows.Media.Media3D.Quaternion(0,0,0,0);
        System.Windows.Media.Media3D.Quaternion? anchor = null;
        var result = Identity();
        foreach (var m in poses)
        {
            // 四元数的符号对齐，避免同一旋转的两种表示相互抵消。
            var q = QuaternionFrom(m);
            anchor ??= q;
            var sign = q.X*anchor.Value.X + q.Y*anchor.Value.Y +
                       q.Z*anchor.Value.Z + q.W*anchor.Value.W < 0 ? -1 : 1;
            meanRotation.X += sign*q.X;
            meanRotation.Y += sign*q.Y;
            meanRotation.Z += sign*q.Z;
            meanRotation.W += sign*q.W;
            for (int i = 3; i < 12; i += 4) result[i] += m[i] / poses.Count;
        }
        meanRotation.Normalize();
        var axis = meanRotation.Axis;
        var r = AxisAngle(axis.X, axis.Y, axis.Z, meanRotation.Angle * Math.PI / 180);
        for (int i = 0; i < 12; i++)
            if (i % 4 != 3) result[i] = r[i];
        return result;
    }

    private static System.Windows.Media.Media3D.Quaternion QuaternionFrom(double[] m)
    {
        double trace = m[0] + m[5] + m[10];
        if (trace > 0)
        {
            double s = 2*Math.Sqrt(1+trace);
            return new((m[9]-m[6])/s, (m[2]-m[8])/s, (m[4]-m[1])/s, s/4);
        }
        // 用最大对角分量作分母，避免接近 180° 时四元数符号不稳定。
        if (m[0] >= m[5] && m[0] >= m[10])
        {
            double s = 2*Math.Sqrt(1+m[0]-m[5]-m[10]);
            return new(s/4, (m[1]+m[4])/s, (m[2]+m[8])/s, (m[9]-m[6])/s);
        }
        if (m[5] >= m[10])
        {
            double s = 2*Math.Sqrt(1+m[5]-m[0]-m[10]);
            return new((m[1]+m[4])/s, s/4, (m[6]+m[9])/s, (m[2]-m[8])/s);
        }
        double z = 2*Math.Sqrt(1+m[10]-m[0]-m[5]);
        return new((m[2]+m[8])/z, (m[6]+m[9])/z, z/4, (m[4]-m[1])/z);
    }

    public static void CheckPose(double[] m, double rotationTolerance = 1e-4)
    {
        if (m.Length != 16 || m.Any(v => !double.IsFinite(v)) ||
            Math.Abs(m[12])+Math.Abs(m[13])+Math.Abs(m[14])+Math.Abs(m[15]-1) > 1e-5)
            throw new InvalidDataException("位姿须为有限数值构成的 4×4 齐次矩阵。");
        var p = Multiply(Inverse(m), m);
        double determinant = m[0]*(m[5]*m[10]-m[6]*m[9]) -
                             m[1]*(m[4]*m[10]-m[6]*m[8]) +
                             m[2]*(m[4]*m[9]-m[5]*m[8]);
        if (Math.Abs(determinant-1) > rotationTolerance ||
            Enumerable.Range(0, 12).Where(i => i % 4 != 3).Any(i => Math.Abs(p[i]-(i % 5 == 0 ? 1 : 0)) > rotationTolerance))
            throw new InvalidDataException("位姿旋转矩阵须正交且行列式为 +1。");
    }

    public static string Show(double[] m) => string.Join(Environment.NewLine,
        Enumerable.Range(0, 4).Select(r => string.Join(" ", m.Skip(r*4).Take(4)
            .Select(v => v.ToString("0.000000", CultureInfo.InvariantCulture).PadLeft(13)))));
}

