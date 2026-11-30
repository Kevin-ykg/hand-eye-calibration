using System.Windows;
using System.Windows.Media.Media3D;

namespace HandEyes;

internal record ProjectionSteps(Point Normalized, double RadiusSquared, double Radial,
    Point Tangential, Point Distorted, Point Pixel)
{
    public static ProjectionSteps? FromCamera(Point3D cameraPoint, Camera camera)
    {
        if (!double.IsFinite(cameraPoint.Z) || cameraPoint.Z <= 0) return null;
        double x = cameraPoint.X/cameraPoint.Z, y = cameraPoint.Y/cameraPoint.Z;
        double r2 = x*x+y*y;
        double r4 = r2*r2, r6 = r4*r2;
        var d = camera.D;
        // 与 OpenCV projectPoints 的 8 项针孔畸变模型一致。缺省项由导入器补零。
        double radial = (1+d[0]*r2+d[1]*r4+d[4]*r6)/(1+d[5]*r2+d[6]*r4+d[7]*r6);
        var tangent = new Point(2*d[2]*x*y+d[3]*(r2+2*x*x), d[2]*(r2+2*y*y)+2*d[3]*x*y);
        var distorted = new Point(x*radial+tangent.X, y*radial+tangent.Y);
        var pixel = new Point(camera.K[0]*distorted.X+camera.K[2], camera.K[4]*distorted.Y+camera.K[5]);
        return double.IsFinite(pixel.X) && double.IsFinite(pixel.Y)
            ? new(new(x,y),r2,radial,tangent,distorted,pixel) : null;
    }
}

internal record RobotProjectionChain(string FirstFrame, Point3D First, string SecondFrame, Point3D Second,
    Point3D CameraPoint)
{
    public static RobotProjectionChain Follow(Setup setup, double[] baseFromEnd, HandEyeFit fit, Point3D boardPoint)
    {
        bool onHand = setup == Setup.EyeInHand;
        var first = LessonGeometry.Transform(fit.BoardMount,boardPoint);
        var second = LessonGeometry.Transform(onHand ? Geometry.Inverse(baseFromEnd) : baseFromEnd,first);
        var camera = LessonGeometry.Transform(Geometry.Inverse(fit.Extrinsic),second);
        return new(onHand ? "基座" : "末端",first,onHand ? "末端" : "基座",second,camera);
    }
}
