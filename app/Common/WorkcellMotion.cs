using System.Windows.Media.Media3D;

namespace HandEyes;

internal record SceneBox(string Name, Point3D Min, Point3D Max);
internal record MotionFrame(string Stage, double[]? Joints, double[] Tcp, double Closure, double[]? Part);
internal record MotionResult(IReadOnlyList<MotionFrame> Frames, string? Issue);

internal static class WorkcellMotion
{
    internal static double[] Start => [0,-80,95,65,75,0];
    internal static double[] SampleGrasp => [0,-65,105,50,75,0];
    internal static double[][] Chain(double[] joints) => LessonGeometry.ForwardKinematics(joints,[0,0,0]).Cumulative;

    // 直接播放基座坐标中的 TCP 线段。它们只描述目标几何，不涉及机器人逆解。
    internal static MotionResult PreviewToolPath(GraspCandidate grasp,double[]? part)
    {
        var frames = new List<MotionFrame>();
        var pre = grasp.BaseFromPreTcp!;
        var pick = grasp.BaseFromGraspTcp!;
        var end = grasp.BaseFromRetreatTcp!;
        var tcpFromPart = part == null ? null : Geometry.Multiply(Geometry.Inverse(pick),part);
        frames.Add(new("预抓取",null,pre,0,part));
        Line("直线进入",pre,pick,0);
        for (int i = 1; i <= 14; i++) frames.Add(new("闭爪",null,pick,i/14d,part));
        Line("夹爪撤离",pick,end,1);
        return new(frames,null);

        void Line(string stage,double[] from,double[] to,double closure)
        {
            var start = GraspGeometry.Origin(from);
            var delta = GraspGeometry.Origin(to)-start;
            for (int i = 1; i <= 30; i++)
            {
                var tcp = i == 30 ? to : from.ToArray();
                if (i < 30)
                {
                    var p = start+delta*(i/30d);
                    (tcp[3],tcp[7],tcp[11]) = (p.X,p.Y,p.Z);
                }
                var item = closure == 1 && tcpFromPart != null ? Geometry.Multiply(tcp,tcpFromPart) : part;
                frames.Add(new(stage,null,tcp,closure,item));
            }
        }
    }

    internal static MotionResult Plan(GraspCandidate grasp, double[] tool, double[] start,
        IReadOnlyList<SceneBox> boxes, double[]? part, Vector3D size)
    {
        var frames = new List<MotionFrame>();
        var q = start.ToArray();
        var pre = grasp.BaseFromPreTcp!;
        var pick = grasp.BaseFromGraspTcp!;
        var end = grasp.BaseFromRetreatTcp!;
        var inverseTool = Geometry.Inverse(tool);
        var held = part == null ? null : Geometry.Multiply(Geometry.Inverse(pick),part);
        string? issue = null;

        bool Add(string stage, double closure, bool carrying)
        {
            var chain = Chain(q);
            var tcp = Geometry.Multiply(chain[6],tool);
            var item = carrying && held != null ? Geometry.Multiply(tcp,held) : part;
            frames.Add(new(stage,q.ToArray(),tcp,closure,item));
            foreach (var box in boxes)
            {
                for (int i = 1; i < chain.Length-1; i++)
                    if (Intersects(GraspGeometry.Origin(chain[i]),GraspGeometry.Origin(chain[i+1]),box,22))
                        issue = $"连杆 {i} 与{box.Name}干涉";
                var tip = GraspGeometry.Origin(tcp);
                var z = GraspGeometry.Axis(tcp,2);
                var x = GraspGeometry.Axis(tcp,0);
                if (Intersects(GraspGeometry.Origin(chain[6]), tip-15*z,box,12))
                    issue ??= $"夹爪主体与{box.Name}干涉";
                double width = 29-8*closure;
                var crossbar = tip-19*z;
                if (Intersects(crossbar-width*x,crossbar+width*x,box,5))
                    issue ??= $"夹爪横梁与{box.Name}干涉";
                foreach (int side in new[] {-1,1})
                {
                    var jaw = tip + side*width*x;
                    if (Intersects(jaw-20*z,jaw+3*z,box,4)) issue ??= $"夹爪手指与{box.Name}干涉";
                }
                if (carrying && item != null && PartIntersects(item,size,box))
                    issue ??= $"夹持工件与{box.Name}干涉";
                if (issue != null) break;
            }
            if (issue != null) issue = $"{stage} · 样点 {frames.Count} · {issue}";
            return issue == null;
        }

        double[]? Solve(string stage, double[] tcp, bool initial)
        {
            var flange = Geometry.Multiply(tcp,inverseTool);
            double maxRadius = LessonGeometry.Ur5.Sum(j => Math.Abs(j.A)+Math.Abs(j.D));
            var distance = ((Vector3D)GraspGeometry.Origin(flange)).Length;
            if (distance > maxRadius)
            {
                issue = $"{stage} · 超出教学 UR5 几何范围（法兰离基座 {distance:F0} mm，DH 距离上界 {maxRadius:F0} mm）";
                return null;
            }
            double[][] seeds = initial ? [q, SampleGrasp, [0,-90,90,90,90,0],
                [90,-90,90,90,90,0], [-90,-90,90,90,90,0],
                [180,-90,90,90,90,0], [0,-110,-80,20,-90,0]] : [q];
            var result = seeds.Select(seed => Inverse(flange,seed)).OfType<double[]>()
                .MinBy(solution => solution.Zip(q,(a,b) => (a-b)*(a-b)).Sum());
            if (result == null) issue = $"{stage} · 样点 {frames.Count+1} · 未求得满足限位和误差要求的逆解";
            return result;
        }

        bool Cartesian(string stage, double[] from, double[] to, bool carrying)
        {
            var a = GraspGeometry.Origin(from);
            var delta = GraspGeometry.Origin(to)-a;
            int steps = Math.Max(1,(int)Math.Ceiling(delta.Length/2));
            if (steps > 1200) { issue = $"{stage} · 距离超出教学模型范围"; return false; }
            for (int i = 1; i <= steps; i++)
            {
                var p = a + (i/(double)steps)*delta;
                var target = to.ToArray();
                (target[3],target[7],target[11]) = (p.X,p.Y,p.Z);
                var next = Solve(stage,target,false);
                if (next == null) return false;
                if (next.Zip(q,(l,r) => Math.Abs(l-r)).Max() > 8)
                {
                    issue = $"{stage} · 样点 {frames.Count+1} · 关节跳变，无法连续跟随直线";
                    return false;
                }
                var last = q;
                int substeps = Math.Max(1,(int)Math.Ceiling(next.Zip(last,(l,r) => Math.Abs(l-r)).Max()));
                for (int sub = 1; sub <= substeps; sub++)
                {
                    q = last.Zip(next,(l,r) => l+(r-l)*sub/substeps).ToArray();
                    if (!Add(stage,carrying ? 1 : 0,carrying)) return false;
                }
            }
            return true;
        }

        if (start.Length != 6 || start.Any(a => !double.IsFinite(a) || Math.Abs(a) > 360))
            return new(frames,"起始姿态 · 关节角须位于 ±360°");
        if (!Add("起始姿态",0,false)) return new(frames,issue);
        var atPre = Solve("预抓取",pre,true);
        if (atPre == null) return new(frames,issue);
        int count = Math.Max(1,(int)Math.Ceiling(atPre.Zip(start,(a,b) => Math.Abs(a-b)).Max()));
        for (int i = 1; i <= count; i++)
        {
            q = start.Zip(atPre,(a,b) => a+(b-a)*i/count).ToArray();
            if (!Add("移向预抓取",0,false)) return new(frames,issue);
        }
        if (!Cartesian("直线进入",pre,pick,false)) return new(frames,issue);
        for (int i = 1; i <= 14; i++)
            if (!Add("闭爪",i/14d,false)) return new(frames,issue);
        Cartesian("带件撤离",pick,end,true);
        return new(frames,issue);
    }

    private static double[]? Inverse(double[] target, double[] seed)
    {
        var q = seed.ToArray();
        const double radians = Math.PI/180;
        const double weight = 220;
        for (int iteration = 0; iteration < 100; iteration++)
        {
            var chain = Chain(q);
            var flange = chain[6];
            var p = GraspGeometry.Origin(flange);
            var translation = GraspGeometry.Origin(target)-p;
            var rotation = Geometry.Multiply(target,Geometry.Inverse(flange));
            double angle = Math.Acos(Math.Clamp((rotation[0]+rotation[5]+rotation[10]-1)/2,-1,1));
            if (translation.Length < .05 && angle < .0005) return q;
            var axis = new Vector3D(rotation[9]-rotation[6],rotation[2]-rotation[8],rotation[4]-rotation[1]);
            if (angle > Math.PI-.001)
            {
                var a = new Vector3D(rotation[0]+1,rotation[4],rotation[8]);
                var b = new Vector3D(rotation[1],rotation[5]+1,rotation[9]);
                var c = new Vector3D(rotation[2],rotation[6],rotation[10]+1);
                var largest = new[] {a,b,c}.MaxBy(v => v.LengthSquared);
                if (Vector3D.DotProduct(largest,axis) < 0) largest = -largest;
                axis = largest;
            }
            if (axis.Length > 1e-12) { axis.Normalize(); axis *= weight*angle; }
            double[] error = [translation.X,translation.Y,translation.Z,axis.X,axis.Y,axis.Z];
            var columns = chain.Take(6).Select(j =>
            {
                var z = GraspGeometry.Axis(j,2);
                var v = Vector3D.CrossProduct(z,p-GraspGeometry.Origin(j));
                return new[] {v.X,v.Y,v.Z,z.X*weight,z.Y*weight,z.Z*weight};
            }).ToArray();
            // 正规方程加阻尼，限制近奇异位形单次迭代的关节步长。
            var normal = new double[6,7];
            for (int r = 0; r < 6; r++)
            {
                for (int c = 0; c < 6; c++)
                    normal[r,c] = Dot(columns[r],columns[c])+(r == c ? 16 : 0);
                normal[r,6] = Dot(columns[r],error);
            }
            for (int i = 0; i < 6; i++)
            {
                var divisor = normal[i,i];
                for (int j = i; j <= 6; j++) normal[i,j] /= divisor;
                for (int r = 0; r < 6; r++)
                {
                    if (r == i) continue;
                    var multiple = normal[r,i];
                    for (int j = i; j <= 6; j++) normal[r,j] -= multiple*normal[i,j];
                }
            }
            for (int i = 0; i < 6; i++)
                q[i] = Math.Clamp(q[i]+Math.Clamp(normal[i,6]/radians,-12,12),-360,360);
        }
        return null;
    }

    private static double Dot(double[] a,double[] b)
    {
        double sum = 0;
        for (int i = 0; i < a.Length; i++) sum += a[i]*b[i];
        return sum;
    }

    private static bool Intersects(Point3D a, Point3D b, SceneBox box, double radius)
    {
        double[] start = [a.X,a.Y,a.Z], delta = [b.X-a.X,b.Y-a.Y,b.Z-a.Z];
        double[] min = [box.Min.X,box.Min.Y,box.Min.Z], max = [box.Max.X,box.Max.Y,box.Max.Z];
        double lo = 0, hi = 1;
        for (int i = 0; i < 3; i++)
        {
            double left = min[i]-radius-start[i], right = max[i]+radius-start[i];
            if (Math.Abs(delta[i]) < 1e-9) { if (left > 0 || right < 0) return false; continue; }
            var t = left/delta[i];
            var u = right/delta[i];
            lo = Math.Max(lo,Math.Min(t,u));
            hi = Math.Min(hi,Math.Max(t,u));
            if (lo > hi) return false;
        }
        return true;
    }

    private static bool PartIntersects(double[] pose, Vector3D size, SceneBox box)
    {
        var p = GraspGeometry.Origin(pose);
        var x = GraspGeometry.Axis(pose,0)*size.X/2;
        var y = GraspGeometry.Axis(pose,1)*size.Y/2;
        var z = GraspGeometry.Axis(pose,2)*size.Z/2;
        var r = new Vector3D(Math.Abs(x.X)+Math.Abs(y.X)+Math.Abs(z.X),
            Math.Abs(x.Y)+Math.Abs(y.Y)+Math.Abs(z.Y),Math.Abs(x.Z)+Math.Abs(y.Z)+Math.Abs(z.Z));
        return p.X+r.X > box.Min.X+.1 && p.X-r.X < box.Max.X-.1 &&
            p.Y+r.Y > box.Min.Y+.1 && p.Y-r.Y < box.Max.Y-.1 &&
            p.Z+r.Z > box.Min.Z+.1 && p.Z-r.Z < box.Max.Z-.1;
    }
}
