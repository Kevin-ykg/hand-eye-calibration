#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <mutex>
#include <vector>

#define API extern "C" __declspec(dllexport) int __cdecl
using namespace cv;
using Pose = Matx44d;

// 托管端拥有所有缓冲区。数组按行优先排列，原生调用同步，结束后不保留指针。
static Pose pack(const Matx33d& rotation, const Vec3d& translation)
{
    Pose pose = Pose::eye();
    for (int y = 0; y < 3; ++y)
    {
        for (int x = 0; x < 3; ++x) pose(y, x) = rotation(y, x);
        pose(y, 3) = translation[y];
    }
    return pose;
}

static Matx33d rotation(const Pose& pose)
{
    return Matx33d(pose(0,0), pose(0,1), pose(0,2),
                   pose(1,0), pose(1,1), pose(1,2),
                   pose(2,0), pose(2,1), pose(2,2));
}

static Vec3d translation(const Pose& pose)
{
    return Vec3d(pose(0,3), pose(1,3), pose(2,3));
}

static std::vector<Point3f> object_points(const double* xyz, int count)
{
    std::vector<Point3f> points;
    for (int i = 0; i < count; ++i)
        points.emplace_back(static_cast<float>(xyz[3*i]), static_cast<float>(xyz[3*i+1]),
                            static_cast<float>(xyz[3*i+2]));
    return points;
}

// 1 表示成功，0 表示无有效观测，负数表示数值或处理失败。
API he_detect(const unsigned char* pixels, int width, int height, int cols, int rows,
              int circles, double* xy)
{
    try
    {
        // 上位机并行处理帧。限制 OpenCV 内部线程，避免两层线程争用。
        static std::once_flag thread_configuration;
        std::call_once(thread_configuration, [] { setNumThreads(1); });
        Mat gray(height, width, CV_8UC1, const_cast<unsigned char*>(pixels));
        std::vector<Point2f> marks;
        if (circles)
        {
            if (!findCirclesGrid(gray, Size(cols, rows), marks, CALIB_CB_ASYMMETRIC_GRID))
                return 0;
        }
        else
        {
            // 小工作站棋盘只占整幅图的一部分。先尝试快速检测，再以原始分辨率精化。
            Mat reduced;
            resize(gray, reduced, Size(), .5, .5, INTER_AREA);
            if (findChessboardCorners(reduced, Size(cols, rows), marks,
                CALIB_CB_ADAPTIVE_THRESH | CALIB_CB_NORMALIZE_IMAGE | CALIB_CB_FAST_CHECK))
            {
                for (auto& point : marks) { point.x = point.x * 2 + .5f; point.y = point.y * 2 + .5f; }
            }
            else if (!findChessboardCorners(gray, Size(cols, rows), marks,
                CALIB_CB_ADAPTIVE_THRESH | CALIB_CB_NORMALIZE_IMAGE | CALIB_CB_FAST_CHECK))
                return 0;
            cornerSubPix(gray, marks, Size(4,4), Size(-1,-1),
                         TermCriteria(TermCriteria::EPS | TermCriteria::COUNT, 35, .001));
            // 行列一奇一偶时，黑白格的灰度极性可固定板坐标的 180° 方向。
            // 用所有内格中心的黑白差抵抗阴影，并拒绝无法判别方向的图像。
            if ((cols + rows) % 2 == 0) return -2;
            std::vector<Point2f> grid, centers, projected;
            for (int y = 0; y < rows; ++y)
                for (int x = 0; x < cols; ++x) grid.emplace_back(static_cast<float>(x), static_cast<float>(y));
            constexpr float offsets[] = { .35f, .5f, .65f };
            for (int y = -1; y < rows; ++y)
                for (int x = -1; x < cols; ++x)
                    for (float dy : offsets)
                        for (float dx : offsets)
                            centers.emplace_back(x+dx, y+dy);
            perspectiveTransform(centers, projected, findHomography(grid, marks));
            std::vector<double> levels[2];
            size_t index = 0;
            for (int y = -1; y < rows; ++y)
                for (int x = -1; x < cols; ++x)
                {
                    double values[9];
                    for (double& value : values)
                    {
                        const auto p = projected[index++];
                        const int u = cvRound(p.x), v = cvRound(p.y);
                        if (u < 0 || u >= width || v < 0 || v >= height) return -2;
                        value = gray.at<unsigned char>(v,u);
                    }
                    std::nth_element(values, values+4, values+9);
                    levels[(x+y+2)%2].push_back(values[4]);
                }
            // 核验包括边缘在内的完整棋盘。仅检测内角点可能把背景纹理误判为标定板。
            for (auto& level : levels) std::sort(level.begin(), level.end());
            const double contrast = levels[0][levels[0].size()/2] - levels[1][levels[1].size()/2];
            const auto& dark = levels[contrast > 0 ? 1 : 0];
            const auto& light = levels[contrast > 0 ? 0 : 1];
            if (light[light.size()/10] - dark[dark.size()-1-dark.size()/10] < 15) return -2;
            if (contrast > 0) std::reverse(marks.begin(), marks.end());
        }
        for (size_t i = 0; i < marks.size(); ++i)
        {
            xy[2*i] = marks[i].x;
            xy[2*i+1] = marks[i].y;
        }
        return 1;
    }
    catch (...) { return -1; }
}

// 标定板上各点的 Z 均为 0。OpenCV 用各视图的单应初始化焦距，
// 随后用 LM 联合优化共享内参、畸变及各帧外参，误差的单位为原图像素。
static int fit_intrinsics(const double* xyz, const double* xy, int count, int frames,
                  int width, int height, double* k, double* d, double* rms,
                  double* frame_rms, int flags)
{
    try
    {
        std::vector<std::vector<Point3f>> objects(frames, object_points(xyz, count));
        std::vector<std::vector<Point2f>> images(frames);
        for (int f = 0; f < frames; ++f)
            for (int j = 0; j < count; ++j)
            {
                const int index = 2 * (f * count + j);
                images[f].emplace_back(static_cast<float>(xy[index]), static_cast<float>(xy[index+1]));
            }
        Mat camera, distortion;
        Mat errors;
        std::vector<Mat> rotations, translations;
        *rms = calibrateCamera(objects, images, Size(width, height), camera, distortion,
                               rotations, translations, noArray(), noArray(), errors, flags);
        if (!std::isfinite(*rms) || !checkRange(camera) || !checkRange(distortion) || !checkRange(errors)) return -1;
        std::copy_n(camera.ptr<double>(), 9, k);
        std::fill_n(d, 8, 0.0);
        std::copy_n(distortion.ptr<double>(), 5, d);
        if (frame_rms) std::copy_n(errors.ptr<double>(), frames, frame_rms);
        return 1;
    }
    catch (...) { return -1; }
}

API he_intrinsics_details(const double* xyz, const double* xy, int count, int frames,
                  int width, int height, double* k, double* d, double* rms, double* frame_rms)
{
    return fit_intrinsics(xyz, xy, count, frames, width, height, k, d, rms, frame_rms, 0);
}

// 供精度对照使用。固定六次径向项 k3 为零，减小边缘采样不足时的拟合自由度。
API he_intrinsics_fixed_k3(const double* xyz, const double* xy, int count, int frames,
                  int width, int height, double* k, double* d, double* rms, double* frame_rms)
{
    return fit_intrinsics(xyz, xy, count, frames, width, height, k, d, rms, frame_rms, CALIB_FIX_K3);
}

API he_intrinsics(const double* xyz, const double* xy, int count, int frames,
                  int width, int height, double* k, double* d)
{
    double rms = 0;
    return he_intrinsics_details(xyz, xy, count, frames, width, height, k, d, &rms, nullptr);
}

// 五参数在观测区域外发生径向折返时，用相同图像重新估计 K 与 k1。
API he_intrinsics_radial_k1(const double* xyz, const double* xy, int count, int frames,
                  int width, int height, double* k, double* d, double* rms, double* frame_rms)
{
    return fit_intrinsics(xyz, xy, count, frames, width, height, k, d, rms, frame_rms,
                          CALIB_FIX_K2 | CALIB_FIX_K3 | CALIB_ZERO_TANGENT_DIST);
}

API he_pnp_details(const double* xyz, const double* xy, int count, const double* k,
           const double* d, double* output, double* rotation_vector)
{
    try
    {
        std::vector<Point2f> pixels;
        for (int i = 0; i < count; ++i)
            pixels.emplace_back(static_cast<float>(xy[2*i]), static_cast<float>(xy[2*i+1]));
        Vec3d axis, offset;
        // 平面板的初值由单应分解给出。返回板到相机的变换，平移与板点同为 mm。
        if (!solvePnP(object_points(xyz, count), pixels, Matx33d(k), Vec<double,8>(d), axis, offset,
                      false, SOLVEPNP_ITERATIVE))
            return 0;
        Matx33d r;
        Rodrigues(axis, r);
        const Pose pose = pack(r, offset);
        for (int i = 0; i < count; ++i)
            if ((pose * Vec4d(xyz[3*i], xyz[3*i+1], xyz[3*i+2], 1))[2] <= 0)
                return 0;
        if (!checkRange(Mat(pose))) return -1;
        std::copy_n(pose.val, 16, output);
        if (rotation_vector) std::copy_n(axis.val, 3, rotation_vector);
        return 1;
    }
    catch (...) { return -1; }
}

API he_pnp(const double* xyz, const double* xy, int count, const double* k,
           const double* d, double* output)
{
    return he_pnp_details(xyz, xy, count, k, d, output, nullptr);
}

// 输入输出均为原分辨率、紧密排列的 BGRA8 图像。用原 K 输出，便于同位置比较。
API he_undistort(const unsigned char* pixels, int width, int height,
                 const double* k, const double* d, unsigned char* output)
{
    try
    {
        const Mat source(height, width, CV_8UC4, const_cast<unsigned char*>(pixels));
        Mat target(height, width, CV_8UC4, output);
        undistort(source, target, Matx33d(k), Vec<double,8>(d));
        return 1;
    }
    catch (...) { return -1; }
}

API he_project(const double* xyz, int count, const double* pose, const double* k,
               const double* d, double* xy)
{
    try
    {
        const Pose p(pose);
        std::vector<Point3d> points;
        for (int i = 0; i < count; ++i)
        {
            Point3d point(xyz[3*i], xyz[3*i+1], xyz[3*i+2]);
            if ((p * Vec4d(point.x, point.y, point.z, 1))[2] <= 0) return 0;
            points.push_back(point);
        }
        Vec3d axis;
        // 这里一次投整块板，pose 把板点送到相机。若 xyz 已是相机坐标，传单位 pose。
        Rodrigues(rotation(p), axis);
        std::vector<Point2d> pixels;
        projectPoints(points, axis, translation(p), Matx33d(k), Vec<double,8>(d), pixels);
        for (int i = 0; i < count; ++i) { xy[2*i] = pixels[i].x; xy[2*i+1] = pixels[i].y; }
        return 1;
    }
    catch (...) { return -1; }
}

// 两种安装方式共用相对运动方程。手外模式将 T_基座_末端 取反后送入求解器。
static int fit_hand_eye(const double* robot, const double* target, int count, int fixed_camera,
                        double* output, HandEyeCalibrationMethod method)
{
    try
    {
        if (count < 3) return 0;
        std::vector<Mat> handR, handT, boardR, boardT;
        for (int i = 0; i < count; ++i)
        {
            Pose g(robot + 16*i);
            const Pose c(target + 16*i);
            if (fixed_camera) g = g.inv(DECOMP_SVD);
            handR.emplace_back(rotation(g), true);
            handT.emplace_back(translation(g), true);
            boardR.emplace_back(rotation(c), true);
            boardT.emplace_back(translation(c), true);
        }
        Mat excitation(count-1, 3, CV_64F), singular;
        for (int i = 1; i < count; ++i)
        {
            Vec3d axis;
            Rodrigues(handR[0].t() * handR[i], axis);
            auto* row = excitation.ptr<double>(i-1);
            std::copy_n(axis.val, 3, row);
        }
        SVD::compute(excitation, singular);
        // 第二条独立运动轴的综合激励至少约 1 度。
        if (singular.at<double>(1) < .0174532925) return -2;
        Matx33d r;
        Vec3d t;
        // 用多对相对运动解 AX=XB。手上输出相机到末端，手外输出相机到基座。
        calibrateHandEye(handR, handT, boardR, boardT, r, t, method);
        const Pose result = pack(r, t);
        if (!checkRange(Mat(result)) || std::abs(determinant(r)-1) > 1e-5) return -1;
        std::copy_n(result.val, 16, output);
        return 1;
    }
    catch (...) { return -1; }
}

API he_solve(const double* robot, const double* target, int count, int fixed_camera, double* output)
{
    return fit_hand_eye(robot, target, count, fixed_camera, output, CALIB_HAND_EYE_PARK);
}

API he_solve_horaud(const double* robot, const double* target, int count, int fixed_camera, double* output)
{
    return fit_hand_eye(robot, target, count, fixed_camera, output, CALIB_HAND_EYE_HORAUD);
}

// 用所有去畸变视图做线性三角化，再将重建点拟合到平面。
API he_plane(const double* world_to_camera, const double* xy, int frames, int count,
             const double* k, double* plane_rms, double* image_rms)
{
    try
    {
        Mat points(count, 3, CV_64F);
        const Matx33d camera(k);
        double total_error = 0;
        for (int j = 0; j < count; ++j)
        {
            Mat constraints(2*frames, 4, CV_64F);
            for (int f = 0; f < frames; ++f)
            {
                const Pose pose(world_to_camera + 16*f);
                Matx<double,3,4> p;
                for (int y = 0; y < 3; ++y)
                    for (int x = 0; x < 4; ++x) p(y,x) = pose(y,x);
                p = camera * p;
                const double* pixel = xy + 2*(f*count+j);
                for (int x = 0; x < 4; ++x)
                {
                    constraints.at<double>(2*f, x) = pixel[0]*p(2,x)-p(0,x);
                    constraints.at<double>(2*f+1, x) = pixel[1]*p(2,x)-p(1,x);
                }
            }
            Mat homogeneous;
            SVD::solveZ(constraints, homogeneous);
            if (std::abs(homogeneous.at<double>(3)) < 1e-12) return 0;
            Vec4d point(homogeneous.ptr<double>());
            point /= point[3];
            std::copy_n(point.val, 3, points.ptr<double>(j));
            for (int f = 0; f < frames; ++f)
            {
                Vec4d q = Pose(world_to_camera+16*f) * point;
                if (q[2] <= 0) return 0;
                const Vec3d p = camera * Vec3d(q[0],q[1],q[2]);
                const double* pixel = xy + 2*(f*count+j);
                total_error += std::pow(p[0]/p[2]-pixel[0],2) + std::pow(p[1]/p[2]-pixel[1],2);
            }
        }
        PCA plane(points, Mat(), PCA::DATA_AS_ROW);
        *plane_rms = std::sqrt(std::max(0., plane.eigenvalues.at<double>(2)));
        *image_rms = std::sqrt(total_error/(frames*count));
        return 1;
    }
    catch (...) { return -1; }
}

