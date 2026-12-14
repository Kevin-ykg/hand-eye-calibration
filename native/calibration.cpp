#include <optional>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/charuco_detector.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <mutex>
#include <limits>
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

static void configure_detection_threads()
{
    // 上位机并行处理帧。限制 OpenCV 内部线程，避免两层线程争用。
    static std::once_flag configured;
    std::call_once(configured, [] { setNumThreads(1); });
}

static bool find_grid_corners(const Mat& gray, Size pattern, bool prefer_full_resolution,
                              std::vector<Point2f>& marks)
{
    constexpr int flags = CALIB_CB_ADAPTIVE_THRESH | CALIB_CB_NORMALIZE_IMAGE;
    // 仅估计内参时优先在原图确定点位。缩小后的初值偏离太远时，局部亚像素搜索可能收敛到其他边缘。
    if (prefer_full_resolution && findChessboardCorners(gray, pattern, marks, flags))
        return true;

    Mat reduced;
    resize(gray, reduced, Size(), .5, .5, INTER_AREA);
    if (findChessboardCorners(reduced, pattern, marks, flags | CALIB_CB_FAST_CHECK))
    {
        // 映射像素中心，再由调用方在原图上做亚像素细化。
        for (auto& point : marks) { point.x = point.x * 2 + .5f; point.y = point.y * 2 + .5f; }
        return true;
    }
    return !prefer_full_resolution && findChessboardCorners(gray, pattern, marks, flags | CALIB_CB_FAST_CHECK);
}

// 取每格中央的九个样本，降低孤立像素与棋盘边界的影响。
template<typename PointAt>
static std::optional<double> cell_median(const Mat& gray, PointAt point_at)
{
    double samples[9];
    for (int i = 0; i < 9; ++i)
    {
        const Point2f p = point_at(i);
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) return std::nullopt;
        const int u = cvRound(p.x), v = cvRound(p.y);
        if (u < 0 || u >= gray.cols || v < 0 || v >= gray.rows) return std::nullopt;
        samples[i] = gray.at<unsigned char>(v,u);
    }
    std::nth_element(samples,samples+4,samples+9);
    return samples[4];
}

static bool collect_full_board_cells(const Mat& gray, const std::vector<Point2f>& marks, int cols, int rows,
                                std::vector<double> (&levels)[2])
{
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
    size_t index = 0;
    for (int y = -1; y < rows; ++y)
        for (int x = -1; x < cols; ++x)
        {
            auto median = cell_median(gray, [&](int sample) { return projected[index+sample]; });
            if (!median) return false;
            index += 9;
            levels[(x+y+2)%2].push_back(*median);
        }
    return true;
}

static bool collect_inner_cells(const Mat& gray, const std::vector<Point2f>& marks, int cols, int rows,
                                std::vector<double> (&levels)[2])
{
    // 用每格实际检出的四个角做局部插值。边缘畸变较大、外圈贴近画界时，无需向外推算。
    constexpr float offsets[] = { .35f, .5f, .65f };
    for (int y = 0; y+1 < rows; ++y)
        for (int x = 0; x+1 < cols; ++x)
        {
            const auto* p = &marks[y*cols+x];
            auto median = cell_median(gray, [&](int sample) {
                const float u = offsets[sample%3], v = offsets[sample/3];
                return (1-v)*((1-u)*p[0]+u*p[1]) + v*((1-u)*p[cols]+u*p[cols+1]);
            });
            if (!median) return false;
            levels[(x+y)%2].push_back(*median);
        }
    return true;
}

static bool check_chessboard(const Mat& gray, std::vector<Point2f>& marks, int cols, int rows, bool camera_only)
{
    if (marks.size() != static_cast<size_t>(cols*rows)) return false;
    const bool can_orient = (cols+rows)%2 != 0;
    if (!camera_only && !can_orient) return false;

    std::vector<double> levels[2];
    const bool found = camera_only ? collect_inner_cells(gray, marks, cols, rows, levels)
                                   : collect_full_board_cells(gray, marks, cols, rows, levels);
    if (!found || levels[0].empty() || levels[1].empty()) return false;
    for (auto& level : levels) std::sort(level.begin(), level.end());
    const double contrast = levels[0][levels[0].size()/2] - levels[1][levels[1].size()/2];
    const auto& dark = levels[contrast > 0 ? 1 : 0];
    const auto& light = levels[contrast > 0 ? 0 : 1];
    if (light[light.size()/10] - dark[dark.size()-1-dark.size()/10] < 15) return false;
    // 相机内参拟合允许每帧独立的板位姿。手眼求解要求不同帧始终使用同一板坐标原点。
    if (can_orient && contrast > 0) std::reverse(marks.begin(), marks.end());
    return true;
}

// 1 表示成功，0 表示无有效观测，负数表示数值或处理失败。
static int detect_board(const unsigned char* pixels, int width, int height, int cols, int rows,
                        int circles, bool camera_only, double* xy)
{
    try
    {
        configure_detection_threads();
        Mat gray(height, width, CV_8UC1, const_cast<unsigned char*>(pixels));
        std::vector<Point2f> marks;
        if (circles)
        {
            if (!findCirclesGrid(gray, Size(cols, rows), marks, CALIB_CB_ASYMMETRIC_GRID))
                return 0;
        }
        else
        {
            if (!find_grid_corners(gray, Size(cols, rows), camera_only, marks)) return 0;
            cornerSubPix(gray, marks, Size(4,4), Size(-1,-1),
                         TermCriteria(TermCriteria::EPS | TermCriteria::COUNT, 35, .001));
            if (!check_chessboard(gray, marks, cols, rows, camera_only)) return -2;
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

API he_detect(const unsigned char* pixels, int width, int height, int cols, int rows,
              int circles, double* xy)
{
    return detect_board(pixels,width,height,cols,rows,circles,false,xy);
}

API he_detect_camera(const unsigned char* pixels, int width, int height, int cols, int rows,
                     int circles, double* xy)
{
    return detect_board(pixels,width,height,cols,rows,circles,true,xy);
}

API he_detect_charuco(const unsigned char* pixels, int width, int height, int cols, int rows,
                       double square_mm, double marker_mm, int dictionary, double* xy)
{
    try
    {
        configure_detection_threads();
        const Mat gray(height,width,CV_8UC1,const_cast<unsigned char*>(pixels));
        const Size inner(cols,rows);
        std::vector<Point2f> grid;
        if (!findChessboardCornersSB(gray,inner,grid,CALIB_CB_NORMALIZE_IMAGE))
        {
            if (!findChessboardCorners(gray,inner,grid,CALIB_CB_ADAPTIVE_THRESH | CALIB_CB_NORMALIZE_IMAGE))
                return 0;
            cornerSubPix(gray,grid,Size(4,4),Size(-1,-1),TermCriteria(TermCriteria::EPS | TermCriteria::COUNT,35,.001));
        }
        // 用解码标记确定物理点号，再使用检测出的完整棋盘。定位可覆盖部分标记过曝的画面。
        const aruco::CharucoBoard board(Size(cols+1,rows+1),static_cast<float>(square_mm),
                                       static_cast<float>(marker_mm),aruco::getPredefinedDictionary(dictionary));
        const aruco::CharucoDetector detector(board);
        std::vector<Point2f> anchors;
        std::vector<int> ids;
        detector.detectBoard(gray,anchors,ids);
        if (ids.size() < 4 || ids.size() != anchors.size() || grid.size() != static_cast<size_t>(cols*rows))
            return -2;
        if (std::any_of(ids.begin(),ids.end(),[&](int id) { return id < 0 || id >= cols*rows; })) return -2;
        auto at = [&](int index, int ordering) {
            const int row = index/cols, col = index%cols;
            return grid[((ordering & 1) ? rows-1-row : row)*cols + ((ordering & 2) ? cols-1-col : col)];
        };
        int accepted = -1;
        for (int ordering = 0; ordering < 4; ++ordering)
        {
            double sum = 0;
            for (size_t i = 0; i < ids.size(); ++i)
            {
                Point2f error = at(ids[i],ordering)-anchors[i];
                sum += error.dot(error);
            }
            if (sum/ids.size() > 9) continue;
            if (accepted >= 0) return -2;
            accepted = ordering;
        }
        if (accepted < 0) return -2;
        for (int i = 0; i < rows*cols; ++i)
        {
            const auto p = at(i,accepted);
            xy[2*i] = p.x;
            xy[2*i+1] = p.y;
        }
        return 1;
    }
    catch (...) { return -1; }
}

// 圆点中心向相邻圆心的中垂线采样。边缘 10% 到 90% 的过渡宽度以原图像素计。
static double circle_edge_width(const Mat& gray, const std::vector<Point2f>& points, int cols)
{
    std::vector<double> widths;
    for (size_t i = 0; i < points.size(); ++i)
    {
        for (int offset : {1, cols})
        {
            if ((offset == 1 && (i + 1) % cols == 0) || i + offset >= points.size()) continue;
            const auto delta = points[i + offset] - points[i];
            const double length = norm(delta);
            const int steps = cvRound(length); // 半个中心距，采样步长约半个像素
            if (steps < 6) continue;
            Mat patch;
            std::vector<float> profile;
            for (int j = 0; j <= steps; ++j)
            {
                getRectSubPix(gray, Size(1, 1), points[i] + delta * (0.5f * j / steps), patch, CV_32F);
                profile.push_back(patch.at<float>(0));
            }
            double contrast = profile.back() - profile.front();
            if (std::abs(contrast) < 25) continue;
            auto crossing = [&](double fraction) {
                for (int j = 1; j <= steps; ++j)
                {
                    double left = (profile[j-1]-profile.front())/contrast;
                    double right = (profile[j]-profile.front())/contrast;
                    if (left < fraction && right >= fraction)
                        return (j-1 + (fraction-left)/(right-left)) * length / (2*steps);
                }
                return std::numeric_limits<double>::quiet_NaN();
            };
            double width = crossing(.9) - crossing(.1);
            if (std::isfinite(width) && width > 0) widths.push_back(width);
        }
    }
    if (widths.size() < points.size()/2) return -1;
    auto mid = widths.begin() + widths.size()/2;
    std::nth_element(widths.begin(), mid, widths.end());
    return *mid;
}

// 摄影多样性预检仅使用近似焦距与单帧平面 PnP；不调用内参标定，也不读取机器人位姿。
API he_view_quality(const unsigned char* pixels, int width, int height, const double* xyz,
                    const double* xy, int cols, int rows, int circles, double* metrics)
{
    try
    {
        Mat gray(height,width,CV_8UC1,const_cast<unsigned char*>(pixels));
        auto board = object_points(xyz,cols*rows);
        std::vector<Point2f> points;
        Point3d center(0,0,0);
        for (int j = 0; j < cols*rows; ++j)
        {
            points.emplace_back(static_cast<float>(xy[2*j]),static_cast<float>(xy[2*j+1]));
            center += Point3d(board[j]);
        }
        center *= 1.0/board.size();
        if (circles) metrics[0] = circle_edge_width(gray,points,cols);
        else
        {
            double horizontal = estimateChessboardSharpness(gray,Size(cols,rows),points,.8f,false)[0];
            double vertical = estimateChessboardSharpness(gray,Size(cols,rows),points,.8f,true)[0];
            metrics[0] = std::max(horizontal,vertical);
        }
        double f = std::max(width,height);
        Matx33d k(f,0,(width-1)*.5, 0,f,(height-1)*.5, 0,0,1), rotation;
        Vec3d rv,t;
        if (!solvePnP(board,points,k,noArray(),rv,t)) return 0;
        Rodrigues(rv,rotation);
        double nz = rotation(2,2);
        double sign = nz < 0 ? -1 : 1;
        metrics[1] = std::atan2(sign*rotation(0,2),std::abs(nz)) * 180/CV_PI;
        metrics[2] = std::atan2(sign*rotation(1,2),std::abs(nz)) * 180/CV_PI;
        metrics[3] = (rotation * Vec3d(center.x,center.y,center.z) + t)[2];
        return metrics[3] > 0 && std::all_of(metrics,metrics+4,[](double x){return std::isfinite(x);}) ? 1 : 0;
    }
    catch (const cv::Exception&) { return 0; }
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

API he_intrinsics_model(const double* xyz, const double* xy, int count, int frames,
                        int width, int height, int radial, int tangential, double* k,
                        double* d, double* rms, double* frame_rms)
{
    if (radial < 0 || radial > 3 || (tangential != 0 && tangential != 2)) return -1;
    int flags = tangential == 0 ? CALIB_ZERO_TANGENT_DIST : 0;
    if (radial < 3) flags |= CALIB_FIX_K3;
    if (radial < 2) flags |= CALIB_FIX_K2;
    if (radial < 1) flags |= CALIB_FIX_K1;
    return fit_intrinsics(xyz,xy,count,frames,width,height,k,d,rms,frame_rms,flags);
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

// IPPE 单独列出平面双解。每个候选占 16 个行优先元素，RMS 按检测点的二维距离计算。
API he_pnp_alternatives(const double* xyz, const double* xy, int count, const double* k,
                        const double* d, double* output, double* rms)
{
    try
    {
        auto board = object_points(xyz,count);
        std::vector<Point2f> measured;
        for (int i = 0; i < count; ++i)
            measured.emplace_back(static_cast<float>(xy[2*i]),static_cast<float>(xy[2*i+1]));
        std::vector<Vec3d> axes, offsets;
        solvePnPGeneric(board,measured,Matx33d(k),Vec<double,8>(d),axes,offsets,false,SOLVEPNP_IPPE);
        int valid = 0;
        for (size_t trial = 0; trial < axes.size() && valid < 2; ++trial)
        {
            Matx33d r;
            Rodrigues(axes[trial],r);
            const Pose pose = pack(r,offsets[trial]);
            if (!checkRange(Mat(pose)) || std::any_of(board.begin(),board.end(),[&](const Point3f& p)
                { return (pose * Vec4d(p.x,p.y,p.z,1))[2] <= 0; })) continue;
            std::vector<Point2f> projection;
            projectPoints(board,axes[trial],offsets[trial],Matx33d(k),Vec<double,8>(d),projection);
            const auto error = norm(projection,measured,NORM_L2) / std::sqrt(count);
            if (!std::isfinite(error)) continue;
            std::copy_n(pose.val,16,output+16*valid);
            rms[valid++] = error;
        }
        return valid;
    }
    catch (...) { return -1; }
}

// 原图单点反畸变，输出深度为 1 的相机射线坐标 x/y。托管端正向投影检查收敛。
API he_unproject(const double* uv, const double* k, const double* d, double* xy)
{
    try
    {
        const std::vector<Point2d> source{Point2d(uv[0],uv[1])};
        std::vector<Point2d> ray;
        undistortPoints(source,ray,Matx33d(k),Vec<double,8>(d),noArray(),noArray(),
                        TermCriteria(TermCriteria::COUNT | TermCriteria::EPS,50,1e-9));
        xy[0] = ray[0].x;
        xy[1] = ray[0].y;
        return std::isfinite(xy[0]) && std::isfinite(xy[1]) ? 1 : 0;
    }
    catch (...) { return -1; }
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

// 每行和每列分别拟合一条直线。合并所有角点的垂直距离，每点分别在行、列中各统计一次。
static double grid_line_rms(const std::vector<Point2f>& points, int cols, int rows)
{
    double sum = 0;
    auto add_line = [&](int first, int stride, int length) {
        std::vector<Point2f> line;
        for (int j = 0; j < length; ++j) line.push_back(points[first + j*stride]);
        Vec4f fit;
        fitLine(line,fit,DIST_L2,0,.01,.01);
        for (const auto& p : line)
        {
            double error = (p.x-fit[2])*fit[1] - (p.y-fit[3])*fit[0];
            sum += error*error;
        }
    };
    for (int row = 0; row < rows; ++row) add_line(row*cols,1,cols);
    for (int col = 0; col < cols; ++col) add_line(col,cols,rows);
    return std::sqrt(sum/(2.0*points.size()));
}

API he_grid_straightness(const double* xy, int cols, int rows, const double* k, const double* d,
                        double* raw_rms, double* corrected_rms)
{
    try
    {
        if (!xy || !k || !d || !raw_rms || !corrected_rms || cols < 3 || rows < 3 || cols > 40 || rows > 40)
            return 0;
        std::vector<Point2f> raw, corrected;
        for (int j = 0; j < cols*rows; ++j)
            raw.emplace_back(static_cast<float>(xy[2*j]),static_cast<float>(xy[2*j+1]));
        // P=K 与预览图使用相同的输出像素坐标。校正后重新拟合直线，允许其位置和方向变化。
        undistortPoints(raw,corrected,Matx33d(k),Vec<double,8>(d),noArray(),Matx33d(k));
        *raw_rms = grid_line_rms(raw,cols,rows);
        *corrected_rms = grid_line_rms(corrected,cols,rows);
        return std::isfinite(*raw_rms) && std::isfinite(*corrected_rms) ? 1 : 0;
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

// 奇异值表示相对旋转向量在三条主方向上的综合激励（rad）。
static Mat rotation_excitation(const std::vector<Mat>& rotations)
{
    int count = static_cast<int>(rotations.size());
    Mat excitation(count-1,3,CV_64F), singular;
    for (int i = 1; i < count; ++i)
    {
        Vec3d axis;
        Rodrigues(rotations[0].t()*rotations[i],axis);
        std::copy_n(axis.val,3,excitation.ptr<double>(i-1));
    }
    SVD::compute(excitation,singular);
    return singular;
}

API he_rotation_excitation(const double* robot, int count, int fixed_camera, double* degrees)
{
    try
    {
        if (count < 4) return 0;
        std::vector<Mat> rotations;
        for (int i = 0; i < count; ++i)
        {
            Pose g(robot+16*i);
            if (fixed_camera) g = g.inv(DECOMP_SVD);
            rotations.emplace_back(rotation(g),true);
        }
        const Mat singular = rotation_excitation(rotations);
        for (int i = 0; i < 3; ++i) degrees[i] = singular.at<double>(i)*180/CV_PI;
        return checkRange(singular) ? 1 : -1;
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
        const Mat singular = rotation_excitation(handR);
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


// 仅作对照。数值编码与 OpenCV 枚举解耦，正式入口仍使用 Park。
API he_compare_solver(const double* robot, const double* target, int count, int fixed_camera,
                      int method, double* output)
{
    switch (method)
    {
    case 1: return fit_hand_eye(robot,target,count,fixed_camera,output,CALIB_HAND_EYE_TSAI);
    case 2: return fit_hand_eye(robot,target,count,fixed_camera,output,CALIB_HAND_EYE_ANDREFF);
    case 3: return fit_hand_eye(robot,target,count,fixed_camera,output,CALIB_HAND_EYE_DANIILIDIS);
    default: return 0;
    }
}

// 对 X 和 Y 分别添加局部刚体增量。一个参数单位对应 1 mm 或 1 mrad。
static Pose perturb(const Pose& pose, const double* delta)
{
    Matx33d r;
    Rodrigues(Vec3d(delta+3)*.001,r);
    return pose*pack(r,Vec3d(delta));
}

// 单轮阻尼最小二乘，调用方在迭代之间检查取消。只接收有效训练帧。
// q 为 Q_i 的数组，xy 按帧连续存放，每帧 points 对 u,v。xy_pose 为两个连续的行优先 4x4。
API he_refine_step(const double* q, const double* xyz, const double* xy, int frames, int points,
                   const double* k, const double* d, double* xy_pose, double* damping)
{
    try
    {
        if (frames<5 || points<4 || points>1600) return -1;
        const Pose x(xy_pose), y(xy_pose+16);
        // 单点二维残差使用 Huber 损失，2 px 转折仅为试验设置。
        constexpr double cutoff=2, step=.001;
        auto evaluate=[&](const Pose& a,const Pose& b,int i,Mat& values)
        {
            Pose view=(Pose(q+16*i)*a).inv(DECOMP_SVD)*b;
            if (he_project(xyz,points,view.val,k,d,values.ptr<double>())!=1) return false;
            for (int j=0;j<points*2;++j)
                values.at<double>(j)-=xy[static_cast<size_t>(i)*points*2+j];
            return checkRange(values);
        };
        auto cost=[](double r){return r<=2 ? .5*r*r : 2*(r-1);};
        Mat normal=Mat::zeros(12,12,CV_64F), gradient=Mat::zeros(12,1,CV_64F);
        Mat residual(2*points,1,CV_64F), trial(2*points,1,CV_64F), jac(2*points,12,CV_64F);
        double before=0,after=0;
        for(int i=0;i<frames;++i)
        {
            if (!evaluate(x,y,i,residual)) return -1;
            for(int col=0;col<12;++col)
            {
                double delta[12]={};
                delta[col]=step;
                if(!evaluate(perturb(x,delta),perturb(y,delta+6),i,trial)) return -1;
                subtract(trial,residual,jac.col(col));
                jac.col(col)/=step;
            }
            for(int j=0;j<points*2;j+=2)
            {
                const double r=std::hypot(residual.at<double>(j),residual.at<double>(j+1));
                before+=cost(r);
                if(r>cutoff)
                {
                    double weight=std::sqrt(cutoff/r);
                    jac.rowRange(j,j+2)*=weight;
                    residual.rowRange(j,j+2)*=weight;
                }
            }
            normal+=jac.t()*jac;
            gradient+=jac.t()*residual;
        }
        for(int i=0;i<12;++i) normal.at<double>(i,i)+=*damping*(1+normal.at<double>(i,i));
        Mat delta;
        if(!solve(normal,-gradient,delta,DECOMP_SVD) || !checkRange(delta)) return -1;
        const Pose next_x=perturb(x,delta.ptr<double>()), next_y=perturb(y,delta.ptr<double>()+6);
        for(int i=0;i<frames;++i)
        {
            if(!evaluate(next_x,next_y,i,trial)) {after=before;break;}
            for(int j=0;j<points*2;j+=2) after+=cost(std::hypot(trial.at<double>(j),trial.at<double>(j+1)));
        }
        if(after<before)
        {
            std::copy_n(next_x.val,16,xy_pose);
            std::copy_n(next_y.val,16,xy_pose+16);
            *damping=std::max(1e-10,*damping*.3);
            return before-after<1e-8*(1+before)?0:1;
        }
        *damping*=10;
        return *damping>1e6?0:1;
    }
    catch (...) { return -1; }
}
