#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>
#include <iostream>
#include <string>
#include <thread>

#include "camera.hpp"
#include "circle.hpp"
#include "serial.hpp"

using namespace cv;

// ============== 同心圆参数 ==============
constexpr double CENTER_DIST_THRESH = 15.0;
constexpr double MAX_CENTER_STD     = 8.0;
constexpr double MIN_DIAMETER_RATIO = 1.5;
constexpr int    MIN_CIRCLES        = 3;

constexpr double REAL_MAX_DIAMETER = 155.0; // 目标真实直径（mm）
constexpr double REAL_MIN_DIAMETER = 28.0;

constexpr int  SERIAL_BAUD = 921600;            // 高波特率，给 250 FPS 留余量
const std::string SERIAL_PORT = "/dev/ttyTHS1";

int main()
{
    // ============== 启动串口线程 ==============
    std::thread serial(serialThread, SERIAL_PORT, SERIAL_BAUD);

    // ============== 读取相机内参 ==============
    const std::string Config_PATH = "../../26.04.28相机内参计/config/camera.yaml";
    YAML::Node root = YAML::LoadFile(Config_PATH);
    if (root.IsNull())
    {
        std::cerr << "未能找到 yaml 配置: " << Config_PATH << std::endl;
        serialExit.store(true, std::memory_order_release);
        targetCv.notify_all();
        if (serial.joinable()) serial.join();
        return -1;
    }

    YAML::Node camera_yaml = root["camera"];
    int YAML_rows = camera_yaml["camera_matrix"]["rows"].as<int>();
    int YAML_cols = camera_yaml["camera_matrix"]["cols"].as<int>();
    auto YAML_cameraMatrix =
        camera_yaml["camera_matrix"]["data"].as<std::vector<std::vector<double>>>();

    Mat cameraMatrix(YAML_rows, YAML_cols, CV_64F);
    for (int i = 0; i < YAML_rows; i++)
        for (int j = 0; j < YAML_cols; j++)
            cameraMatrix.at<double>(i, j) = YAML_cameraMatrix[i][j];

    auto YAML_distCoeffs = camera_yaml["dist_coeffs"]["data"].as<std::vector<double>>();
    Mat  distCoeffs(1, (int)YAML_distCoeffs.size(), CV_64F);
    for (size_t j = 0; j < YAML_distCoeffs.size(); j++)
        distCoeffs.at<double>(0, (int)j) = YAML_distCoeffs[j];

    // ============== 相机 ==============
    Camera my_camera;
    if (!my_camera.isOpened())
    {
        std::cerr << "相机初始化失败" << std::endl;
        serialExit.store(true, std::memory_order_release);
        targetCv.notify_all();
        if (serial.joinable()) serial.join();
        return -1;
    }

    const double fx    = cameraMatrix.at<double>(0, 0);
    const double fy    = cameraMatrix.at<double>(1, 1);
    const double cx    = cameraMatrix.at<double>(0, 2);
    const double cy    = cameraMatrix.at<double>(1, 2);
    const double f_avg = (fx + fy) / 2.0;

    // ============== 复用缓冲区，减少每帧堆分配 ==============
    Mat test_picture, gray, binary;
    std::vector<std::vector<Point2i>> contours;
    std::vector<CircleINFO>           candidates;
    std::vector<std::vector<CircleINFO>> groups;
    std::vector<bool>                 used;
    std::vector<CircleINFO>           bestGroup;
    contours.reserve(64);
    candidates.reserve(32);
    groups.reserve(16);
    used.reserve(32);
    bestGroup.reserve(8);

    const double freq         = getTickFrequency();
    int64        tick_prev    = getTickCount();
    double       fps_smooth   = 0.0;
    int          show_skip    = 0;
    int          print_cnt    = 0;
    constexpr int SHOW_EVERY_N = 3;

    while (true)
    {
        if (!my_camera.getFrame(test_picture))
            continue;

        const bool will_display = (++show_skip >= SHOW_EVERY_N);
        if (will_display) show_skip = 0;

        // 处理用 gray，显示用 BGR；只有要显示这一帧时才补 GRAY2BGR
        if (test_picture.channels() == 1)
        {
            gray = test_picture;
        }
        else
        {
            cvtColor(test_picture, gray, COLOR_BGR2GRAY);
        }
        threshold(gray, binary, 127, 255, THRESH_BINARY);
        findContours(binary, contours, RETR_LIST, CHAIN_APPROX_SIMPLE);

        // ---- 1. 候选圆 ----
        candidates.clear();
        for (auto &contour : contours)
        {
            if (contour.size() < 5) continue;
            if (contourArea(contour) < 500) continue;

            RotatedRect rotRect = fitEllipse(contour);
            const double w = rotRect.size.width;
            const double h = rotRect.size.height;
            const double aspect = (w > h) ? (w / h) : (h / w);
            if (aspect > 1.3) continue;

            candidates.push_back({rotRect.center, std::max(w, h)});
        }

        // ---- 2. 按圆心距离聚类 ----
        groups.clear();
        used.assign(candidates.size(), false);
        for (size_t i = 0; i < candidates.size(); i++)
        {
            if (used[i]) continue;
            std::vector<CircleINFO> group;
            group.push_back(candidates[i]);
            used[i] = true;
            for (size_t j = i + 1; j < candidates.size(); j++)
            {
                if (used[j]) continue;
                if (norm(candidates[i].center - candidates[j].center) < CENTER_DIST_THRESH)
                {
                    group.push_back(candidates[j]);
                    used[j] = true;
                }
            }
            groups.push_back(std::move(group)); // move，避免拷贝
        }

        // ---- 3. 选最佳同心圆组 ----
        bestGroup.clear();
        double bestScore = 0.0;
        for (auto &g : groups)
        {
            if (g.size() < (size_t)MIN_CIRCLES) continue;

            double minD = g[0].diameter, maxD = g[0].diameter;
            for (const auto &c : g)
            {
                if (c.diameter < minD) minD = c.diameter;
                if (c.diameter > maxD) maxD = c.diameter;
            }
            if (maxD < minD * MIN_DIAMETER_RATIO) continue;

            Point2f mean(0, 0);
            for (const auto &c : g) mean += c.center;
            mean /= (int)g.size();

            double var = 0.0;
            for (const auto &c : g)
            {
                const double dx = c.center.x - mean.x;
                const double dy = c.center.y - mean.y;
                var += dx * dx + dy * dy;
            }
            var /= g.size();
            const double stddev = std::sqrt(var);
            if (stddev > MAX_CENTER_STD) continue;

            const double score = (maxD - minD) / (stddev + 1.0);
            if (score > bestScore)
            {
                bestScore = score;
                bestGroup = g;
            }
        }

        // ---- 4. 解算 + 推送共享数据（最小锁粒度 + 通知串口线程） ----
        bool   targetValid = false;
        float  yaw_f = 0.0f, pitch_f = 0.0f, dist_f = 0.0f;
        Point2f finalCenter(0, 0);
        double max_pixel_diameter = 0.0;

        if (!bestGroup.empty())
        {
            for (const auto &c : bestGroup)
            {
                finalCenter += c.center;
                if (c.diameter > max_pixel_diameter)
                    max_pixel_diameter = c.diameter;
            }
            finalCenter *= (1.0f / bestGroup.size());

            const double yaw   = std::atan2(finalCenter.x - cx, fx) * 180.0 / CV_PI;
            const double pitch = std::atan2(finalCenter.y - cy, fy) * 180.0 / CV_PI;
            const double dist  = f_avg * REAL_MAX_DIAMETER / max_pixel_diameter;

            yaw_f = (float)yaw; pitch_f = (float)pitch; dist_f = (float)dist;
            targetValid = true;
        }

        {
            std::lock_guard<std::mutex> lk(targetMtx);
            latestTarget.valid    = targetValid;
            latestTarget.yaw      = yaw_f;
            latestTarget.pitch    = pitch_f;
            latestTarget.distance = dist_f;
        }
        targetVersion.fetch_add(1, std::memory_order_release);
        targetCv.notify_one();

        // ---- 5. 仅在要显示这一帧时才绘图 + imshow ----
        if (will_display)
        {
            // Mono8 → BGR 仅为绘图
            if (test_picture.channels() == 1)
                cvtColor(test_picture, test_picture, COLOR_GRAY2BGR);

            if (targetValid)
            {
                for (const auto &c : bestGroup)
                {
                    RotatedRect r(c.center, Size2f((float)c.diameter, (float)c.diameter), 0);
                    Point2f v[4]; r.points(v);
                    for (int i = 0; i < 4; i++)
                        line(test_picture, v[i], v[(i + 1) % 4], Scalar(0, 255, 0), 2);
                    ellipse(test_picture, r, Scalar(255, 0, 0), 2);
                    circle(test_picture, c.center, 3, Scalar(0, 255, 255), -1);
                }
                const int len = 30;
                line(test_picture, {finalCenter.x - len, finalCenter.y},
                     {finalCenter.x + len, finalCenter.y}, Scalar(0, 0, 255), 2);
                line(test_picture, {finalCenter.x, finalCenter.y - len},
                     {finalCenter.x, finalCenter.y + len}, Scalar(0, 0, 255), 2);
                circle(test_picture, finalCenter, 5, Scalar(0, 0, 255), -1);

                // snprintf 比 std::to_string + 多次 string 拼接快很多，无堆分配
                char info[96];
                std::snprintf(info, sizeof(info),
                              "Yaw:%.1f Pitch:%.1f Dist:%.0fmm  FPS:%.1f",
                              yaw_f, pitch_f, dist_f, fps_smooth);
                putText(test_picture, info, {20, 100},
                        FONT_HERSHEY_SIMPLEX, 0.8, Scalar(0, 255, 0), 2);
            }
            else
            {
                putText(test_picture, "No concentric circles", {20, 60},
                        FONT_HERSHEY_SIMPLEX, 1.0, Scalar(0, 0, 255), 2);
            }

            imshow("binary", binary);
            imshow("a", test_picture);
            if (waitKey(1) == 27) break;
        }

        // ---- 6. FPS ----
        const int64 tick_now = getTickCount();
        const double inst_fps = freq / (tick_now - tick_prev);
        tick_prev = tick_now;
        fps_smooth = (fps_smooth == 0.0) ? inst_fps : (fps_smooth * 0.9 + inst_fps * 0.1);

        if (++print_cnt >= 60)
        {
            print_cnt = 0;
            std::cout << "FPS: " << fps_smooth << std::endl;
        }
    }

    // ============== 收尾 ==============
    serialExit.store(true, std::memory_order_release);
    targetCv.notify_all();
    if (serial.joinable()) serial.join();
    return 0;
}
