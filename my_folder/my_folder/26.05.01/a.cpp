#include <opencv2/opencv.hpp>
#include <vector>
#include "MvCameraControl.h"
#include <iostream>
#include <string>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <thread>
#include <mutex>
#include <atomic>
// 相机内参函数
// double cv::calibrateCamera(
//     vector<vector<Point3f>> objectPoints,  // 棋盘格3D点
//     vector<vector<Point2f>> imagePoints,   // 棋盘格2D点
//     Size imageSize,                        // 图像大小
//     Mat& cameraMatrix,                     // 输出：内参
//     Mat& distCoeffs,                       // 输出：畸变系数
//     vector<Mat>& rvecs,                    // 旋转
//     vector<Mat>& tvecs                     // 平移
// );

using namespace cv;
using namespace std;
std::vector<std::vector<Point3f>> objectPoints;
std::vector<std::vector<Point2f>> imagePoints; // 从左上角开始标定，这个是固定的

float image_uint_length = 20.0f; // 暂定20.0cm

// 定义相机标定板的格式
const Size calibration_size(8, 6); // 横着几个交叉点，竖着几个交叉点
const int max_screenshoots_number = 20;

// ---------- 多线程角点检测共享资源 ----------
mutex mtx;
vector<Point2f> global_corners;      // 最新检测到的角点
bool global_found = false;           // 最新检测是否成功
atomic<bool> new_frame_ready{false}; // 主线程置 true 表示有新帧待检测
Mat global_gray;                     // 待检测的灰度图像（深拷贝）
atomic<bool> exit_flag{false};       // 通知子线程退出

// 检测线程函数
void detectionThread(const Size &boardSize)
{
    while (!exit_flag)
    {
        if (new_frame_ready.load())
        {
            Mat gray;
            {
                std::lock_guard<std::mutex> lock(mtx);
                gray = global_gray.clone();
            }
            // 检测
            std::vector<Point2f> corners;
            bool found = findChessboardCorners(gray, boardSize, corners,
                                               CALIB_CB_ADAPTIVE_THRESH | CALIB_CB_NORMALIZE_IMAGE | CALIB_CB_FAST_CHECK);
            if (found)
            {
                cornerSubPix(gray, corners, Size(11, 11), Size(-1, -1),
                             TermCriteria(TermCriteria::EPS + TermCriteria::COUNT, 30, 0.001));
            }
            // 更新全局变量
            {
                std::lock_guard<std::mutex> lock(mtx);
                global_corners = corners;
                global_found = found;
            }
            new_frame_ready = false; // 完成
        }
        else
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
}

// 将 cv::Mat 转为 vector<vector<double>>
vector<vector<double>> matToVector(const Mat &m)
{
    vector<vector<double>> result(m.rows, vector<double>(m.cols));
    for (int r = 0; r < m.rows; r++)
        for (int c = 0; c < m.cols; c++)
            result[r][c] = m.at<double>(r, c);
    return result;
}

// 将畸变系数（1×N或N×1）转为 vector<double>
vector<double> distCoeffsToVector(const Mat &d)
{
    vector<double> result;
    for (int i = 0; i < d.total(); i++)
        result.push_back(d.at<double>(i));
    return result;
}

void calu_3DPoints()
{
    std::vector<Point3f> obj;
    for (int j = 0; j < calibration_size.height; j++)
    {
        for (int i = 0; i < calibration_size.width; i++)
        {
            obj.push_back(Point3f(i * image_uint_length, j * image_uint_length, 0)); //
        }
    }
    // 预先生成20组3D点（匹配20张图片，修复标定尺寸匹配BUG）
    for (int i = 0; i < max_screenshoots_number; i++)
    {
        objectPoints.push_back(obj);
    }
}

// （deepseek）*********将海康图像数据转换为 OpenCV Mat（支持 Mono8 和 RGB8，其他格式暂直接失败）***********
bool ConvertHikFrameToMat(MV_FRAME_OUT &stImageInfo, Mat &img)
{
    int width = stImageInfo.stFrameInfo.nWidth;   // 图像宽
    int height = stImageInfo.stFrameInfo.nHeight; // 图像高
    unsigned char *data = stImageInfo.pBufAddr;
    MvGvspPixelType pixelType = stImageInfo.stFrameInfo.enPixelType;

    // 1. 灰度图（8 位灰度图）
    if (pixelType == PixelType_Gvsp_Mono8)
    {
        img = Mat(height, width, CV_8UC1, data).clone();
        return true;
    }
    // 2. 彩色 RGB
    else if (pixelType == PixelType_Gvsp_RGB8_Packed)
    {
        img = Mat(height, width, CV_8UC3, data).clone();
        cvtColor(img, img, COLOR_RGB2BGR);
        return true;
    }
    // 3. Bayer 格式（常见的四种）
    else if (pixelType == PixelType_Gvsp_BayerRG8)
    {
        Mat bayer(height, width, CV_8UC1, data);
        cvtColor(bayer, img, COLOR_BayerRG2BGR);
        return true;
    }
    else if (pixelType == PixelType_Gvsp_BayerGR8)
    {
        Mat bayer(height, width, CV_8UC1, data);
        cvtColor(bayer, img, COLOR_BayerGR2BGR);
        return true;
    }
    else if (pixelType == PixelType_Gvsp_BayerGB8)
    {
        Mat bayer(height, width, CV_8UC1, data);
        cvtColor(bayer, img, COLOR_BayerGB2BGR);
        return true;
    }
    else if (pixelType == PixelType_Gvsp_BayerBG8)
    {
        Mat bayer(height, width, CV_8UC1, data);
        cvtColor(bayer, img, COLOR_BayerBG2BGR);
        return true;
    }
    else
    {
        cerr << "不支持的像素格式: " << pixelType << endl;
        return false;
    }
}

int main(int argc, char *argv[])
{
    calu_3DPoints();

    // ========== 海康相机初始化 ==========
    void *handle = nullptr; // 相机的“操作钥匙”（句柄） 只用来标记「你要操作哪一台相机」
    int nRet = MV_OK;       // 用来接收SDK返回值，判断成功失败

    // 枚举设备
    MV_CC_DEVICE_INFO_LIST stDeviceList;                                     // 用来存放找到的所有相机信息
    memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));                // 清空相机名单，避免残留脏数据，保证查找准确
    nRet = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &stDeviceList); // 扫描所有连接的海康相机
    // 查找失败 或者 没找到相机
    if (MV_OK != nRet || stDeviceList.nDeviceNum == 0)
    {
        cerr << "未找到相机或枚举失败！" << endl;
        return -1;
    }

    // 选择第一个设备创建句柄
    nRet = MV_CC_CreateHandle(&handle, stDeviceList.pDeviceInfo[0]);
    if (MV_OK != nRet)
    {
        cerr << "创建句柄失败！" << endl;
        return -1;
    }

    // 打开设备
    nRet = MV_CC_OpenDevice(handle);
    if (MV_OK != nRet)
    {
        cerr << "打开设备失败！" << endl;
        MV_CC_DestroyHandle(handle);
        return -1;
    }

    // 关闭自动曝光/增益，改用手动值
    MV_CC_SetEnumValue(handle, "ExposureAuto", 0);
    MV_CC_SetEnumValue(handle, "GainAuto", 0);
    MV_CC_SetFloatValue(handle, "ExposureTime", 30000.0); // 30ms
    MV_CC_SetFloatValue(handle, "Gain", 10.0);

    //     // 开始取流
    // // 设置曝光时间（单位：微秒，范围因相机而异，一般 10000~500000）
    // MV_CC_SetFloatValue(handle, "ExposureTime", 30000.0); // 30ms
    // // 设置增益（0.0~24.0，越大画面越亮但噪点增多）
    // MV_CC_SetFloatValue(handle, "Gain", 10.0);

    // 设置为连续采集模式（TriggerMode = 0）
    nRet = MV_CC_SetEnumValue(handle, "TriggerMode", 0);
    if (MV_OK != nRet)
        cerr << "设置连续模式失败（可能已是连续模式）" << endl;

    // 开始采集图像、发送数据
    nRet = MV_CC_StartGrabbing(handle);
    if (MV_OK != nRet)
    {
        cerr << "开始取流失败！" << endl;
        MV_CC_CloseDevice(handle);
        MV_CC_DestroyHandle(handle);
        return -1;
    }

    // ---------- 启动检测线程 ----------
    thread det_thread(detectionThread, calibration_size);

    Mat test_picture;
    int collect_number = 0; // 收集的图像

    // 计算帧率
    int64 tick_prev = getTickCount();
    double fps = 0.0;

    Size imageSize; // 用于保存图像尺寸，供标定使用
    namedWindow("相机标定参数", WINDOW_AUTOSIZE);

    Mat cameraMatrix;       // 输出：内参
    Mat distCoeffs;         // 输出：畸变系数
    std::vector<Mat> rvecs; // 旋转
    std::vector<Mat> tvecs; // 平移

    // 海康结构体 → 存放一帧原始图像数据
    MV_FRAME_OUT stImageInfo = {0};
    // 想要得到内参和畸变系数，我需要得到棋盘格的3d座标点和2d座标点

    while (true)
    {
        // 从海康相机获取一帧
        nRet = MV_CC_GetImageBuffer(handle, &stImageInfo, 1000);
        if (nRet != MV_OK)
        {
            // 超时或错误，继续尝试
            continue;
        }

        // 转换为 OpenCV Mat
        if (!ConvertHikFrameToMat(stImageInfo, test_picture))
        {
            MV_CC_FreeImageBuffer(handle, &stImageInfo); // 释放相机的内存空间
            continue;
        }
        // 立即释放海康缓存（数据已克隆到 test_picture）
        MV_CC_FreeImageBuffer(handle, &stImageInfo);

        imageSize = test_picture.size();
        Mat gray;
        if (test_picture.channels() == 1)
            gray = test_picture; // 本身就是灰度
        else
        {
            cvtColor(test_picture, gray, COLOR_BGR2GRAY);
        }

        // 提交新任务到检测线程（仅当线程空闲时）
        if (!new_frame_ready.load())
        {
            {
                lock_guard<mutex> lock(mtx);
                global_gray = gray.clone(); // 必须深拷贝，因为 gray 可能随 test_picture 改变
            }
            new_frame_ready.store(true); // 通知线程有新帧
        }

        // 读取最新的检测结果（加锁）
        bool found = false;
        vector<Point2f> corners;
        {
            lock_guard<mutex> lock(mtx);
            found = global_found;
            corners = global_corners;
        }

        if (found)
        {
            // 画出角点
            drawChessboardCorners(test_picture, calibration_size, corners, found);
        }

        int64 tick_now = getTickCount();
        double freq = getTickFrequency();
        fps = freq / (tick_now - tick_prev);
        tick_prev = tick_now;
        cout << "FPS：" << fps << endl;

        std::string text = "has collected: " + to_string(collect_number) + "/" + to_string(max_screenshoots_number) + " pictures";
        putText(test_picture, text, Point(20, 40), FONT_HERSHEY_SIMPLEX, 1.2, Scalar(0, 255, 0), 2);
        imshow("相机标定参数", test_picture);

        int key = waitKey(1);
        if (key == 27) // 按下ESC
        {
            break;
        }
        if (key == 's' && collect_number < max_screenshoots_number)
        {
            // 对当前灰度图做一次同步检测，保证角点与图像完全一致
            vector<Point2f> cur_corners;
            bool found_cur = findChessboardCorners(
                gray, calibration_size, cur_corners,
                CALIB_CB_ADAPTIVE_THRESH | CALIB_CB_NORMALIZE_IMAGE | CALIB_CB_FAST_CHECK);
            if (found_cur)
            {
                cornerSubPix(gray, cur_corners, Size(11, 11), Size(-1, -1),
                             TermCriteria(TermCriteria::EPS + TermCriteria::COUNT, 30, 0.001));

                // 保存这一帧的角点和图像（如果需要可以保存图像，但这里只存角点足够了）
                imagePoints.push_back(cur_corners);
                collect_number++;

                // 同时更新全局角点，让绘制也跟随当前帧显示
                {
                    lock_guard<mutex> lock(mtx);
                    global_corners = cur_corners;
                    global_found = true;
                }
                cout << "采集第 " << collect_number << " 张图像" << endl;
            }
            else
            {
                cout << "未检测到棋盘格，请调整角度" << endl;
            }
        }
        if (collect_number == max_screenshoots_number)
        {
            std::cout << "已收集够20张图片" << std::endl;
            break;
        }
    }

    // ---------- 退出处理 ----------
    exit_flag.store(true); // 通知检测线程退出
    det_thread.join();     // 等待线程结束

    // 停止取流并关闭相机
    MV_CC_StopGrabbing(handle);
    MV_CC_CloseDevice(handle);
    MV_CC_DestroyHandle(handle);

    // 标定成功后，保存为yaml文件
    if (imagePoints.size() == max_screenshoots_number)
    {
        double rms = calibrateCamera(
            objectPoints,
            imagePoints,
            imageSize,
            cameraMatrix,
            distCoeffs,
            rvecs,
            tvecs);
        cout << "重投影误差: " << rms << endl;
        cout << "内参矩阵:\n"
             << cameraMatrix << endl;
        cout << "畸变系数:\n"
             << distCoeffs << endl;

        // 用 yaml-cpp 构建节点
        YAML::Node config;
        config["image_width"] = imageSize.width;
        config["image_height"] = imageSize.height;
        config["chessboard_rows"] = calibration_size.height;
        config["chessboard_cols"] = calibration_size.width;
        config["reprojection_error"] = rms;

        // 内参矩阵
        YAML::Node camMatNode;
        camMatNode["rows"] = cameraMatrix.rows;
        camMatNode["cols"] = cameraMatrix.cols;
        camMatNode["data"] = matToVector(cameraMatrix);
        config["camera_matrix"] = camMatNode;

        // 畸变系数
        YAML::Node distNode;
        distNode["size"] = distCoeffs.total();
        distNode["data"] = distCoeffsToVector(distCoeffs);
        config["dist_coeffs"] = distNode;

        // 写入文件
        std::ofstream fout("../config/camera.yaml");
        fout << config;
        fout.close();
        cout << "参数已保存到 camera.yaml" << endl;
    }

    destroyAllWindows();
}