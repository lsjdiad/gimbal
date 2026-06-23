#include <opencv2/opencv.hpp>
#include "camera.hpp"
#include "MvCameraControl.h"

using namespace cv;

Camera::Camera()
{
    memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
    nRet = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &stDeviceList);
    if (MV_OK != nRet || stDeviceList.nDeviceNum == 0)
    {
        std::cerr << "未找到相机或枚举失败！" << std::endl;
        return;
    }

    nRet = MV_CC_CreateHandle(&handle, stDeviceList.pDeviceInfo[0]);
    if (MV_OK != nRet)
    {
        std::cerr << "创建句柄失败！" << std::endl;
        return;
    }

    nRet = MV_CC_OpenDevice(handle);
    if (MV_OK != nRet)
    {
        std::cerr << "打开设备失败！" << std::endl;
        MV_CC_DestroyHandle(handle);
        return;
    }

    // GigE 相机：把包大小设为最大，减少传输次数
    if (stDeviceList.pDeviceInfo[0]->nTLayerType == MV_GIGE_DEVICE)
    {
        int nPacketSize = MV_CC_GetOptimalPacketSize(handle);
        if (nPacketSize > 0)
            MV_CC_SetIntValue(handle, "GevSCPSPacketSize", nPacketSize);
    }

    // 直接让相机输出 Mono8——后续算法本来就要转灰度，省掉 Bayer→BGR→Gray 两次转换
    // 若需要彩色显示，把下一行注释掉，再取消下下行注释
    MV_CC_SetEnumValueByString(handle, "PixelFormat", "Mono8");
    // MV_CC_SetEnumValueByString(handle, "PixelFormat", "BayerRG8");

    // 关闭自动曝光/增益
    MV_CC_SetEnumValue(handle, "ExposureAuto", 0);
    MV_CC_SetEnumValue(handle, "GainAuto", 0);
    // 曝光时间是帧率的硬上限：1/曝光秒 = 最大 FPS
    // 5 ms ⇒ 最大 200 FPS；3 ms ⇒ 最大 333 FPS。请按实际光照调到刚刚不过曝
    MV_CC_SetFloatValue(handle, "ExposureTime", 5000.0);
    MV_CC_SetFloatValue(handle, "Gain", 10.0);

    // 显式启用帧率上限，封顶 250 FPS
    // 实际帧率 = min(1/曝光, 250)，所以同时受曝光时间和这个值约束
    MV_CC_SetBoolValue(handle, "AcquisitionFrameRateEnable", true);
    MV_CC_SetFloatValue(handle, "AcquisitionFrameRate", 250.0f);

    // 连续采集模式
    nRet = MV_CC_SetEnumValue(handle, "TriggerMode", 0);
    if (MV_OK != nRet)
        std::cerr << "设置连续模式失败（可能已是连续模式）" << std::endl;

    nRet = MV_CC_StartGrabbing(handle);
    if (MV_OK != nRet)
    {
        std::cerr << "开始取流失败！" << std::endl;
        MV_CC_CloseDevice(handle);
        MV_CC_DestroyHandle(handle);
        return;
    }
    opened = true;

    // 启动后台抓帧线程
    grabThread = std::thread(&Camera::grabLoop, this);
}

Camera::~Camera()
{
    stopFlag.store(true);
    if (grabThread.joinable())
        grabThread.join();
    if (opened)
    {
        MV_CC_StopGrabbing(handle);
        MV_CC_CloseDevice(handle);
        MV_CC_DestroyHandle(handle);
    }
}

bool Camera::isOpened() const
{
    return opened;
}

// 抓帧线程：尽可能快地把帧塞进 latestFrame，主线程只取最新的
void Camera::grabLoop()
{
    while (!stopFlag.load())
    {
        MV_FRAME_OUT stImageInfo = {0};
        int ret = MV_CC_GetImageBuffer(handle, &stImageInfo, 100);
        if (MV_OK != ret)
            continue;

        Mat tmp;
        bool ok = ConvertHikFrameToMat(stImageInfo, tmp);
        MV_CC_FreeImageBuffer(handle, &stImageInfo);

        if (!ok)
            continue;

        {
            std::lock_guard<std::mutex> lock(frameMtx);
            latestFrame = std::move(tmp); // move，无拷贝
            hasNewFrame = true;
        }
        frameCv.notify_one();
    }
}

bool Camera::getFrame(Mat &img)
{
    if (!opened)
        return false;
    std::unique_lock<std::mutex> lock(frameMtx);
    // 等待"有新帧"，但不会无限阻塞
    if (!frameCv.wait_for(lock, std::chrono::milliseconds(100),
                          [this] { return hasNewFrame || stopFlag.load(); }))
        return false;
    if (!hasNewFrame)
        return false;
    img = std::move(latestFrame); // move，避免 clone
    hasNewFrame = false;
    return true;
}

bool Camera::ConvertHikFrameToMat(MV_FRAME_OUT &stImageInfo, Mat &img)
{
    int width = stImageInfo.stFrameInfo.nWidth;
    int height = stImageInfo.stFrameInfo.nHeight;
    unsigned char *data = stImageInfo.pBufAddr;
    MvGvspPixelType pixelType = stImageInfo.stFrameInfo.enPixelType;

    if (pixelType == PixelType_Gvsp_Mono8)
    {
        // 必须 clone，否则 SDK 释放 buffer 后内存失效
        img = Mat(height, width, CV_8UC1, data).clone();
        return true;
    }
    else if (pixelType == PixelType_Gvsp_RGB8_Packed)
    {
        // 直接从 SDK buffer cvtColor 到新 Mat，省掉一次 clone
        Mat src(height, width, CV_8UC3, data);
        cvtColor(src, img, COLOR_RGB2BGR);
        return true;
    }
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
        std::cerr << "不支持的像素格式: " << pixelType << std::endl;
        return false;
    }
}
