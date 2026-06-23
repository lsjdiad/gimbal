#ifndef CAMERA_HPP
#define CAMERA_HPP

#include <opencv2/opencv.hpp>
#include <atomic>
#include <mutex>
#include <thread>
#include <condition_variable>
#include "MvCameraControl.h"

class Camera
{
public:
    Camera();
    ~Camera();

    bool isOpened() const;
    bool getFrame(cv::Mat &img); // 阻塞至下一帧可用，最多等待 100 ms

private:
    void grabLoop();
    bool ConvertHikFrameToMat(MV_FRAME_OUT &stImageInfo, cv::Mat &img);

    void *handle = nullptr;
    int nRet = MV_OK;
    bool opened = false;
    MV_CC_DEVICE_INFO_LIST stDeviceList;

    // 抓帧线程：把相机 I/O 等待与主线程图像处理重叠
    std::thread grabThread;
    std::atomic<bool> stopFlag{false};
    std::mutex frameMtx;
    std::condition_variable frameCv;
    cv::Mat latestFrame;
    bool hasNewFrame = false;
};

#endif
