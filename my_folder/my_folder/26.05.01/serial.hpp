#ifndef SERIAL_HPP
#define SERIAL_HPP

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>

// ============== 共享目标数据 ==============
struct TargetPose
{
    bool  valid    = false;
    float yaw      = 0.0f; // 角度偏差，度
    float pitch    = 0.0f;
    float distance = 0.0f; // 毫米
};

// ============== 二进制通信协议 ==============
// 包头 0xA5 / 包尾 0x5A，CRC16-CCITT-FALSE 覆盖 header...distance
#pragma pack(push, 1)
struct VisionPacket
{
    uint8_t  header;    // 0xA5
    uint8_t  seq;       // 帧序号 0~255 循环
    uint8_t  flag;      // bit0: 目标有效
    float    yaw_err;   // deg
    float    pitch_err; // deg
    float    distance;  // mm
    uint16_t crc16;     // 校验范围: header..distance（offset 0..14）
    uint8_t  tail;      // 0x5A
};
#pragma pack(pop)
static_assert(sizeof(VisionPacket) == 18, "VisionPacket 必须紧密对齐为 18 字节");

constexpr uint8_t  PKT_HEADER = 0xA5;
constexpr uint8_t  PKT_TAIL   = 0x5A;
constexpr uint8_t  FLAG_VALID = 0x01;

// ============== 全局共享对象（在 serial.cpp 中定义） ==============
extern TargetPose             latestTarget;
extern std::mutex             targetMtx;
extern std::condition_variable targetCv;
extern std::atomic<uint64_t>   targetVersion; // 每次更新自增，串口线程据此判断是否有新数据
extern std::atomic<bool>       serialExit;

// ============== 入口 ==============
void serialThread(const std::string &port, int baud);

// ============== 工具函数 ==============
uint16_t crc16_ccitt(const uint8_t *data, std::size_t len);

#endif
