#include "serial.hpp"

#include <chrono>
#include <cstddef>
#include <cstring>
#include <iostream>

#include <errno.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

// ============== 全局共享对象定义 ==============
TargetPose              latestTarget;
std::mutex              targetMtx;
std::condition_variable targetCv;
std::atomic<uint64_t>   targetVersion{0};
std::atomic<bool>       serialExit{false};

// ============== CRC16-CCITT-FALSE ==============
// poly = 0x1021, init = 0xFFFF, refIn = false, refOut = false, xorOut = 0x0000
// 用查表法，比按位运算快约 8 倍。下位机 STM32 用同样参数即可。
static uint16_t kCrc16Tbl[256];
static bool     kCrc16TblReady = false;

static void initCrc16Table()
{
    for (uint16_t i = 0; i < 256; i++)
    {
        uint16_t c = i << 8;
        for (int b = 0; b < 8; b++)
            c = (c & 0x8000) ? (c << 1) ^ 0x1021 : (c << 1);
        kCrc16Tbl[i] = c;
    }
    kCrc16TblReady = true;
}

uint16_t crc16_ccitt(const uint8_t *data, std::size_t len)
{
    if (!kCrc16TblReady)
        initCrc16Table();
    uint16_t crc = 0xFFFF;
    for (std::size_t i = 0; i < len; i++)
        crc = (crc << 8) ^ kCrc16Tbl[((crc >> 8) ^ data[i]) & 0xFF];
    return crc;
}

// ============== baud 整数 → termios 宏 ==============
static speed_t baudToSpeed(int baud)
{
    switch (baud)
    {
    case 9600:    return B9600;
    case 19200:   return B19200;
    case 38400:   return B38400;
    case 57600:   return B57600;
    case 115200:  return B115200;
    case 230400:  return B230400;
    case 460800:  return B460800;
    case 921600:  return B921600;
    case 1500000: return B1500000;
    default:
        std::cerr << "[serial] 未知波特率 " << baud << "，默认 921600" << std::endl;
        return B921600;
    }
}

// ============== 串口配置 ==============
static bool configurePort(int fd, int baud)
{
    struct termios tty;
    if (tcgetattr(fd, &tty) != 0)
    {
        std::cerr << "[serial] tcgetattr 失败: " << strerror(errno) << std::endl;
        return false;
    }

    // raw 模式：清掉所有行规则、回显、信号、字符替换、流控
    cfmakeraw(&tty);

    speed_t spd = baudToSpeed(baud);
    cfsetispeed(&tty, spd);
    cfsetospeed(&tty, spd);

    // 8N1 + 收发使能 + 忽略 modem 控制线
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
    tty.c_cflag |= CS8;

    // 输入：彻底关闭软件流控和换行翻译
    tty.c_iflag &= ~(IXON | IXOFF | IXANY | INLCR | IGNCR | ICRNL | BRKINT | ISTRIP | PARMRK);

    // 输出：禁止内核后处理（否则 0x0A 可能被改成 0x0D 0x0A）
    tty.c_oflag &= ~OPOST;

    // 本地：不回显、不行缓冲、不处理信号
    tty.c_lflag &= ~(ECHO | ECHOE | ECHONL | ICANON | ISIG | IEXTEN);

    // read 行为：非阻塞返回（这里只用 write，仅作完整性配置）
    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 0;

    tcflush(fd, TCIOFLUSH);
    if (tcsetattr(fd, TCSANOW, &tty) != 0)
    {
        std::cerr << "[serial] tcsetattr 失败: " << strerror(errno) << std::endl;
        return false;
    }
    return true;
}

// ============== 全量写入（write 可能短写） ==============
static bool writeAll(int fd, const void *buf, std::size_t len)
{
    const uint8_t *p   = static_cast<const uint8_t *>(buf);
    std::size_t    rem = len;
    while (rem > 0)
    {
        ssize_t n = ::write(fd, p, rem);
        if (n < 0)
        {
            if (errno == EINTR)
                continue;
            return false;
        }
        p += n;
        rem -= n;
    }
    return true;
}

// ============== 串口线程：condition_variable 唤醒，按视觉节拍发送 ==============
void serialThread(const std::string &port, int baud)
{
    int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
    if (fd < 0)
    {
        std::cerr << "[serial] 无法打开串口 " << port << ": " << strerror(errno) << std::endl;
        return;
    }
    if (!configurePort(fd, baud))
    {
        ::close(fd);
        return;
    }
    std::cout << "[serial] " << port << " 已打开 @ " << baud << " bps" << std::endl;

    uint64_t lastVersion = 0;
    uint8_t  seq         = 0;
    auto     lastSendT   = std::chrono::steady_clock::now();

    VisionPacket pkt{};
    pkt.header = PKT_HEADER;
    pkt.tail   = PKT_TAIL;

    while (!serialExit.load(std::memory_order_acquire))
    {
        TargetPose target;
        bool       hasNew = false;

        // 等待"有新数据"或 50 ms 超时（超时则发心跳）
        {
            std::unique_lock<std::mutex> lk(targetMtx);
            targetCv.wait_for(lk, std::chrono::milliseconds(50), [&] {
                return serialExit.load(std::memory_order_acquire) ||
                       targetVersion.load(std::memory_order_acquire) != lastVersion;
            });
            if (serialExit.load(std::memory_order_acquire))
                break;

            uint64_t v = targetVersion.load(std::memory_order_acquire);
            if (v != lastVersion)
            {
                target      = latestTarget;
                lastVersion = v;
                hasNew      = true;
            }
        }

        // 节流：没有新数据时也至少 10 Hz 发一帧心跳，让下位机能检测视觉掉线
        auto now = std::chrono::steady_clock::now();
        if (!hasNew &&
            std::chrono::duration_cast<std::chrono::milliseconds>(now - lastSendT).count() < 100)
            continue;

        pkt.seq       = seq++;
        pkt.flag      = (hasNew && target.valid) ? FLAG_VALID : 0x00;
        pkt.yaw_err   = hasNew ? target.yaw : 0.0f;
        pkt.pitch_err = hasNew ? target.pitch : 0.0f;
        pkt.distance  = hasNew ? target.distance : 0.0f;

        // CRC 覆盖 header..distance（前 15 字节）
        pkt.crc16 = crc16_ccitt(reinterpret_cast<const uint8_t *>(&pkt),
                                offsetof(VisionPacket, crc16));

        if (!writeAll(fd, &pkt, sizeof(pkt)))
        {
            std::cerr << "[serial] write 失败: " << strerror(errno) << std::endl;
            // 不退出线程，下个循环再试
        }
        lastSendT = now;
    }

    ::close(fd);
    std::cout << "[serial] 已退出" << std::endl;
}
