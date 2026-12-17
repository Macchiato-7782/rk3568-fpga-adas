//==============================================================================
// veh_link.cpp : 决策串口链路实现 (详见 veh_link.h 帧说明)
//==============================================================================
#include "veh_link.h"

#include <cstdio>
#include <cstring>
#include <cerrno>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

namespace adas {

//------------------------------------------------------------------------------
// CRC8: 多项式 0x07, 初始值 0x00 (与 MSPM0 侧一致)
//------------------------------------------------------------------------------
uint8_t VehLink::crc8(const uint8_t* d, int n)
{
    uint8_t crc = 0x00;
    for (int i = 0; i < n; i++)
    {
        crc ^= d[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
    return crc;
}

//------------------------------------------------------------------------------
// 灯控字节: b0 左转 b1 右转 b2 刹车 (稳态命令, 闪烁由 M0 产生)
//------------------------------------------------------------------------------
static inline uint8_t lightByte(const Output& o)
{
    uint8_t v = 0;
    if (o.turn_cmd == 1) v |= 0x01;
    if (o.turn_cmd == 2) v |= 0x02;
    if (o.brake_light)   v |= 0x04;
    return v;
}

//------------------------------------------------------------------------------
// 组帧: 12 字节 (见头文件) ; flags.b0 = 智驾使能
//------------------------------------------------------------------------------
int VehLink::buildFrame(uint8_t seq, const Output& o, bool autodrive, uint8_t* out)
{
    out[0]  = 0xAA;
    out[1]  = 0x55;
    out[2]  = seq;
    out[3]  = 0x01;                                  // CMD: 决策帧
    out[4]  = 6;                                     // LEN: 6 字节负载
    // S_STOP(11) 对 M0 发成 10(急停): M0 收到 11 时若变道动作还在跑会继续走完,
    // 10 会取消动作并持续停车 (用户定: 停车必须持续发 10)
    out[5]  = (o.state == S_STOP) ? (uint8_t)S_FCW_BRAKE
                                  : (uint8_t)(o.state & 0xFF);
    out[6]  = (uint8_t)(o.arrow & 0xFF);
    out[7]  = lightByte(o);
    out[8]  = (uint8_t)(o.alarm & 0xFF);
    out[9]  = (uint8_t)(o.ego_lane & 0x03);
    out[10] = autodrive ? 0x01 : 0x00;               // flags: b0 智驾使能
    out[11] = crc8(&out[2], 9);                      // 覆盖 SEQ..FLAGS
    return 12;
}

//------------------------------------------------------------------------------
bool VehLink::open(const char* dev, int baud)
{
    close();
    if (!dev || !dev[0]) return false;

    fd_ = ::open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0)
    {
        fprintf(stderr, "[VehLink] 打开 %s 失败: %s (决策串口已禁用)\n", dev, strerror(errno));
        return false;
    }

    struct termios tio;
    memset(&tio, 0, sizeof(tio));
    if (tcgetattr(fd_, &tio) != 0)
    {
        fprintf(stderr, "[VehLink] tcgetattr 失败: %s (决策串口已禁用)\n", strerror(errno));
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    cfmakeraw(&tio);                                  // 原始模式: 不做任何字符转换
    speed_t sp = B115200;
    switch (baud)
    {
        case 9600:   sp = B9600;   break;
        case 19200:  sp = B19200;  break;
        case 38400:  sp = B38400;  break;
        case 57600:  sp = B57600;  break;
        case 115200: sp = B115200; break;
        case 230400: sp = B230400; break;
        default:     sp = B115200; break;
    }
    cfsetispeed(&tio, sp);
    cfsetospeed(&tio, sp);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CRTSCTS;                          // 无硬件流控
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 0;
    if (tcsetattr(fd_, TCSANOW, &tio) != 0)
    {
        fprintf(stderr, "[VehLink] tcsetattr 失败: %s (决策串口已禁用)\n", strerror(errno));
        ::close(fd_);
        fd_ = -1;
        return false;
    }
    tcflush(fd_, TCIOFLUSH);

    seq_ = 0;
    last_tx_valid_ = false;
    last_light_ = last_state_ = last_arrow_ = last_alarm_ = last_lane_ = last_flags_ = -1;

    fprintf(stderr, "[VehLink] %s @%d 已打开 (决策帧 12B, 50Hz)\n", dev, baud);
    return true;
}

//------------------------------------------------------------------------------
void VehLink::close()
{
    if (fd_ >= 0)
    {
        ::close(fd_);
        fd_ = -1;
        fprintf(stderr, "[VehLink] 已关闭\n");
    }
}

//------------------------------------------------------------------------------
// M0 上行状态帧 (0x81) 解析
//------------------------------------------------------------------------------
static long long vlNowMs()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool VehLink::parseFrame(const uint8_t* f, Status& out)
{
    if (!f) return false;
    if (f[0] != 0xAA || f[1] != 0x55) return false;
    if (f[3] != 0x81 || f[4] != 0x08) return false;
    if (crc8(&f[2], 11) != f[13]) return false;      // 覆盖 SEQ..uptime_hi
    const uint8_t* p = f + 5;                        // payload: dist_lo dist_hi lst io flags state up_lo up_hi
    const int dist = ((int)p[1] << 8) | (int)p[0];
    out.dist_mm = ((p[4] & 0x01) && dist != 0xFFFF) ? dist : -1;
    out.l1_obj = (p[3] & 0x01) != 0;
    out.l2_obj = (p[3] & 0x02) != 0;
    out.laser_hold = (p[4] & 0x02) != 0;
    out.streaming = (p[4] & 0x04) != 0;
    out.adas_state = p[5];
    out.uptime_s = ((unsigned)p[7] << 8) | (unsigned)p[6];
    out.valid = true;
    out.last_rx_ms = vlNowMs();
    return true;
}

bool VehLink::parseEvent(const uint8_t* f, Event& out)
{
    if (!f) return false;
    if (f[0] != 0xAA || f[1] != 0x55) return false;
    if (f[3] != 0x82 || f[4] != 0x08) return false;
    if (crc8(&f[2], 11) != f[13]) return false;      // 覆盖 SEQ..resv2
    out.seq = f[2];
    out.event = f[5];
    out.dir = f[6];
    out.result = f[7];
    out.lane_after = f[8];
    out.dur_ms = (uint16_t)((uint16_t)f[10] | ((uint16_t)f[11] << 8));
    out.valid = true;
    return true;
}

VehLink::Event VehLink::pollEvent()
{
    Event e;
    if (ev_new_)
    {
        e = ev_;
        ev_new_ = false;
    }
    return e;
}

VehLink::Status VehLink::pollStatus()
{
    if (fd_ >= 0)
    {
        uint8_t buf[128];
        for (;;)
        {
            const ssize_t n = ::read(fd_, buf, sizeof(buf));
            if (n <= 0) break;
            for (ssize_t i = 0; i < n; ++i)
            {
                if (rx_n_ >= (int)sizeof(rx_)) rx_n_ = 0;   // 溢出保护
                rx_[rx_n_++] = buf[i];
            }
        }
        while (rx_n_ >= 14)
        {
            int h = -1;
            for (int k = 0; k + 1 < rx_n_; ++k)
                if (rx_[k] == 0xAA && rx_[k + 1] == 0x55) { h = k; break; }
            if (h < 0) { rx_n_ = 0; break; }
            if (h > 0) { memmove(rx_, rx_ + h, (size_t)(rx_n_ - h)); rx_n_ -= h; }
            if (rx_n_ < 14) break;

            // 先按 0x82 事件帧试解析 (同 SEQ 3 连发只收第一次)
            Event ev;
            if (parseEvent(rx_, ev))
            {
                if (!has_ev_seq_ || ev.seq != last_ev_seq_)
                {
                    last_ev_seq_ = ev.seq;
                    has_ev_seq_ = true;
                    ev_ = ev;
                    ev_new_ = true;
                }
                memmove(rx_, rx_ + 14, (size_t)(rx_n_ - 14));
                rx_n_ -= 14;
                continue;
            }

            Status st = status_;
            if (parseFrame(rx_, st))
            {
                const uint8_t seq = rx_[2];
                if (has_last_seq_)
                {
                    const int d = (int)((seq - last_seq_ + 256) % 256);
                    if (d > 1) st.lose += d - 1;
                }
                last_seq_ = seq;
                has_last_seq_ = true;
                status_ = st;
                memmove(rx_, rx_ + 14, (size_t)(rx_n_ - 14));
                rx_n_ -= 14;
            }
            else
            {
                memmove(rx_, rx_ + 1, (size_t)(rx_n_ - 1));
                rx_n_ -= 1;
            }
        }
    }
    // 500ms 无有效上行 -> M0 掉线 (与下行看门狗对称)
    if (status_.valid && vlNowMs() - status_.last_rx_ms > 500)
    {
        status_.valid = false;
        status_.dist_mm = -1;
        status_.l1_obj = status_.l2_obj = false;
        status_.laser_hold = false;
    }
    return status_;
}

//------------------------------------------------------------------------------
// 50Hz 节流 + 变化立即补发
//------------------------------------------------------------------------------
void VehLink::sendDecision(const Output& o, bool autodrive)
{
    if (fd_ < 0) return;
    pollStatus();                                     // 每帧顺带解析 M0 上行

    const uint8_t lv = lightByte(o);
    const int     fl = autodrive ? 1 : 0;
    const bool changed = (lv != last_light_) ||
                         (o.state != last_state_) ||
                         (o.arrow != last_arrow_) ||
                         (o.alarm != last_alarm_) ||
                         (o.ego_lane != last_lane_) ||
                         (fl != last_flags_);

    const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    if (!changed && last_tx_valid_)
    {
        const long long dt_us =
            std::chrono::duration_cast<std::chrono::microseconds>(now - last_tx_).count();
        if (dt_us < 20000) return;                    // 20ms 未到: 跳过
    }

    uint8_t buf[12];
    buildFrame(seq_++, o, autodrive, buf);

    const ssize_t n = ::write(fd_, buf, sizeof(buf));
    if (n != (ssize_t)sizeof(buf))
    {
        if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
            fprintf(stderr, "[VehLink] write 失败: %s\n", strerror(errno));
    }
    else if (!printed_first_)
    {
        printed_first_ = true;
        fprintf(stderr, "[VehLink] 首帧已发出: ");
        for (int i = 0; i < 12; i++) fprintf(stderr, "%02X ", buf[i]);
        fprintf(stderr, "\n");
    }

    last_tx_ = now;
    last_tx_valid_ = true;
    last_light_ = lv;
    last_state_ = o.state;
    last_arrow_ = o.arrow;
    last_alarm_ = o.alarm;
    last_lane_  = o.ego_lane;
    last_flags_ = fl;
}

//------------------------------------------------------------------------------
VehLink::~VehLink() { close(); }

} // namespace adas
