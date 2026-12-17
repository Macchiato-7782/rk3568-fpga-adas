//==============================================================================
// frame_source.cpp : 视频文件 / UDP 帧源实现
//==============================================================================
#include "frame_source.h"
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <chrono>
#include <utility>

#include <sys/socket.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>

namespace adas {

//------------------------------------------------------------------------------
// VideoSource
//------------------------------------------------------------------------------
bool VideoSource::open()
{
    if (!cap_.open(path_))
    {
        fprintf(stderr, "[VideoSource] open fail: %s\n", path_.c_str());
        return false;
    }
    printf("[VideoSource] %s  %dx%d fps=%.1f frames=%.0f\n", path_.c_str(),
           (int)cap_.get(cv::CAP_PROP_FRAME_WIDTH), (int)cap_.get(cv::CAP_PROP_FRAME_HEIGHT),
           cap_.get(cv::CAP_PROP_FPS), cap_.get(cv::CAP_PROP_FRAME_COUNT));
    return true;
}

void VideoSource::close()
{
    if (cap_.isOpened()) cap_.release();
}

bool VideoSource::read(cv::Mat& bgr)
{
    if (!cap_.isOpened()) return false;
    if (!cap_.read(tmp_) || tmp_.empty())
    {
        // 循环播放 (现场连续演示)
        cap_.set(cv::CAP_PROP_POS_FRAMES, 0);
        if (!cap_.read(tmp_) || tmp_.empty()) return false;
    }
    if (tmp_.cols != 1280 || tmp_.rows != 720)
        cv::resize(tmp_, bgr, cv::Size(1280, 720));
    else
        tmp_.copyTo(bgr);
    return true;
}

//------------------------------------------------------------------------------
// UdpSource
//------------------------------------------------------------------------------
bool UdpSource::open()
{
    sock_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_ < 0) { perror("socket"); return false; }

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)port_);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(sock_, (struct sockaddr*)&addr, sizeof(addr)) < 0)
    {
        perror("bind");
        ::close(sock_);
        sock_ = -1;
        return false;
    }
    int rcvbuf = 4 * 1024 * 1024;
    setsockopt(sock_, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

    rx_.resize((size_t)w_ * h_ * 2);
    rx_off_ = 0;
    cur_fid_ = 0xFFFF;
    out_ = cv::Mat(h_, w_, CV_8UC3);
    printf("[UdpSource] listening on :%d, frame %dx%d RGB565\n", port_, w_, h_);
    return true;
}

void UdpSource::close()
{
    if (sock_ >= 0) { ::close(sock_); sock_ = -1; }
}

bool UdpSource::read(cv::Mat& bgr)
{
    if (sock_ < 0) return false;
    uint8_t pkt[2048];
    const size_t frame_size = rx_.size();

    while (true)
    {
        int n = (int)recvfrom(sock_, pkt, sizeof(pkt), 0, NULL, NULL);
        if (n < 5) continue;
        if (pkt[0] != 0x5A || pkt[1] != 0x5A) continue;

        uint16_t fid = (uint16_t)((pkt[2] << 8) | pkt[3]);
        int plen = n - 4;

        if (fid != cur_fid_)
        {
            cur_fid_ = fid;
            rx_off_ = 0;
        }
        if (rx_off_ + plen > (int)frame_size) { rx_off_ = 0; continue; }
        memcpy(rx_.data() + rx_off_, pkt + 4, plen);
        rx_off_ += plen;

        if (rx_off_ == (int)frame_size)
        {
            cv::Mat i565(h_, w_, CV_8UC2, rx_.data());
            cv::cvtColor(i565, out_, cv::COLOR_BGR5652BGR);
            std::swap(out_, bgr);                // 换缓冲, 免整帧拷贝
            rx_off_ = 0;
            return true;
        }
    }
}

//------------------------------------------------------------------------------
// PcieSource : 板端 FPGA 经 PCIe 传帧 (与驱动 pango_pci_driver.c 严格对应)
//   流程(与现 power_app 一致): DMAW(FPGA->内核buffer) -> 等待 -> READK(内核->用户)
//------------------------------------------------------------------------------
#define PCIE_DEV_PATH      "/dev/pango_pci_driver"
#define PCIE_IOCTL_MAP     _IOWR('S', 2, int)   // PCI_MAP_ADDR_CMD
#define PCIE_IOCTL_DMAW    _IOWR('S', 5, int)   // PCI_DMA_WRITE_CMD
#define PCIE_IOCTL_READK   _IOWR('S', 6, int)   // PCI_READ_FROM_KERNEL_CMD
#define PCIE_IOCTL_UMAP    _IOWR('S', 7, int)   // PCI_UMAP_ADDR_CMD
#define PCIE_IOCTL_WIN     _IOWR('S', 10, int)  // PCI_SET_WIN_CMD (窗口模式用)
#define PCIE_FULL_BYTES    (2340u * 2560u)      // 整帧 5,990,400B (2340 块)
#define PCIE_REAR_OFF      (0x3F4800u)          // M3 后视降采样在整帧内的偏移(紧跟前视, 640x360)
#define PCIE_M3_FRONT_CHUNKS (180u)             // M3 窗口内: 前视降采样占 180 块(640x360)
#define PCIE_MAX_PKT       4096

typedef struct { unsigned char read_buf[PCIE_MAX_PKT]; unsigned char write_buf[PCIE_MAX_PKT]; } PcieDmaData;
typedef struct { unsigned int current_len; unsigned int offset_addr; unsigned int cmd; PcieDmaData data; } PcieDmaOp;

PcieSource::PcieSource(int w, int h, int chunk_dw) : w_(w), h_(h), chunk_dw_(chunk_dw) {}

PcieSource::~PcieSource() { close(); }

bool PcieSource::open()
{
    // 允许环境变量调参(无需重编): PCIE_CHUNK_DW(默认640DW=2560B), PCIE_SPIN_NS(默认12000ns)
    if (const char* e = getenv("PCIE_CHUNK_DW")) { int v = atoi(e); if (v > 0) chunk_dw_ = v; }
    if (const char* e = getenv("PCIE_SPIN_NS"))  { spin_ns_ = strtoul(e, nullptr, 10); }

    fd_ = ::open(PCIE_DEV_PATH, O_RDWR);
    if (fd_ < 0) { perror("[PcieSource] open"); return false; }

    PcieDmaOp op;
    memset(&op, 0, sizeof(op));
    op.current_len = (unsigned int)chunk_dw_;
    op.offset_addr = 0;
    if (ioctl(fd_, PCIE_IOCTL_MAP, &op) < 0)
    {
        perror("[PcieSource] map");
        ::close(fd_);
        fd_ = -1;
        return false;
    }
    raw_.assign(PCIE_FULL_BYTES, 0);
    read_bytes_ = PCIE_FULL_BYTES;          // 每次读整帧
    out_ = cv::Mat(h_, w_, CV_8UC3);
    return true;
}

void PcieSource::setView(unsigned int base, unsigned int chunks, bool use_win,
                         int vw, int vh)
{
    view_off_   = base & 0xFFFFFF00u;       // 256B 对齐
    win_chunks_ = chunks;
    vw_ = vw; vh_ = vh;
    win_mode_   = false;
    if (use_win && fd_ >= 0)
    {
        struct { unsigned int base; unsigned int chunks; } w;
        w.base   = view_off_;
        w.chunks = chunks & 0x3FFFu;
        if (ioctl(fd_, PCIE_IOCTL_WIN, &w) == 0)
            win_mode_ = true;
        else
            perror("[PcieSource] setWindow(ioctl)");
    }
    read_bytes_ = win_mode_ ? (size_t)win_chunks_ * 2560u : PCIE_FULL_BYTES;
    printf("[PcieSource] view base=0x%x chunks=%u mode=%s view=%dx%d (%zu bytes/frame)\n",
           view_off_, win_chunks_, win_mode_ ? "WINDOW" : "FULL", vw_, vh_, read_bytes_);
}

void PcieSource::close()
{
    if (fd_ >= 0)
    {
        PcieDmaOp op;
        memset(&op, 0, sizeof(op));
        ioctl(fd_, PCIE_IOCTL_UMAP, &op);
        ::close(fd_);
        fd_ = -1;
    }
}

bool PcieSource::readRaw()
{
    const int chunk_bytes = chunk_dw_ * 4;
    const size_t total = read_bytes_;
    if (chunk_bytes <= 0 || total % (size_t)chunk_bytes != 0) return false;

    PcieDmaOp op;
    memset(&op, 0, sizeof(op));
    size_t off = 0;

    using clk = std::chrono::steady_clock;   // 高分辨(CLOCK_MONOTONIC); 不能用 high_resolution(=system_clock, 太粗)
    auto ns = [](clk::time_point a, clk::time_point b) -> long long {
        return (long long)std::chrono::duration_cast<std::chrono::nanoseconds>(b - a).count();
    };
    long long t_dmaw = 0, t_spin = 0, t_readk = 0, t_mem = 0;
    auto t0 = clk::now();

    while (off < total)
    {
        op.current_len = (unsigned int)chunk_dw_;
        op.offset_addr = 0;

        auto a = clk::now();
        if (ioctl(fd_, PCIE_IOCTL_DMAW, &op) < 0) return false;
        auto b = clk::now();

        {   // 固定等待 DMA 完成 (保留 power_app 的可工作写法)
            auto s = clk::now();
            while (1)
            {
                auto n = clk::now();
                if (std::chrono::duration_cast<std::chrono::nanoseconds>(n - s).count() >= (long long)spin_ns_) break;
            }
        }
        auto c = clk::now();

        if (ioctl(fd_, PCIE_IOCTL_READK, &op) < 0) return false;
        auto d = clk::now();
        memcpy(raw_.data() + off, op.data.read_buf, chunk_bytes);
        auto e = clk::now();

        t_dmaw += ns(a, b); t_spin += ns(b, c); t_readk += ns(c, d); t_mem += ns(d, e);
        off += chunk_bytes;
    }
    auto t1 = clk::now();

    double frame_ms = ns(t0, t1) / 1e6;
    st_.xfer_ms  = (float)frame_ms;
    st_.dmaw_ms  = (float)(t_dmaw / 1e6);
    st_.spin_ms  = (float)(t_spin / 1e6);
    st_.readk_ms = (float)(t_readk / 1e6);
    st_.mem_ms   = (float)(t_mem / 1e6);
    st_.mbps     = (frame_ms > 0.01) ? (float)((double)total / (frame_ms / 1000.0) / 1e6) : 0.0f;
    st_.frames++;
    return true;
}

bool PcieSource::read(cv::Mat& bgr)
{
    if (fd_ < 0) return false;
    if (!readRaw()) return false;

    using clk = std::chrono::steady_clock;
    auto t0 = clk::now();
    // 窗口模式: raw_ 起点就是本模式画面; 整帧模式: 从帧内 view_off_ 处取
    cv::Mat i565(vh_, vw_, CV_8UC2, raw_.data() + (win_mode_ ? 0 : view_off_));
    cv::cvtColor(i565, out_, cv::COLOR_BGR5652BGR);
    auto t1 = clk::now();
    std::swap(out_, bgr);                        // 换缓冲, 免整帧拷贝
    st_.cvt_ms = (float)(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count() / 1e6);
    return true;
}

bool PcieSource::readRegion(cv::Mat& bgr, const cv::Rect& roi)
{
    cv::Mat full;
    if (!read(full)) return false;
    cv::Rect r = roi & cv::Rect(0, 0, full.cols, full.rows);
    if (r.width <= 0 || r.height <= 0) return false;
    full(r).copyTo(bgr);
    return true;
}

bool PcieSource::readRear(cv::Mat& bgr)
{
    // M3 后视小图(640x360):
    //   窗口模式: 位于 M3 窗口内前视全幅之后(第 720 块起)
    //   整帧模式: 位于整帧固定偏移 0x546000
    const size_t off  = win_mode_ ? (size_t)PCIE_M3_FRONT_CHUNKS * 2560u : PCIE_REAR_OFF;
    const size_t need = off + (size_t)640 * 360 * 2;
    if (read_bytes_ < need) return false;
    cv::Mat i565(360, 640, CV_8UC2, raw_.data() + off);
    cv::cvtColor(i565, bgr, cv::COLOR_BGR5652BGR);
    return true;
}

//------------------------------------------------------------------------------
// PcieSource : 画面增强 LUT 下发 (驱动 PCI_SET_ENH_CMD = _IOWR('S', 11, int))
//   op.ent[]: {stream, chan(0=R/1=G/2=B), addr, data}; 一次最多 768 条
//   FPGA 端: bar1_enh_regs 0x1C0(使能)/0x1C4(写表)
//------------------------------------------------------------------------------
#define PCIE_IOCTL_ENH  _IOWR('S', 11, int)

typedef struct { unsigned char stream, chan, addr, data; } PcieEnhEntry;
typedef struct { unsigned int wr_en, en, cnt; PcieEnhEntry ent[768]; } PcieEnhOp;

bool PcieSource::setEnhEnable(unsigned int enMask)
{
    if (fd_ < 0) return false;
    PcieEnhOp op;
    memset(&op, 0, sizeof(op));
    op.wr_en = 1;
    op.en    = enMask & 0x7u;
    op.cnt   = 0;
    return ioctl(fd_, PCIE_IOCTL_ENH, &op) == 0;
}

bool PcieSource::writeEnhLut(int stream, const unsigned char* lutR,
                             const unsigned char* lutG, const unsigned char* lutB)
{
    if (fd_ < 0) return false;
    PcieEnhOp op;
    memset(&op, 0, sizeof(op));
    op.cnt = 768;
    int k = 0;
    for (int i = 0; i < 256; ++i) {
        op.ent[k].stream = (unsigned char)(stream & 0x3); op.ent[k].chan = 0;
        op.ent[k].addr = (unsigned char)i; op.ent[k].data = lutR[i]; ++k;
    }
    for (int i = 0; i < 256; ++i) {
        op.ent[k].stream = (unsigned char)(stream & 0x3); op.ent[k].chan = 1;
        op.ent[k].addr = (unsigned char)i; op.ent[k].data = lutG[i]; ++k;
    }
    for (int i = 0; i < 256; ++i) {
        op.ent[k].stream = (unsigned char)(stream & 0x3); op.ent[k].chan = 2;
        op.ent[k].addr = (unsigned char)i; op.ent[k].data = lutB[i]; ++k;
    }
    return ioctl(fd_, PCIE_IOCTL_ENH, &op) == 0;
}

} // namespace adas
