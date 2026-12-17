//==============================================================================
// frame_source.h : 帧源抽象 (UDP / 视频文件 / 后期 PCIe)
//------------------------------------------------------------------------------
// 板端主程序按参数选择源; 后期 FPGA 经 PCIe 传输时只需新增 PcieSource,
// 状态机/UI 零改动。
//==============================================================================
#ifndef FRAME_SOURCE_H
#define FRAME_SOURCE_H

#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

namespace adas {

//------------------------------------------------------------------------------
// 传输出/性能统计 (由具体帧源填充, 供 D 调试面板显示)
//------------------------------------------------------------------------------
struct FrameStats {
    float xfer_ms = 0.0f;   // 拉取一帧耗时(含 DMA/等待/取回)
    float mbps    = 0.0f;   // 链路吞吐 MB/s = 帧字节 / xfer
    float dmaw_ms = 0.0f;   // 分阶段: 发 DMA 命令
    float spin_ms = 0.0f;   // 分阶段: 等待 DMA
    float readk_ms= 0.0f;   // 分阶段: 内核->用户
    float mem_ms  = 0.0f;   // 分阶段: memcpy
    float cvt_ms  = 0.0f;   // 分阶段: RGB565->BGR 转换
    unsigned long long frames = 0;   // 累计已交付帧数 (用于算采集FPS)
};

class FrameSource {
public:
    virtual ~FrameSource() {}
    virtual bool open() = 0;
    virtual void close() = 0;
    virtual bool read(cv::Mat& bgr) = 0;
    virtual const char* name() const = 0;
    // 取最新一帧的统计(返回 false 表示该源不提供)
    virtual bool frameStats(FrameStats& out) { (void)out; return false; }
    // 副画面(M3 后视小图): PCIe 窗口源才有; 其它源返回 false
    virtual bool readRear(cv::Mat& bgr) { (void)bgr; return false; }
};

//------------------------------------------------------------------------------
// 视频文件源 (现场评测: U盘测试视频)
//------------------------------------------------------------------------------
class VideoSource : public FrameSource {
public:
    explicit VideoSource(const std::string& path) : path_(path) {}
    bool open() override;
    void close() override;
    bool read(cv::Mat& bgr) override;
    const char* name() const override { return "VIDEO"; }

private:
    std::string path_;
    cv::VideoCapture cap_;
    cv::Mat tmp_;
};

//------------------------------------------------------------------------------
// UDP 推流源 (协议与 main_sw_test 原版一致)
//   每包 = [5A][5A][frame_id 高][frame_id 低] + 1472B RGB565 小端
//   每帧 1280x720 RGB565 = 1,843,200 字节 = 1253 包
//------------------------------------------------------------------------------
class UdpSource : public FrameSource {
public:
    UdpSource(int w, int h, int port) : w_(w), h_(h), port_(port) {}
    bool open() override;
    void close() override;
    bool read(cv::Mat& bgr) override;
    const char* name() const override { return "UDP"; }

private:
    int w_, h_, port_;
    int sock_ = -1;
    std::vector<uint8_t> rx_;
    int rx_off_ = 0;
    uint16_t cur_fid_ = 0xFFFF;
    cv::Mat out_;
};

//------------------------------------------------------------------------------
// PCIe 源 (板端: FPGA 经 PCIe 传帧, 走 /dev/pango_pci_driver)
//   setView(base, chunks, use_win) 选本模式要的画面:
//     M1 拼图   : base=0x0000000 -> read() 返回 1280x720 拼图
//     M2 以太网 : base=0x1C2000  -> read() 返回 1280x720 全幅镜像
//     M3 前+后  : base=0x384000  -> read() 返回 1280x720 前视全幅,
//                                  readRear() 返回 640x360 后视小图
//   use_win=0: 每次读整帧(2340块)后软件切段(默认, 稳);
//   use_win=1: 只读窗口(M1/M2=720块, M3=900块), 需新驱动+新FPGA(提速)
//   chunk_dw: 每次 DMA 的 DWORD 数 (驱动上限 1024DW=4096B, 默认 640DW=2560B)
//------------------------------------------------------------------------------
class PcieSource : public FrameSource {
public:
    PcieSource(int w, int h, int chunk_dw = 640);    // 640DW=2560B (FPGA DMA 实测上限; 4KB 会黑屏)
    ~PcieSource() override;
    bool open() override;
    void close() override;
    bool read(cv::Mat& bgr) override;
    const char* name() const override { return "PCIE"; }

    // 读整帧后裁出 roi (像素坐标, 相对整幅), 输出 BGR
    bool readRegion(cv::Mat& bgr, const cv::Rect& roi);
    // M3 后视小图 (read() 成功后调用)
    bool readRear(cv::Mat& bgr) override;

    // 取图模式: setView(base, chunks, use_win, vw, vh)
    //   use_win=false: 每次读整帧(2340块), 从帧内 base 偏移取图 —— 不依赖驱动/窗口寄存器
    //   use_win=true : 下发窗口(base,chunks)只读该段 —— 需新驱动(0x190/0x1A0)+新FPGA
    //   vw/vh: 本模式画面尺寸 (M1/M2 = 1280x720; M3 前视 = 640x360, 后视 readRear 640x360)
    void setView(unsigned int base, unsigned int chunks, bool use_win,
                 int vw = 1280, int vh = 720);
    unsigned int viewOffset() const { return view_off_; }
    bool winMode() const { return win_mode_; }

    // ---- 画面增强(FPGA 运行时 LUT, 经驱动 0x1C0/0x1C4) ----
    //   使能位: b0=以太网全幅(M2) b1=cmos2(右上/前视) b2=cmos4(左下/后视)
    bool setEnhEnable(unsigned int enMask);
    //   整路 LUT 下发: 3x256 条(逐通道 R/G/B), 一次 ioctl 批量写
    bool writeEnhLut(int stream, const unsigned char* lutR,
                     const unsigned char* lutG, const unsigned char* lutB);

private:
    bool readRaw();
    bool frameStats(FrameStats& out) override { out = st_; return true; }

    int w_, h_, chunk_dw_;
    unsigned long spin_ns_ = 12000;  // 每块 DMA 等待(ns); 环境变量 PCIE_SPIN_NS 可调
    int fd_ = -1;
    std::vector<unsigned char> raw_;
    cv::Mat out_;
    FrameStats st_;                  // 最新一帧统计 (D 面板显示)

    unsigned int view_off_ = 0;      // 本模式取图偏移(帧内字节)
    unsigned int win_chunks_ = 0;    // 窗口模式下的块数
    bool         win_mode_ = false;  // true=只读窗口; false=整帧读+软件切段
    int          vw_ = 1280;         // 本模式画面宽
    int          vh_ = 720;          // 本模式画面高
    size_t       read_bytes_ = 0;    // 每次读取的字节数
};

} // namespace adas

#endif // FRAME_SOURCE_H
