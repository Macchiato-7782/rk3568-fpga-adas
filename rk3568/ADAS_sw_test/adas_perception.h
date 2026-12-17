//==============================================================================
// adas_perception.h : 感知抽象层 (板端=Rknn 感知, PC=Sim 模拟感知用于自测)
//------------------------------------------------------------------------------
// 说明: SimPerception 是开发/自测工具 (脚本化注入目标轨迹, 验证状态机与渲染),
//       现场评测只用真实 rknn 感知, 不编译/不使用模拟模式。
//==============================================================================
#ifndef ADAS_PERCEPTION_H
#define ADAS_PERCEPTION_H

#include "adas_state.h"
#include "adas_cockpit.h"
#include <opencv2/opencv.hpp>

namespace adas {

// 一次感知结果
struct PerceptionResult {
    cv::Mat frame;                              // BGR 视频帧 (可为空)
    adas::Percept percept;                      // 状态机输入 (tl_color 待 glue 按车道解析后填)
    std::vector<DetBox> dets;                   // 检测框 (视频坐标, 标签已填)
    std::vector<std::vector<Pt2>> lanes;        // 4 组车道线点 (视频坐标)
    std::vector<TlBox> tl_boxes;                // 原始红绿灯框 (HSV 已判, 由 glue 按车道选灯)
};

// 感知接口: 板端主程序内用 rknn 实现, PC 自测用 SimPerception
class Perception {
public:
    virtual ~Perception() {}
    virtual void start() = 0;
    virtual void stop() = 0;
    virtual bool get(PerceptionResult& out) = 0;   // 有新结果返回 true
};

//------------------------------------------------------------------------------
// SimPerception: 脚本化场景时间线 (PC 自测用)
// 场景循环 (共 ~24s):
//   [0,3)  正常行驶 绿灯 虚线
//   [3,6)  红灯+实线 -> 减速停车
//   [6,9)  变绿 (刹车灯灭, 等待↑)
//   [9,12) 左实线 + 左转申请 -> 实线拒变报警
//   [12,15) 左虚线 + 左转 -> 变道执行
//   [15,18) 前车逼近 -> FCW 刹车 -> 前车远离 -> 恢复
//   [18,21) 行人逼近 -> 急刹 -> 行人离开
//   [21,24) 右侧来车 + 右转申请 -> 侧方告警
//------------------------------------------------------------------------------
class SimPerception : public Perception {
public:
    SimPerception();

    void start() override;
    void stop() override;
    bool get(PerceptionResult& out) override;     // 每帧推进 1/30s 时间线

    // 自动演示: 按时间线生成驾驶意图 (无键盘排练用)
    Intent autoIntent() const;
    float timeSec() const { return t_; }

private:
    void build(float dt);

    float t_ = 0.0f;
    int phase_ = -1;
    bool running_ = true;

    TargetTracker front_trk_;   // 前车追踪 (产生 dHdt)
    TargetTracker ped_trk_;     // 行人追踪

    PerceptionResult cur_;
};

} // namespace adas

#endif // ADAS_PERCEPTION_H
