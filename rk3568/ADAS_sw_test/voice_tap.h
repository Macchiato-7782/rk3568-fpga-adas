//==============================================================================
// voice_tap.h : 语音旁路 hook (只发监听 socket, 不改串口帧/不影响小车)
//   事件格式(JSON行): {"alarm":..,"state":..,"speed":..,"limit":..,
//                      "tl":..,"lane":..,"zone":..,"side":..,"rear":..}
//   socket: 环境变量 VOICE_TAP_SOCK (默认 /tmp/veh_voice.sock), AF_UNIX DGRAM
//==============================================================================
#ifndef ADAS_VOICE_TAP_H
#define ADAS_VOICE_TAP_H

#include <vector>
#include "adas_state.h"
#include "adas_cockpit.h"

namespace voice_tap {

// 发送一帧事件; 服务未启动/发送失败时静默, 对主程序零影响
void send(const adas::Output& out, const adas::Percept* p,
          const std::vector<adas::DetBox>* boxes, int img_w);

// 3分区方位: 从 boxes 中取指定 cat 里最靠近(框底最大)目标
// 返回 0=前 1=左 2=右
int zone_from(const std::vector<adas::DetBox>& boxes, int cat, int img_w);

// 通知语音侧: 用户按 R 复位 (随下一帧事件携带 reset=1 发送一次)
void notify_reset();

// 通知语音侧: ADAS 启动 (服务已在跑时立即播报"系统正常，语音播报就绪")
void notify_boot();

// 通知语音侧: 设置播放音量 0..100 (M1 音量条; 服务未启动时静默)
void set_volume(int pct);

// 通知语音侧: 立即播报指定词条 (如 "NZP_ON"/"NZP_OFF"; 3秒内同词条去重)
void say(const char* pid);

}  // namespace voice_tap

#endif  // ADAS_VOICE_TAP_H
