//==============================================================================
// veh_test.cpp : 决策串口自测工具 (不依赖 UI/感知/模式, 直接按 50Hz 发帧)
//------------------------------------------------------------------------------
//  用法(板子上):
//    VEH_PORT=/dev/ttyS3 ./veh_test          # 一直发, Ctrl+C 停
//    ./veh_test /dev/ttyS3 20                # 指定设备, 发 20 秒
//
//  灯位每 2 秒换一个相位, 并演示"智驾使能"位:
//    相位0: 正常行驶    flags=00 (只亮灯/不使能)
//    相位1: 左转(左灯)  flags=00
//    相位2: 智驾行驶    flags=01 (车可跑)
//    相位3: 智驾+急刹   flags=01 (车可跑 + 刹车灯)
//  用来单独验证: 接线/波特率/串口助手/队友的 M0 解析
//==============================================================================
#include "veh_link.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <chrono>
#include <thread>

int main(int argc, char** argv)
{
    const char* dev = (argc > 1) ? argv[1] : getenv("VEH_PORT");
    if (!dev || !dev[0]) dev = "/dev/ttyS3";           // 默认串口
    const int secs = (argc > 2) ? atoi(argv[2]) : 0;   // 0 = 一直发

    adas::VehLink v;
    if (!v.open(dev, 115200)) return 1;

    fprintf(stderr, "[veh_test] 开始发送 50Hz (相位每 2 秒: 行驶/左转/智驾行驶/智驾急刹)\n");

    using clock = std::chrono::steady_clock;
    const auto t0 = clock::now();
    unsigned long long calls = 0;

    for (;;)
    {
        const float t = std::chrono::duration<float>(clock::now() - t0).count();
        if (secs > 0 && t > (float)secs) break;

        const int ph = ((int)t / 2) % 4;

        adas::Output o;
        o.ego_lane = 2;
        bool autodrive = (ph >= 2);
        if (ph == 0)      { o.state = adas::S_DRIVE;     o.arrow = adas::AR_STRAIGHT; o.turn_cmd = 0; }
        else if (ph == 1) { o.state = adas::S_TURN_L;    o.arrow = adas::AR_LEFT;     o.turn_cmd = 1; }
        else if (ph == 2) { o.state = adas::S_DRIVE;     o.arrow = adas::AR_STRAIGHT; o.turn_cmd = 0; }
        else              { o.state = adas::S_FCW_BRAKE; o.arrow = adas::AR_NONE;     o.brake_light = true; }

        v.sendDecision(o, autodrive);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        calls++;
    }

    fprintf(stderr, "[veh_test] 结束 (调用 %llu 次, 实际帧数受 50Hz 节流)\n", calls);
    return 0;
}
