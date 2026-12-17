// voice_tap hook 闭环测试: 模拟 行人(左) + 前车危险 事件
#include "voice_tap.h"
#include <chrono>
#include <thread>

using namespace adas;

int main()
{
    Percept p;
    Output o;
    std::vector<DetBox> boxes;

    DetBox ped;
    ped.cat = 2;              // 行人
    ped.x = 200; ped.y = 400; ped.w = 80; ped.h = 160;   // cx=0.1875 -> 左
    boxes.push_back(ped);
    o.alarm = AL_PED; o.state = S_PED_BRAKE;
    o.speed = 20.3f; o.speed_limit = 40; o.tl_color = 1; o.ego_lane = 2;
    for (int i = 0; i < 3; ++i) {
        voice_tap::send(o, &p, &boxes, 1280);
        std::this_thread::sleep_for(std::chrono::milliseconds(260));
    }

    boxes.clear();
    DetBox car;
    car.cat = 0;              // 机动车
    car.x = 700; car.y = 300; car.w = 200; car.h = 200;  // cx=0.625 -> 前
    boxes.push_back(car);
    o.alarm = AL_FCW; o.state = S_FCW_BRAKE; o.speed = 55.0f;
    voice_tap::send(o, &p, &boxes, 1280);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    o.alarm = AL_NONE; o.state = S_DRIVE;
    voice_tap::send(o, &p, &boxes, 1280);
    return 0;
}
