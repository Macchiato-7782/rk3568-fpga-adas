//==============================================================================
// voice_tap.cpp : 语音旁路 hook 实现 (POSIX, 无第三方依赖)
//==============================================================================
#include "voice_tap.h"

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <ctime>

namespace voice_tap {

static int  g_fd = -1;
static long long g_last_ms = 0;
static int g_last_alarm = -1, g_last_state = -1, g_last_tl = -1;
static int g_last_limit = -1, g_last_zone = -1, g_last_side = -9;
static bool g_reset_pending = false;

void notify_reset()
{
    g_reset_pending = true;
}

void notify_boot()
{
    const int fd = ::socket(AF_UNIX, SOCK_DGRAM, 0);
    if (fd < 0) return;
    const char* path = getenv("VOICE_TAP_SOCK");
    if (!path || !*path) path = "/tmp/veh_voice.sock";

    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", path);

    const char msg[] = "{\"boot\":1}\n";
    (void)::sendto(fd, msg, sizeof(msg) - 1, MSG_DONTWAIT,
                   (struct sockaddr*)&addr, sizeof(addr));   // 失败静默
    ::close(fd);
}

void set_volume(int pct)
{
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    const int fd = ::socket(AF_UNIX, SOCK_DGRAM, 0);
    if (fd < 0) return;
    const char* path = getenv("VOICE_TAP_SOCK");
    if (!path || !*path) path = "/tmp/veh_voice.sock";

    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", path);

    char msg[64];
    const int n = snprintf(msg, sizeof(msg), "{\"setvol\":%d}\n", pct);
    if (n > 0)
        (void)::sendto(fd, msg, (size_t)n, MSG_DONTWAIT,
                       (struct sockaddr*)&addr, sizeof(addr));   // 失败静默
    ::close(fd);
}

void say(const char* pid)
{
    if (!pid || !*pid) return;
    const int fd = ::socket(AF_UNIX, SOCK_DGRAM, 0);
    if (fd < 0) return;
    const char* path = getenv("VOICE_TAP_SOCK");
    if (!path || !*path) path = "/tmp/veh_voice.sock";

    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", path);

    char msg[96];
    const int n = snprintf(msg, sizeof(msg), "{\"say\":\"%s\"}\n", pid);
    if (n > 0)
        (void)::sendto(fd, msg, (size_t)n, MSG_DONTWAIT,
                       (struct sockaddr*)&addr, sizeof(addr));   // 失败静默
    ::close(fd);
}

static long long now_ms()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

int zone_from(const std::vector<adas::DetBox>& boxes, int cat, int img_w)
{
    float best = -1e18f;
    int zone = 0;
    const float w = (img_w > 0) ? (float)img_w : 1.0f;
    for (const auto& b : boxes) {
        if (b.cat != cat) continue;
        const float bottom = b.y + b.h;          // 越靠下越近
        if (bottom > best) {
            best = bottom;
            const float cx = (b.x + b.w * 0.5f) / w;
            zone = (cx < 0.35f) ? 1 : (cx > 0.65f ? 2 : 0);
        }
    }
    return zone;
}

void send(const adas::Output& o, const adas::Percept* p,
          const std::vector<adas::DetBox>* boxes, int img_w)
{
    using namespace adas;
    int zone = 0;
    if (boxes) {
        if (o.alarm == AL_PED || o.state == S_PED_BRAKE)
            zone = zone_from(*boxes, 2, img_w);       // 行人
        else if (o.alarm == AL_OBS)
            zone = zone_from(*boxes, 6, img_w);       // 障碍物
        else if (o.alarm == AL_FCW || o.state == S_FCW_BRAKE)
            zone = zone_from(*boxes, 0, img_w);       // 机动车
    }
    int side = -1;                                    // 1=左 0=右 -1=无
    if (p) side = p->side_veh[0] ? 1 : (p->side_veh[1] ? 0 : -1);

    const long long t = now_ms();
    const bool rst = g_reset_pending;
    g_reset_pending = false;
    const bool changed = rst || (o.alarm != g_last_alarm) || (o.state != g_last_state) ||
                         (o.tl_color != g_last_tl) || (o.speed_limit != g_last_limit) ||
                         (zone != g_last_zone) || (side != g_last_side);
    if (!changed && (t - g_last_ms) < 200) return;    // 变化立即发, 否则 5Hz
    g_last_ms = t;
    g_last_alarm = o.alarm; g_last_state = o.state; g_last_tl = o.tl_color;
    g_last_limit = o.speed_limit; g_last_zone = zone; g_last_side = side;

    if (g_fd < 0) {
        g_fd = ::socket(AF_UNIX, SOCK_DGRAM, 0);
        if (g_fd < 0) return;
    }
    const char* path = getenv("VOICE_TAP_SOCK");
    if (!path || !*path) path = "/tmp/veh_voice.sock";

    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", path);

    char buf[256];
    const int n = snprintf(buf, sizeof(buf),
        "{\"alarm\":%d,\"state\":%d,\"speed\":%.1f,\"limit\":%d,\"tl\":%d,"
        "\"lane\":%d,\"zone\":%d,\"side\":%d,\"rear\":%d,\"obs\":%d,\"reset\":%d}\n",
        o.alarm, (int)o.state, (double)o.speed, o.speed_limit, o.tl_color,
        o.ego_lane, zone, side, o.rear_close ? 1 : 0, o.obs_danger ? 1 : 0, rst ? 1 : 0);
    if (n > 0)
        (void)::sendto(g_fd, buf, (size_t)n, MSG_DONTWAIT,
                       (struct sockaddr*)&addr, sizeof(addr));  // 失败静默
}

}  // namespace voice_tap
