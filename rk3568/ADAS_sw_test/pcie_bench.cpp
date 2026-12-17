//==============================================================================
// pcie_bench.cpp : 纯 PCIe 读取基准 (不依赖 Qt/OpenCV/YOLO)
//   用法: ./pcie_bench [chunk_dw] [spin_ns]
//     chunk_dw : 每块 DWORD 数 (默认 640, 驱动上限 1024)
//     spin_ns  : 每块等待纳秒 (默认 12000; 传 0 测"纯 syscall 下限")
//   输出: 第一帧数据自检(nonzero/head) + 每帧耗时/fps
//   编译:  g++ -O2 pcie_bench.cpp -o pcie_bench
//==============================================================================
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>

#define DEV_PATH   "/dev/pango_pci_driver"
#define I_MAP      _IOWR('S', 2, int)
#define I_DMAW     _IOWR('S', 5, int)
#define I_READK    _IOWR('S', 6, int)
#define I_UMAP     _IOWR('S', 7, int)
#define MAXPKT     4096

typedef struct { unsigned char read_buf[MAXPKT]; unsigned char write_buf[MAXPKT]; } DmaData;
typedef struct { unsigned int current_len, offset_addr, cmd; DmaData data; } DmaOp;

static inline long long now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

int main(int argc, char** argv)
{
    int chunk = (argc > 1) ? atoi(argv[1]) : 640;
    long long spin = (argc > 2) ? atoll(argv[2]) : 12000;
    const int W = 2560, H = 1440;
    const size_t total = (size_t)W * H * 2;
    const size_t cbytes = (size_t)chunk * 4;
    if (chunk <= 0 || total % cbytes) { printf("chunk=%d 不能整除帧大小\n", chunk); return 1; }

    int fd = open(DEV_PATH, O_RDWR);
    if (fd < 0) { perror("open"); return 1; }

    DmaOp op;
    memset(&op, 0, sizeof(op));
    op.current_len = (unsigned)chunk;
    if (ioctl(fd, I_MAP, &op) < 0) { perror("map"); return 1; }

    static unsigned char buf[2560 * 1440 * 2];
    const size_t chunks = total / cbytes;
    printf("bench: chunk=%dDW(%zuB) spin=%lldns  chunks/frame=%zu\n", chunk, cbytes, spin, chunks);

    unsigned long long nz = 0;
    for (int f = 0; f < 200; ++f)
    {
        long long t0 = now_ns();
        size_t off = 0;
        while (off < total)
        {
            op.current_len = (unsigned)chunk;
            op.offset_addr = 0;
            ioctl(fd, I_DMAW, &op);
            { long long s = now_ns(); while (now_ns() - s < spin) {} }
            ioctl(fd, I_READK, &op);
            memcpy(buf + off, op.data.read_buf, cbytes);
            off += cbytes;
        }
        long long t1 = now_ns();

        if (f == 0)
        {
            for (size_t i = 0; i < total; ++i) if (buf[i]) ++nz;
            printf("DATA nonzero=%llu/%zu  head=%02x %02x %02x %02x %02x %02x %02x %02x\n",
                   nz, total, buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7]);
        }
        if (f < 3 || f % 30 == 29)
            printf("frame %3d: %8.1f ms  (%.1f fps)\n", f, (t1 - t0) / 1e6, 1e9 / (double)(t1 - t0));
    }

    ioctl(fd, I_UMAP, &op);
    close(fd);
    return 0;
}
