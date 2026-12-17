# 从电脑预览到沙盘联调

先用 [README](../README.md) 的 PC 模式验证界面，再按本页从上到下联调。已有板端系统的用户请先备份同名文件，避免覆盖自己的模型和标定参数。仅用于封闭沙盘，首次通电断开电机供电，带电机测试时将车轮架空并准备物理断电。

## 1 · 复刻清单

| 模块 | 比赛配置与连接 | 验收依据 |
|---|---|---|
| 计算板 | 紫光同创 MES2L50H_100H，实装 PG2L100H-6FBG484 + RK3568 | 核对芯片丝印、板卡版本和 [FDC](../fpga/project/project.fdc) |
| 视频 | 前双目、后视 OV5640，SFP2 / YT8521 以太网输入，DDR3，PCIe | [四象限与三路辅助窗口](design/03_FPGA多路采集传输.md) |
| 座舱 | Linux AArch64、Qt5、OpenCV、HDMI 屏、音频输入输出，选配 ST7789 | [RK 软件](design/04_RK3568软件部分.md) · [小屏接线](../rk3568/display/README.md) |
| 执行 | MSPM0G3507、TB6612FNG、双编码器、电机、底盘、MPU6050 | [原理与引脚](design/05_M0主板小车.md) · [引脚表](../mcu/pinout.md) |
| 测距与指示 | UART3 激光测距，PA16/PA17 红外，WS2812B、蜂鸣器和 OLED | [SysConfig](../mcu/main.syscfg) · [驱动](../mcu/Driver/) |

电源、接口电平、跳线和连接器方向请按实物版本与厂商原理图核对。仓库没有完整底盘 CAD、整车电源设计、板卡系统镜像或摄像头外参，换车架后需要重新校正安装角度、速度环、距离和转向时间。

## 2 · FPGA

### 直接使用比赛码流

用 Pango Design Suite 2022.2-SP6.1 对照器件和约束，先用下载器把 [image_pcie_capture.sbit](../fpga/bitstream/image_pcie_capture.sbit) 加载到匹配的实验板。该文件来自主工程 generate_bitstream 的当前输出。不要将其用在 PG2L50H。按板卡手册安排 FPGA 配置与 RK 启动顺序，让 PCIe 枚举到端点。

### 从 RTL 重新生成

1. 在 PDS 打开 [工程](../fpga/project/project.pds)，核对 Logos2、PG2L100H、FBG484、-6 和顶层 [image_pcie_capture](../fpga/source/image_pcie_capture.v)。工程中暂缺的生成文件在下一步补齐。
2. 用 [10 组 IDF 参数](../fpga/project/ipcore/) 在本地恢复同版本 IP，输出放回各实例目录。PCIe 勾选生成 example_design，确保有 `project/ipcore/pcie_test/example_design/rtl/pcie_dma_ctrl/`。部分 IDF 继承旧器件标记，按实际器件复核后再生成。厂商加密 RTL、网表与原始 DMA 示例不随仓库分发。
3. 在仓库根目录运行以下命令。脚本按生成文件的逻辑内容校验版本，把窗口、增强寄存器、读写数据通路等改动应用到本地副本，遇到版本不符或本地修改会停止。可在 [差异清单](../fpga/dma_changes.json) 查看新增接口。
   
   ```bash
   python3 fpga/prepare.py --check
   python3 fpga/prepare.py
   ```

4. 在 PDS Tcl 控制台进入 `fpga/project`，执行 `source build_full_eth.tcl`。以 [Tcl 输入清单](../fpga/project/build_full_eth.tcl) 为准，依次检查综合、布局布线、时序与码流结果。现成码流与本地重编译的输出需分别验证。

### 以太网测试

给直连 FPGA 端口的电脑网卡设置 `192.168.0.3/24`，目标为 `192.168.0.2:8080`。安装 numpy、opencv-python 后执行 `python3 fpga/tools/eth_video_sender.py` 发彩条，或追加 `--video demo.mp4`。单包 4 字节帧头加最多 1468 字节像素，适配 MTU 1500。

直接送到 RK 的 UDP 模式另用 [pc_udp_push.py](../rk3568/ADAS_sw_test/pc_udp_push.py)。两条路径的接收端不同。

## 3 · RK3568

在有 Python 3.9+ 和 curl 的电脑上，从仓库根目录准备文件。

```bash
python3 tools/fetch.py vision
python3 tools/fetch.py sdk
```

第一条校验已有的两个检测模型并下载车道模型。第二条从 [Rockchip 官方 v2.3.2](https://github.com/airockchip/rknn-toolkit2/tree/v2.3.2/rknpu2/runtime/Linux/librknn_api) 获取头文件和 AArch64 库。离线环境可将 [Release](https://github.com/Macchiato-7782/rk3568-fpga-adas/releases/tag/v1.0.0) 文件放在一个目录，执行 `python3 tools/fetch.py vision --from-dir /path/to/files`。SDK 也可自行把匹配版本放入 `ADAS_sw_test/include/rknn_api.h` 和 `ADAS_sw_test/lib/librknnrt.so`。

复制 `rk3568/ADAS_sw_test` 与 `rk3568/mycode` 到板上 `/userdata/`。板上需要 C++17、make、pkg-config、Qt5 Widgets、OpenCV 开发库及匹配运行内核的编译目录。下面的驱动命令适用于有 root 权限的板端终端。

```bash
cd /userdata/mycode/driver
make KERNELDIR="/lib/modules/$(uname -r)/build"
insmod ./pango_pci_driver.ko
ls -l /dev/pango_pci_driver

cd /userdata/ADAS_sw_test
make adas
export LD_LIBRARY_PATH="$PWD/lib:${LD_LIBRARY_PATH:-}"
ADAS_NO_VEH=1 ADAS_NO_VOICE=1 ./adas --src pcie
```

找不到内核编译目录时，替换为板卡 BSP 中与运行内核匹配的构建目录。若已有同名驱动，先核对版本和设备节点。画面黑屏时依次检查 PCIe 枚举、设备权限、数据源、Qt 显示环境及模型加载输出。运行中用 `I` 开启画面增强，`9` 旁路，`0` 恢复自动。板端的 [启动脚本](../rk3568/ADAS_sw_test/adas_launch.sh) 会自动尝试加载驱动和启动语音，留到各模块验证完成再用。

## 4 · 小紫与车端

- 按 [语音说明](../voice/README.md) 部署小紫，按需把 `rk3568/display` 复制至 `/userdata/display`。先验证唤醒和告警，再配置自启动。
- 用 Keil MDK 打开 [工程](../mcu/keil/M0_Templant_FreeRTOS.uvprojx)。工程内引用 MSPM0 SDK 2.04.00.06，按本机安装路径修改 IncludePath 与 driverlib.a。可用 [配置脚本](../mcu/setup_mspm0_env.bat) 交互更新用户环境变量和工程路径，重新生成前备份 SysConfig 输出。新 SDK 的兼容性需要本地确认。也可核对目标后使用 [比赛 HEX](../mcu/firmware/competition.hex)。
- RK 端默认 `/dev/ttyS3`，TX 接 M0 UART1 RX（PB5），共地，先核对电平。115200 8N1，50 Hz，12 字节帧，CRC8 多项式 0x07。检查 `ADAS_SIM_ENABLE=0`。车轮架空、确认物理断电可用后，运行 `VEH_PORT=/dev/ttyS3 ./adas --src pcie`。不要把 `ADAS_NO_VEH` 设为 0，启动前应取消该变量。
- 首先验证禁行帧、亮灯、停车和接管后的 500 ms 超时停车，再低速测试。固件从未收到有效帧时仍可能处于本地控制模式，不能把拔串口当作急停。

## 验证范围

| 已检查的内容 | 结果 |
|---|---|
| Ubuntu 22.04 / OpenCV 4.5.4 / Qt 5.15.3 | 552 项状态测试、31 项红绿灯测试通过，PC 自动模式完成离屏截图 |
| FPGA | 增强仿真 328 项检查零错误，RGMII 校准、帧号异常、以太网拼接、辅助通道和窗口仿真也通过。两项旧测试台有端口位宽警告。本地厂商 IP 对照检查 225 个构建输入，恢复 23 个 DMA 文件 |
| 模型 | 两个 YOLO ONNX 结构检查通过，各 9 个输出；best 和 last 均能读出 14 类；RKNN 与部署目录逐个核对 SHA-256 |
| 语音 | 232 条提示音文件齐全，匹配单测通过，CPU 模式有唤醒与转写结果，部分短句漏字 |

**尚缺的实机验证**　没有连接原车完成 PDS 重新综合、Keil 重编译、NPU 实测或带电机闭环验收。现有 [下位机](../mcu/Driver/adas/adas_link.c) 只接收决策帧。[主机](../rk3568/ADAS_sw_test/veh_link.cpp) 能解析 0x81/0x82，但这份固件不发送这些上行帧，也未完整实现路口状态 14–16 和新版分阶段变道。完整传感器回传与动作联调仍需相应版本的下位机固件。

[设计笔记](design/) 和 [联调记录](protocol/) 保留比赛期间的多版本说明，可能出现历史目录和待验收能力。当前可用步骤以本页、仓库源码和 [模型清单](../SHA256SUMS) 为准。
