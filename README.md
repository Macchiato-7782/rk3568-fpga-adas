# 异构融合多路感知高级智驾系统

**小紫智驾 · RK3568 × PG2L100H × MSPM0G3507**

[![紫光号整车与前双目摄像头](docs/images/banner.png)](https://github.com/Macchiato-7782/rk3568-fpga-adas/releases/download/v1.0.0/demo.mp4)

**[下载 3 分钟实车演示](https://github.com/Macchiato-7782/rk3568-fpga-adas/releases/download/v1.0.0/demo.mp4)** · [下载模型](https://github.com/Macchiato-7782/rk3568-fpga-adas/releases/tag/v1.0.0) · [上板指南](docs/BUILD.md) · [训练与量化](training/README.md) · [技术文档](docs/design/00_README_文档索引.md)

## 作品简介

| 参赛信息 | 内容 |
|:---|:---|
| **作品名称** | 异构融合多路感知高级智驾系统 |
| **参赛厂商** | 紫光同创 |
| **参赛平台** | RK3568_MES2L100H |
| **开发方向** | 以紫光同创 FPGA 为核心的高级辅助驾驶系统 |

本作品基于紫光同创 **MES2L50H_100H（RK3568 + FPGA）** 平台，构建软硬协同的高级辅助驾驶系统与智能车机。

**FPGA** 并行完成前双目、后视等多路视频（含 SFP 输入）的采集、拼接与图像预处理，经 PCIe 低延迟传输至 RK3568。

**RK3568** 部署多模型，可以自动识别车道线虚实、红绿灯、行人车辆、斑马线与锥桶、水马，并自动判别夜间、隧道、雾天、逆光场景，实时下发 LUT 给 FPGA 做自适应图像增强。

激光、红外测距与视觉检测融合，在 **3D 数字孪生** 中贴合真实距离，支撑红灯停走、虚实变道、斑马线减速、行人刹停、碰撞预警与路口分流，并以鸟瞰地图、箭头和物理灯带呈现。

车机**「小紫」**提供智能语音预警与交互。小车由 **MSPM0G3507** 控制，编码器速度闭环 + TB6612 驱动，接收决策帧并联动转向/刹车灯/蜂鸣器报警。

整机采用**「上位机决策 + 下位机执行」**双层架构，兼顾低延迟、安全冗余与工程可落地，可在沙盘完成变道、红绿灯启停、路口分流与避障演示。

> 以上为参赛作品简介。当前公开源码的实现范围和下位机版本差异见[复刻指南](docs/BUILD.md#验证范围)。

## RK3568 座舱实拍

观察屏幕上方的风险提示、中间的动作箭头和左下角的俯视车道。下面两组画面来自板端网流演示，点击可看原图。

| 实线 · 拒绝变道，提示保持车道 | 虚线 · 允许变道，显示右转箭头 |
|:---:|:---:|
| ![实线禁变](docs/images/rk-solid.jpg) | ![虚线右转](docs/images/rk-dashed.jpg) |
| **红灯 · 路口显示停车标志** | **左转车道 · 匹配左侧信号并指示方向** |
| ![红灯停车](docs/images/rk-stop.jpg) | ![左道选灯](docs/images/rk-junction.jpg) |

<details>
<summary>演示视频时间轴与对应源码</summary>

| 视频位置 | 可以看到什么 | 对应代码 |
|---|---|---|
| 00:11 | 车体结构、双目模组、主控与电机驱动 | [引脚表](mcu/pinout.md) |
| 00:43 | 多路采集、拼接与 PCIe 传输 | [FPGA 顶层](fpga/source/image_pcie_capture.v) |
| 00:59 | 车道、目标、斑马线与光照变化 | [感知](rk3568/ADAS_sw_test/adas_perception.cpp) · [车道](rk3568/ADAS_sw_test/lane_detect.cpp) |
| 01:29 | 激光与红外测距、3D 障碍物和路口分流演示 | [决策](rk3568/ADAS_sw_test/adas_state.cpp) · [3D 视图](rk3568/ADAS_sw_test/adas_chase.cpp) |
| 02:20 | 小紫的离线识别、风险提示和交互 | [语音服务](voice/voice_service.py) · [指令词表](voice/指令词表.md) |

</details>

## 从哪里开始

| 你的目标 | 入口 |
|---|---|
| 在电脑上跑起来 | 下方 PC 演示，使用仿真感知，不需要板卡 |
| 复刻比赛硬件 | [装配与部署](docs/BUILD.md) → [FPGA](fpga/) → [RK3568](rk3568/ADAS_sw_test/) → [小车](mcu/) |
| 直接拿模型 | [交通目标 RKNN](https://github.com/Macchiato-7782/rk3568-fpga-adas/releases/download/v1.0.0/yolo11n_adas14_640.rknn) · [通用目标 RKNN](https://github.com/Macchiato-7782/rk3568-fpga-adas/releases/download/v1.0.0/yolo11n_coco.rknn) · [车道 RKNN](https://github.com/Macchiato-7782/rk3568-fpga-adas/releases/download/v1.0.0/ufldv2_culane_res18_320x1600.rknn) |
| 继续训练 | [14 类 best.pt](training/runs/adas14/weights/best.pt) · [ONNX 与外部权重](training/runs/adas14/weights/) · [训练曲线](training/runs/adas14/results.png) |
| 排查联调问题 | [实测范围与版本差异](docs/BUILD.md#验证范围) · [串口协议](docs/protocol/) · [依赖与授权](NOTICE.md) |

### PC 演示

在 Ubuntu 22.04 或带 GUI 的 WSL 中运行。首次启动保持车控串口和语音关闭。

```bash
git clone https://github.com/Macchiato-7782/rk3568-fpga-adas.git
cd rk3568-fpga-adas
sudo apt install build-essential pkg-config libopencv-dev qtbase5-dev iverilog python3 curl
bash tools/check.sh
cd rk3568/ADAS_sw_test
make pcui
ADAS_NO_VEH=1 ADAS_NO_VOICE=1 ADAS_SIZE=1280x720 ./pcui --auto
```

按 `Z` 进入 3D 视图，`1 / 2 / 3` 切换车道，左右方向键申请转向，空格停车，`R` 复位。无桌面的机器可用 `QT_QPA_PLATFORM=offscreen ADAS_NO_VEH=1 ADAS_NO_VOICE=1 ./pcui --auto --seconds 5 --shots /tmp/adas-shots` 导出画面。

## 一帧图像如何变成一次制动

```mermaid
flowchart LR
    C["前双目 / 后视 / SFP"] --> F["PG2L100H<br/>同步、拼接、DDR3"]
    F -->|PCIe DMA| N["RK3568 NPU<br/>YOLO11 + UFLDv2"]
    N --> D["融合与决策"]
    N -->|场景分类与 LUT| F
    D --> H["Qt 座舱 / 鸟瞰 / 3D"]
    D --> V["小紫语音"]
    D -->|UART 50 Hz| M["MSPM0G3507"]
    S["激光 / 双侧红外"] --> M
    M -. 协议预留回传 .-> D
    M --> A["编码器闭环 / TB6612 / 灯带"]
```

- **采集与增强**　主工程接入 3 路 OV5640 和 1 路以太网视频，另写 3 路辅助图像窗口。RK 根据夜间、隧道、雾天和逆光等场景更新 FPGA 的 RGB 查找表。
- **感知与决策**　通用目标、交通设施和车道模型分工处理，配合红绿灯判色、虚实线判断和距离信息，实现停车、限速、变道提示及防碰撞预警。
- **车机与执行**　Qt 展示车道、风险方向和障碍物距离。小紫用本地语音模型识别指令，车端独立完成速度闭环、测距保护与灯光控制。

| 前双目与车架 | RK3568 + FPGA 异构板 | 沙盘路口 |
|:---:|:---:|:---:|
| ![前双目与排线](docs/images/cameras.jpg) | ![开发板](docs/images/board.jpg) | <img src="docs/images/track.jpg" alt="沙盘中的限速、锥桶和斑马线" height="208"> |

<details>
<summary>展开 3D 距离融合与双侧告警渲染样例</summary>

| 3D 行人与距离融合预览 | 近距离与双侧红外告警预览 |
|:---:|:---:|
| ![行人预览](docs/images/v13_fusion_ped_0.8m_at_wall.png) | ![近距离告警预览](docs/images/f4_frame_0.4m_irLR.png) |

</details>

> **复刻边界**　本项目用于封闭沙盘教学和竞赛。当前下位机源码实现了决策帧接收，缺少新版状态和事件回传，不能据此复现视频中的全部联动。FPGA 可下载比赛码流，重新综合需本地生成厂商 IP。大模型和视频放在 Release，原始训练图库需另行取得。

## 致谢与许可

感谢紫光同创、Rockchip、TI、Ultralytics、UFLDv2、sherpa-onnx、FreeRTOS 及各数据集作者。详细引用见 [来源与致谢](NOTICE.md)。

原创代码采用 [AGPL-3.0](LICENSE)。第三方代码、模型、厂商组件及媒体的适用范围见 [NOTICE](NOTICE.md)。
