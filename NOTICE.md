# 来源、授权与致谢

感谢紫光同创提供 MES2L50H_100H 平台、Pango Design Suite 和 PCIe 参考设计，感谢赛事组织方、硬件厂商、开源作者及数据集贡献者。仓库记录比赛方案的集成与改动。下表列出主要依赖，保留各自的许可证、署名和使用条件。

| 来源 | 本项目的使用方式 |
|---|---|
| [紫光同创](https://www.pangomicro.com/) | PG2L100H 硬件、PDS、DDR3、PCIe、FIFO 等 IP 及示例。自有工程保存设计参数、约束、配套 RTL 与增量改动。生成 IP 和厂商保密代码由用户从合法取得的工具本地恢复。Linux PCIe 驱动按文件声明为 GPL v2。 |
| [Rockchip RKNN-Toolkit2](https://github.com/airockchip/rknn-toolkit2) · [RKNN Model Zoo](https://github.com/airockchip/rknn_model_zoo) | RK3568 推理、模型转换和参考后处理。头文件、运行库从上游获取，遵循厂商条款。 |
| [Ultralytics](https://github.com/ultralytics/ultralytics) · [Rockchip YOLO11 分支](https://github.com/airockchip/ultralytics_yolo11) | YOLO11n 基础模型和检测框架。保留比赛所用的 [导出代码及原许可证](training/signs/ultralytics_yolo11/LICENSE)，训练配置做了路径适配。14 类参数为项目微调结果。 |
| [UFLDv2](https://github.com/cfzd/Ultra-Fast-Lane-Detection-v2) · [CULane](https://xingangpan.github.io/projects/CULane.html) · [COCO](https://cocodataset.org/) | 车道网络与通用目标识别的上游方法、数据和预训练能力。转换版本仍受原始模型条款约束。 |
| [TT100K](https://cg.cs.tsinghua.edu.cn/traffic-sign/)、TraCon 与 Roboflow Universe 各数据作者 | 限速、锥桶、水马及斑马线样本来源。具体贡献者、项目链接与版本列在 [数据来源表](training/README.md#重新训练)。 |
| [sherpa-onnx](https://github.com/k2-fsa/sherpa-onnx) · [Silero VAD](https://github.com/snakers4/silero-vad) · [pypinyin](https://github.com/mozillazg/python-pinyin) · [edge-tts](https://github.com/rany2/edge-tts) | 语音唤醒、流式识别、离线复核、语音活动检测、拼音匹配和 Microsoft 晓晓音色提示音。各预训练模型和音色沿用上游限制。 |
| [TI MSPM0 SDK](https://www.ti.com/tool/MSPM0-SDK) · [FreeRTOS](https://github.com/FreeRTOS/FreeRTOS-Kernel) · [Keil](https://www.keil.com/) | 芯片支持包、启动与生成代码、车端实时任务和编译工具。保留文件中的 TI、Arm、FreeRTOS 等版权说明。 |
| [OpenCV](https://opencv.org/) · [Qt](https://www.qt.io/) | PC 自测、图像处理和座舱绘制。 |
| [OpenCV YuNet](https://github.com/opencv/opencv_zoo/tree/main/models/face_detection_yunet) · [FFmpeg](https://ffmpeg.org/) | 演示视频的人脸检测与本地转码，另按镜头固定遮挡前景及背景人物。 |

原创代码按 [GNU AGPL v3.0](LICENSE) 发布。第三方代码、模型、音色、赛标、商标、照片和演示视频不统一改授此许可。比赛视频中的道路样片与界面截图用于展示算法，部分保留原素材水印，原始拍摄者和授权范围未全部核实。引用时请保留相应来源，另行使用素材前核对授权。
