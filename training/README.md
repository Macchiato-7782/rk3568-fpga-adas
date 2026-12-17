# 模型、训练与量化

[返回首页](../README.md) · [下载部署模型](https://github.com/Macchiato-7782/rk3568-fpga-adas/releases/tag/v1.0.0) · [校验值](../SHA256SUMS)

从仓库根目录运行 `python3 tools/fetch.py vision` 即可配齐 [板端程序](../rk3568/ADAS_sw_test/main_sw_test.cpp) 默认加载的三个文件。**只做部署时不需要训练或安装 PyTorch。**

| 任务 | 输入 | 训练或转换入口 | RK3568 部署文件 |
|---|---|---|---|
| 人、车、交通灯等 | 640 × 640 | [COCO ONNX](coco/yolo11n.onnx) · [模拟推理](coco/test_model_sim.py) | [yolo11n_coco.rknn](../rk3568/ADAS_sw_test/yolo11n_coco.rknn) |
| 限速、锥桶、水马、斑马线 | 640 × 640 | [比赛训练产物](runs/adas14/) · [训练脚本](signs/train_adas14.sh) | [yolo11n_adas14_640.rknn](../rk3568/ADAS_sw_test/yolo11n_adas14_640.rknn) |
| 车道与虚实线 | 高 320 × 宽 1600 | [UFLDv2 转换和验证](lane/) | [ufldv2_culane_res18_320x1600.rknn](https://github.com/Macchiato-7782/rk3568-fpga-adas/releases/download/v1.0.0/ufldv2_culane_res18_320x1600.rknn) |

## 14 类快模型

类别 0–10 依次对应 20 到 120、间隔 10 的限速牌，11 为 cone，12 为 water_barrier，13 为 zebra。YOLO11n 从 [预训练参数](signs/yolo11n.pt) 起步，100 轮、batch 32、输入 640。赛时记录 train / val / test 为 6029 / 554 / 1950，最后一轮 val mAP50 为 **0.298**。远处的小限速牌容易漏检，演示效果不代表全场景准确率。

[best.pt](runs/adas14/weights/best.pt) · [last.pt](runs/adas14/weights/last.pt) · [参数](runs/adas14/args.yaml) · [逐轮指标](runs/adas14/results.csv) · [混淆矩阵](runs/adas14/confusion_matrix_normalized.png)

![14 类模型训练曲线](runs/adas14/results.png)

### 直接转换

[best.onnx](runs/adas14/weights/best.onnx) 和 [best.onnx.data](runs/adas14/weights/best.onnx.data) 必须同目录并保留原名。图有 9 个输出，使用 [Rockchip 适配导出器](signs/ultralytics_yolo11/)；更换输出布局需同步修改板端解码。PT 保存路径和 ONNX 调试路径已匿名化，张量数据保持原样。

在 Linux x86_64、Python 3.10 的独立环境中准备 RKNN-Toolkit2 2.3.2。校准清单每行一个可读图片绝对路径，选择接近部署输入的画面，覆盖全部类别。以下命令从仓库根目录开始。

```bash
python3.10 -m venv .venv_rknn
source .venv_rknn/bin/activate
python -m pip install rknn-toolkit2==2.3.2
cd training/signs
bash convert_rknn.sh ../runs/adas14/weights/best.onnx /path/to/calib.txt ./custom.rknn
python adas14_rknn_test.py ../runs/adas14/weights/best.onnx /path/to/test_images ./predictions /path/to/calib.txt
```

车道模型使用另一套归一化参数。回到仓库根目录执行 `python3 tools/fetch.py lane-onnx`，再用 `python training/lane/convert_ufld.py training/lane/ufldv2_culane_res18_320x1600.onnx lane_new.rknn /path/to/lane_calib.txt`。COCO 和车道使用第三方预训练网络，未提供从零训练它们的私有工程。转换时请保留原 RKNN 作为比对基准。

### 重新训练

从仓库根目录进入 `training/signs`。建议使用 Linux 和独立 GPU 环境，按显卡安装配套的 torch、torchvision。原始训练环境没有完整锁定，配置文件以赛时记录为准。

```bash
cd training/signs
python3.10 -m venv .venv_train
source .venv_train/bin/activate
export YOLO_CONFIG_DIR="$PWD/.yolo-config"
python -m pip install ultralytics opencv-python onnx onnxscript onnxslim
```

先按下表取得原始数据。图片、平台下载凭据和个人路测素材均不随仓库分发。链接和版本来自训练工程的数据源记录，数据使用遵循各项目许可。Roboflow 数据按 YOLO 格式放到各目录下的 `train|valid|test/{images,labels}`。

| 相对位置 | 数据来源 |
|---|---|
| `TT100K/data.zip` | [清华大学 TT100K](https://cg.cs.tsinghua.edu.cn/traffic-sign/)，包内含 `data/annotations.json` |
| `datasets/TraCon/Cone-Detection-main/TraCon_dataset` | TraCon 的 images 和 labels 子目录，按数据集划分 |
| `datasets/cone_b2tsm` | [trafficcone v2](https://universe.roboflow.com/trafficcone/traffic_cone-b2tsm/dataset/2) |
| `datasets/cone_sssvc` | [sssvc v1](https://universe.roboflow.com/sssvc/cone-ze92u/dataset/1) |
| `datasets/cone_utem` | [utem cone v2](https://universe.roboflow.com/utem/cone-bhcue/dataset/2) |
| `datasets/cone_traffciccone` | [traffciccone v2](https://universe.roboflow.com/traffciccone/traffic-cones-vregv-q3nvu/dataset/2) |
| `datasets/water_utem_barrier` | [utem barrier v2](https://universe.roboflow.com/utem/barrier-qj7tx/dataset/2) |
| `datasets/zebra_crosswalkplan` | [crosswalkplan v1](https://universe.roboflow.com/crosswalkplan/crosswalk-1zsz6-uehjk/dataset/1) |
| `datasets/zebra_ds2` | [crosswalk detection v5](https://universe.roboflow.com/data-set-crosswalk-detection/crosswalk-detection-zdqtr/dataset/5) |

```bash
python make_tt100k_pl.py
python make_adas.py
python make_adas14.py
python trim_cone.py
python fix_calib14.py
python verify_adas14.py
bash train_adas14.sh
bash export_onnx.sh runs/adas14/weights/best.pt 640
```

中间的 19 类映射用于生成 14 类训练集。`trim_cone.py` 会删除生成目录中一半锥桶训练样本，只在新生成的副本中执行一次。`fix_calib14.py` 会清理坏图并重建标定列表。先检查样本数、类别分布和 `adas14/adas14_calib.txt`，数据缺失时先补齐。重复训练时以实际输出目录为准。切换回 RKNN 环境后再做转换。
