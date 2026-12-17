# 车载语音预警模块 · 板端部署说明 (dist/voice, v1.1)

## 0. 前提
- 开发板：GM-3568JBAF（RK3568 + 紫光同创 FPGA），Debian 12，Python 3.10
- 音频：ES8388(card 0) + EUA2310 功放 + JP11 4P2.0 喇叭
- 小车已接 /dev/ttyS3（本模块只做旁路监听，不动串口帧）

## 1. 传输与安装
把本目录整体拷到板子（建议直接放 `/userdata/voice`），然后：
```bash
cd /userdata/voice
bash install.sh            # 离线安装 numpy/sherpa-onnx(RKNN版)/pypinyin + xdotool/socat
bash selftest.sh           # 自检：依赖/声卡/模型/喇叭/事件注入闭环
```
- 若提示 RKNN 模型版本错误：`bash install.sh --upgrade-rknn`（自动备份原库）
- 指定 Python：`PYTHON=/path/to/python3 bash install.sh`

## 2. 启动
```bash
bash run.sh                # 语音服务（voice.log；需 X11 桌面, xdotool 注入按键）
```
ADAS 侧（hook 已改好，见 adas_integration/）：
```bash
cd /userdata/ADAS_sw_test && make adas
# v1.9 起: ./adas 或桌面图标会自动拉起语音服务(未运行且 /userdata/voice/run.sh 存在时)
# 也可手动: bash /userdata/voice/run.sh 后再 ./adas
```

## 2.1 语音服务自启 (v1.9)
- `./adas` 直接运行 / 桌面图标(`adas_launch.sh`) 都会**自动启动语音服务**（已在运行则跳过）
- 禁用: `ADAS_NO_VOICE=1 ./adas`；自定义脚本: `VOICE_RUN_SH=/path/run.sh ./adas`
- 检查: `pgrep -f voice_service.py`；`tail /userdata/adas.log` 应见 `[Voice] 已自动启动语音服务`

## 2.2 按 R 复位联动 (v2.0)
- ADAS 按 `R`（归正）时同步通知语音**软复位**：停止当前播报（含音乐）、清空播报队列、清空报警冷却、取消音乐续播、退出当前对话
- 保留：静音设置（用户主动静音不会被 R 取消）、已加载模型（无需重启服务）
- 事件协议：`voice_tap` 下一帧携带 `"reset":1`；语音侧打 `[RESET]` 日志

## 2.5 无麦克风/喇叭时的验证 (配件未到也能做)
```bash
bash verify_nohw.sh
```
| 步骤 | 验证内容 | 无需硬件如何判定 |
|---|---|---|
| 1 | 依赖 + RKNN | 打印 kws/asr provider=rknn |
| 2 | 声卡通路 | `aplay -D plughw:0,0` 成功(无声正常)；`arecord` 可能 WARN(ES8388采集限制, USB麦到位自动接管) |
| 3 | **NPU 模型自检** | KWS/ASR 用自带测试 wav 在 rknn(NPU) 上推理通过 |
| 4 | 事件注入闭环 | 服务启动后注入 8 类演示事件，检查日志含全部 `[PLAY]` 词条(真实模式也打日志) |
| 5 | **WAV 全链路** | 用 `audio_samples/wake_*.wav` 仿真：日志出现 `WAKE[asr:你好小紫]→[PLAY] WK_ACK→[PLAY] CHAT_HELLO` |
- 期望输出结尾：`NO-HW VERIFY PASS`
- **新版 librknnrt 隔离**：只放在 `lib/`，由 run.sh/verify_nohw.sh/selftest.sh 通过 `LD_LIBRARY_PATH` 使用，**不影响 ADAS 的系统库**
- ADAS 联调(无声验证)：先 `run.sh`，再启动 ADAS 跑场景，`grep '\[PLAY\]' voice.log` 看真实事件是否触发播报
- 配件到后：`arecord -l` 应多出 USB 卡 → `run.sh` 真人唤醒；喇叭接上后 `aplay -D plughw:0,0 prompts/WK_ACK.wav` 应出声

## 3. 交互 (v1.1: 唤醒走 ASR 本地鲁棒匹配, 在 NPU)
- 唤醒词：**你好小紫 / 嗨小紫**（ASR 识别文本 → 拼音+编辑距离本地匹配，前缀硬约束+自适应阈值，防误触）
  - 可配 `wake.mode`: `asr`(默认,NPU) / `kws`(CPU关键词,可选) / `both`
- 唤醒应答"我在" → 说话 → 端点（文本 600ms 不增长 / 尾静音 700ms / 6s 兜底）→ 规则意图 → 女声回复
- 指令示例：现在车速/限速多少、现在什么灯、在哪个车道、前方有什么、打开/关闭语音播报、静音、
  声音大/小点、切换视图、左转/右转/直行、停车、复位、加速、一二三车道
- **音乐**：说"放首歌/来点音乐/听歌"播放内置音乐（音频 10s~1m05s，最低优先级，
  **任何预警播报都会打断它，打断结束后自动从断点继续，直到播完**；
  说"停止音乐/别放了"停止；播放时仍可唤醒说话）
- 预警播报：红/绿灯、限速、闯红灯、左/前/右行人危险、前车危险、车辆过近、障碍物、
  侧方来车、实线禁变、正在向左/右变道、当前时速N+超速、斑马线、停车牌

## 4. 配置 (config.json)
| 键 | 说明 |
|---|---|
| provider | rknn(NPU) / cpu |
| wake.mode/words/threshold | 唤醒模式/唤醒词/阈值(默认 0.75, 前缀硬约束) |
| match.threshold | 指令意图匹配阈值(默认 0.72) |
| kws.* | KWS 关键词模型(**固定 CPU**, 3.3M/int8 极轻, 实时无压力) |
| asr.* | rk3568 RKNN 流式 ASR(**NPU**, 启动子进程预检; 失败自动降级 CPU int8) |
| audio.capture_device | auto=优先 USB 麦, 回退 card0 |
| endpoint | 600/700/6000ms |
| cooldowns | 各类报警冷却秒数(防重复播报) |

## 5. 故障排查
| 现象 | 处理 |
|---|---|
| 无声 | `aplay -l` 查 card0；`aplay -D plughw:0,0 prompts/WK_ACK.wav`；查功放/音量 |
| 无播报 | 服务与 ADAS 是否都起；`ls /tmp/veh_voice.sock`；voice.log 中 `[PLAY]` |
| RKNN 报错 | 默认隔离库(lib/librknnrt.so 2.3.2)已够用；如仍报版本错，可选 `install.sh --upgrade-rknn`(自动备份，可回滚) |
| 唤醒不灵 | 调 `wake.threshold` 0.75→0.70；噪音大可回 `wake.mode=kws`(CPU) |
| 误唤醒 | 提高 `wake.threshold`→0.80；当前已含前缀硬约束 |
| xdotool 无效 | `echo $DISPLAY` 应为 :0（run.sh 已导出）|

## 6. 版本记录
- v1.1：唤醒改为 ASR+本地鲁棒匹配（NPU）；新增拼音/编辑距离匹配（pypinyin）；全量回归通过
- v1.2：KWS 官方流程转 RKNN（rk3568）
- v1.3：播放固定 `plughw:0,0`；真实模式打 `[PLAY]` 日志；**librknnrt 2.3.2 隔离到 `lib/`，不影响 ADAS**
- v1.4：**KWS 固定 CPU（轻量实时）**；ASR rknn 子进程预检+**失败自动降级 CPU**；selftest 独立测试；verify 加固（服务就绪检查/日志尾部）
- v1.5：预检改为**真实音频推理+错误嗅探**（可捕获运行期 C++ 退出）；rknn `num_threads=1`（官方要求 1/0/-1…）；selftest 用真实唤醒音；第 4 步等待全部词条播完再判定
- v1.6：预检结果**缓存 24h**（二次启动秒开）；服务打印 `READY`，verify/selftest **等就绪再注入**（最长 150s）；第 4 步等词条最长 60s、第 5 步仿真超时 90s
  - 注意：若日后修复了 NPU 运行库想重新预检，删除 `/userdata/voice/.probe_asr_rknn.json` 即可
- v1.7：新增**音乐播放**（"放首歌/音乐/听歌"→`audio/music.wav` 10s~1m05s，最低优先级，可被任意预警打断；"停止音乐"停止；异步播放不阻塞聆听）
- v1.8：**音乐断点续播**——被预警打断后自动从断点继续直到播完（记录播放位置，队列空即续播）；停止/静音则清空续播
- v1.9：**语音服务自启**——`./adas` 与桌面图标都会自动拉起语音服务（可 `ADAS_NO_VOICE=1` 禁用；`VOICE_RUN_SH` 自定义路径）
- v2.0：**R 键语音软复位**——停播报(含音乐)/清队列/清冷却/取消续播/退出对话；保留静音设置；`tools/run_reset_test.sh` PASS
- v2.3：**全交互鲁棒性 + 实时识别显示**
  - 唤醒词扩充：`你好小紫 / 嗨小紫 / 你好小 / 嗨小 / 小紫` 都回"我在"；KWS+ASR **双通道**同时听
  - 意图同义词扩充（跑多快/红绿灯/大声点/提速/重置/左拐…）、新增"打开/关闭预警"；修正"前面路口"误触"前面路况"
  - `run.sh` 前台运行**实时显示日志**(tee)：`[wake-asr]`(唤醒前听写) / `[听]`(命令窗部分结果) / `[识别]`(最终文本)
- v2.4：**回声修复**——播报期间丢弃采集(不回灌队列)，播完等 0.25s 清队列再开听；`listen` 前双保险清空。
  解决"唤醒应答'我在'被麦克风回录 → '小点声'识别成'我在点声'"及回复自我唤醒问题
- v2.5：全工程体检修复 4 个 bug（M3 方位传参/音乐失败死循环/音乐中对话阻塞与空闲续播/日志写竞态）；全量回归 PASS
- v2.6：命令窗改用**非流式 Paraformer 离线解码**（准确率 3/10→10/10）；AGC 关闭修复（shlex）；新增 `input_gain` 软件增益；全量回归 PASS
