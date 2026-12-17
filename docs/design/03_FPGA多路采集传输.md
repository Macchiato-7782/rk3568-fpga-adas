# FPGA 多路采集传输

> 比赛设计记录 · [返回项目](../../README.md) · [当前复刻步骤与已知差异](../BUILD.md)。文中的包名、历史路径与联调目标保留原记录。

> 平台：紫光同创 Logos2 **PG2L100H-6FBG484**（板卡 MES2L50H_100H），PDS 2022.2-SP6.1
> 范围：多路 OV5640/以太网采集 → 四象限拼接/双目融合 → DDR3 帧缓存 → PCIe DMA → RK3568
> 基线：`ADAS_Full_Package_20261027/02_FPGA_Project`；多路/7 路主工程在 `fpga_ziguan/Power inspection Dji/Camera_ddr_dma_pcie_rk3568`

---

## 1. 版本谱系（先看这一节，避免把不同版本混在一起）

| 版本 | 目录 | 视频源 | 写 DDR 通道 | 输出 |
|---|---|---|---|---|
| V1 单目 | `Camera100K_mycamera` | 2 个 OV5640 接口，仅使能 CMOS_2（1 路） | `axi4_ctrl` 1 路 1280×720 | 4 帧乒乓 → PCIe |
| V2 四路+融合 | `eth_pcie_src/source_bak_fusion_20260914` | 3×OV5640 + 1×彩条（4 象限） | `cam4_quad_wr` 4 路 + 融合第 5 路 | DMA 可切拼图/融合图 |
| V3 以太网单源 | 交付包 `eth_pcie_src/source` | **仅 1 路以太网**（3 路相机只剩 SCCB） | `cam4_quad_wr` 仅 CH0 使能 | 整帧 1280×720 → PCIe |
| V4 7 路主工程 | `fpga_ziguan/.../Camera_ddr_dma_pcie_rk3568` | 3×OV5640 + 1×以太网（4 象限）+ 3 路 aux | `cam4_quad_wr` 7 路 | 2340 块/帧，M1/M2/M3 窗口 |

> 交付包内 `eth_pcie_src` 与 `fpga_ziguan/eth_pcie_src` 的 RTL 逐字节相同（MD5 比对），差别仅在备份目录与构建产物。
> 顶层注释「3 路 OV5640 + 1 路彩条 → 2560×1440」与当前实现不一致，实际参数是 1280×720、单源。

---

## 2. 系统架构

```
┌────────────────────── FPGA (PG2L100H) ──────────────────────┐
│  3×OV5640 ─┐                                                │
│  SFP/以太网 ─┼→ 采集/对齐/降采样 → 四象限拼接(2×2)            │
│  彩条/aux ──┘        │                                      │
│                      ▼                                      │
│              cam4_quad_wr (4/7 路轮询写)                     │
│                      │ 128bit 突发                          │
│                      ▼                                      │
│                 DDR3 帧缓存（32MB，4 帧 × 8MB）              │
│                      │                                      │
│              ddr_frame_rd（窗口/整帧）                       │
│                      │ 128bit → R_FIFO                      │
│                      ▼                                      │
│              PCIe DMA (Gen2 x2) ──► RK3568                  │
└─────────────────────────────────────────────────────────────┘
```

数据率：每路相机 1280×720 RGB565 @30fps ≈ 52.7MB/s；4 象限拼接后整帧 1.84MB，PCIe 实测带宽由 `pcie_bench` 测量（见第 12 节）。

---

## 3. 多路采集

### 3.1 相机映射

| 逻辑通道 | 物理接口 | 说明 |
|---|---|---|
| CAM0 | `cmos1`（40P 左目） | 左上象限 |
| CAM1 | `cmos2`（40P 右目） | 右上象限 / M3 前视 |
| CAM2 | `cmos4`（FMC 子卡模块 B） | 左下象限 / M3 后视 |
| CH3 | 彩条（V2）/ 以太网（V3/D） | 右下象限 |

### 3.2 OV5640 初始化链路

```
ddr_init_done → power_on_delay → initial_en → reg_config → i2c_com → cmos*_scl/sda
```

- `power_on_delay.v`（50MHz）：
  - 5.24ms（`19'h40000`）→ PWDN 拉低
  - 1.31ms（`16'hffff`）→ RESET 拉高
  - 20.97ms（`20'hfffff`）→ `initial_en=1`
  - 一个实例可同时复位两颗相机（`camera2_rstn` 由 `camera_rstn_reg` 同源驱动）。
- `reg_config.v`：357 条寄存器，20kHz SCCB；器件地址 `0x78`；关键项：
  - `0x3035=0x21`、`0x3036=0x34` → PCLK≈42MHz（输入 24MHz）
  - `0x3808/09/0A/0B` → 1280×720
  - `0x4300=0x60` → RGB565
  - `0x3503=0x00` → 启动输出
- `i2c_com.v`：`cyc_count` 0~41；SCL 在 4~39 拍翻转；SDA 三态；每字节第 9 拍采样 ACK。

### 3.3 8bit → 16bit 拼接

- `cmos_8_16bit.v`：`GTP_IOCLKDIV_E2` 硬件二分频（pclk 84MHz → pixel_clk 42MHz）。
- 偶数字节锁存、奇数字节拼高：`{高8bit, 低8bit}`；`de` 与数据同拍打 3 拍跨到 `pixel_clk` 域。
- 设计动机：数据率不变（672Mbps），后续逻辑跑 42MHz 更易收敛。

### 3.4 对齐与降采样

- `cam_row_align.v`：行对齐，丢弃多余行/补零（H_ACTIVE=1280，V_ACTIVE=720）。
- `cam_decimate.v`：2× 降采样到 640×360（`H_STEP/V_STEP` 仅支持 1 或 2）。
- `eth_frame_gen.v`：`DECIM_EN=1` 时对以太网帧做同样的偶行偶列抽取。

---

## 4. 帧缓存与多路写

### 4.1 单路写通道 `cam_wr_chan.v`

- 像素 16bit → `W_FIFO_16i_128o`（16→128bit）→ 256B 突发。
- 写地址：

```
awaddr = frame_base×0x0080_0000 + QOFF + row×STRIDE + col×256
```

- `COL_NUM = QUAD_WB/256`（1280 宽 → 10 个突发/行）。
- **帧基址在 vsync 上升沿锁存**（`cam_wr_chan.v:110`）——曾在 EOF 后锁存，与帧号推进竞争，导致相邻帧写同一缓冲、画面撕裂（2026-09-30 修复）。
- EOF：`eof_pend` → FIFO 清空 → 5 拍后 `done_pulse`。

### 4.2 四路写控制器 `cam4_quad_wr.v`

- 4 个 `cam_wr_chan`，象限偏移：
  `QOFF_TL=0`、`QOFF_TR=QUAD_W×2`、`QOFF_BL=QUAD_H×STRIDE`、`QOFF_BR=BL+TR`。
- 轮询仲裁：授权保持到 `bus_req` 拉低（不能用 `burst_busy` 释放，否则会抢走刚启动的突发、每次丢 128 像素）。
- 帧控制：
  - 本代第一个 `done` → 记录 `cur_gen_buf`，推进 `wr_frame`（撞读帧则 +2）
  - `done_all = done | ~ch_present | ~CH_EN`（未接入通道不拖死整帧）
  - 全部 done 或 24bit 看门狗 → `frame_ready` + `frame_index`

### 4.3 帧布局（7 路主工程）

| 区域 | 帧内偏移 | 尺寸 | 块数(2560B) |
|---|---|---|---|
| 2×2 拼图 | 0 | 1280×720，stride 2560 | 720 |
| 左上 TL | 0 | 640×360 | 180 |
| 右上 TR | 1,280 | 640×360 | 180 |
| 左下 BL | 921,600 | 640×360 | 180 |
| 右下 BR | 922,880 | 640×360 | 180 |
| 以太网全幅 | 1,843,200 (0x1C2000) | 1280×720 | 720 |
| 前视 cmos2 | 3,686,400 (0x384000) | 640×360，stride 1280 | 180 |
| 后视 cmos4 | 4,147,200 (0x3F4800) | 640×360，stride 1280 | 180 |
| 融合图（V2） | 4,194,304 (0x400000) | 768×360，stride 1536 | 216 |

- 帧槽：`frame_index << 23` = **8MB/帧 × 4 帧 = 32MB**（`FRAME_SHIFT=23`）。
- DDR3 容量：15+3+10=28bit → 256MB。

### 4.4 双目融合（V2，`source/fusion/`）

```
stitch_top
 ├─ 逐行读 TL/TR（经由 axi_rd_arb 共享 DDR 读口）
 ├─ stitch_cal：SAD 扫描 dx∈[-128,128]，窗口 x∈[128,512)，每 8 帧、第 180 行标定一次
 ├─ stitch_engine：按 dx 对齐，重叠区线性羽化（RGB565 分量各自混合）
 └─ st_pack_burst：16bit→128bit 同步打包，突发写回融合区
```

- 参数：`W=640,H=360,DXR=128,FW=64,OUTW=768,CAL_DIV=8,CAL_ROW=180`。
- `ddr_frame_rd` 的 `rd_sel` 选择读「拼图」还是「融合图」。

---

## 5. 帧读出与窗口

### 5.1 `ddr_frame_rd.v`

- 参数：`FRAME_SIZE`（V3=1,843,200；V4=5,990,400）、`FRAME_CHUNKS`（720 / 2340）、`FRAME_SHIFT=23`、`FB_W=2`。
- 块边界：`o_dma_write_addr` 从 `0x9F → 0xA0` 翻转一次 = 主机取走 2560B。
- 换帧条件：`chunk_cnt ≥ chunks_sel-1 && rd_done_s1 && rd_empty`（必须本帧全部推入 R_FIFO 且主机已取空，否则帧尾会被冲掉）。
- 空闲软复位：24bit idle 计数全 1（约 134ms @125MHz）→ 补一次换帧，处理上位机重启/停读。

### 5.2 运行时窗口（M1/M2/M3 的关键）

| 寄存器 | 位域 | 含义 |
|---|---|---|
| BAR1 `0x190` | `[13:0]` | 窗口块数（2560B/块；0 = 默认整帧 2340） |
| BAR1 `0x1A0` | `[27:8]` | 窗口基址（帧内字节，256B 对齐） |

RK 侧窗口：

| 模式 | 基址 | 块数 | 内容 |
|---|---|---|---|
| M1 | 0x000000 | 720 | 2×2 拼图 1280×720 |
| M2 | 0x01C2000 | 720 | 以太网全幅 1280×720 |
| M3 | 0x0384000 | 360 | 前视 180 块 + 后视 180 块 |

窗口模式把每帧 PCIe 流量从 2340 块降到 720/360 块。

---

## 6. 以太网（SFP/RGMII）

### 6.1 物理层

- PHY：YT8521，RGMII 125MHz，SFP2 光电口。
- `rgmii_interface.v`：ODDR/IDDR + `GTP_IODELAY_E2` 延时旋钮：
  `RX_DATA_DELAY=247`、`RX_CTL_DELAY=247`、`TX_CLK_DELAY=100`（10ps/step）。
- 7 路主工程另有 `rgmii_rx_cal.v`：开机粗扫（步长 8）+ 细扫，运行中 1s 监控重标定。
- MDIO 未使用（PHY 走硬件 strap）。

### 6.2 UDP 帧格式（PC → FPGA）

```
每包：[5A][5A][fid_hi][fid_lo] + payload(≤1468B，RGB565 小端)
帧首覆盖 6 字节：[A5][5A][fid_lo][fid_hi][C3][3C]
1280×720×2 = 1,843,200B → 1256 包/帧
```

- 每包 IP 总长 1500B，正好不超 MTU。
- 线上流量约 1.91MB/帧，30fps ≈ **458Mbps**，1GbE 余量充足。

### 6.3 FPGA 帧重建

- `eth_frame_rx.v`：每包重新同步 `5A 5A`；`frame_id` 变化 → 新帧（vs 高 8 拍）；断流看门狗 ≈0.63s。
- `eth_frame_gen.v`：把 8 拍 vs 拉成整帧高电平；按 de 计 col/row；`STALL_LIMIT≈4.2ms`（大于发送端 1.3ms 卡顿、小于帧间 40ms 空隙）；`DECIM_EN` 可选 2× 抽取。

---

## 7. PCIe 与 DMA

### 7.1 链路

- 2 lane，HSSTLP 硬核；`pclk=250MHz`、`pclk_div2=125MHz`、`ref_clk=100MHz`。
- **注意**：`pcie_test.idf/.v` 写的是 `2.5GT/s`（Gen1），而顶层/约束注释写 Gen2 ×2；以板端 `lspci -vv` 的 LnkCap/LnkSta 为准。

### 7.2 BAR 映射

| BAR | 大小 | 用途 |
|---|---|---|
| BAR0 | 4KB | PCIe IP/CFG（基本不用） |
| BAR1 | 2KB | **DMA 控制寄存器**（驱动只映射这一块） |
| BAR2 | 4KB | **图像流窗口**（DMA 从此读 128bit 数据） |

### 7.3 BAR1 寄存器

| 偏移 | 方向 | 含义 |
|---|---|---|
| `0x100` | W | DMA 命令：`[9:0]` 长度-1(DW)，`[16]` 64bit 地址，`[24]` 读/写 |
| `0x110` | W | 主机地址低 32bit；写 0x110 触发一次传输 |
| `0x120` | W | 主机地址高 32bit |
| `0x190` | R（V3）/ R/W（V4） | 校验结果 / 窗口块数 |
| `0x1A0` | R（V3）/ R/W（V4） | 校验结果 / 窗口基址 |
| `0x1C0` | W | 三路增强使能（bit0 ETH / bit1 cmos2 / bit2 cmos4） |
| `0x1C4` | W | LUT 写入（20bit 打包，见 01 文档） |

### 7.4 一帧 DMA 时序（1280×720）

```
主机：0x100 = (640-1) | (1<<16) | (1<<24)   // 64bit 地址、写、640 DW
主机：0x110 = addr_lo（触发）; 0x120 = addr_hi
FPGA：从 BAR2 连续读 160×128bit = 2560B
      → 拆 20 个 128B MWr TLP → 主机
      0x9F→0xA0 翻转一次 → ddr_frame_rd 计 720 次 → 换帧
```

- MPS=128B（`MAX_PAYLOAD_SIZE=3'd0`），128 整除 4096，单 TLP 不跨 4KB。
- 每次传输 2560B 且目的缓冲页对齐 → 整次传输在同一 4KB 页内。
- 控制器另有硬件 4KB 检查：`target_addr[12] != req_l_addr[12] && |target_addr[11:0]` → 阻断并清 cfg_done。
- 实测约束：**640DW=2560B**；4KB 会黑屏（`frame_source.h:93`）。

---

## 8. 时钟与复位

| 时钟 | 频率 | 来源 | 用途 |
|---|---|---|---|
| `free_clk` | 25MHz | 外部晶振 | 全局参考 |
| `clk_50m` | 50MHz | PLL ×2 | SCCB/上电延时/彩条 |
| `core_clk` | 131.25MHz | DDR3 GPLL（25×84/16） | AXI 写/读 |
| DDR bit clock | 1050Mbps | PHY | DDR3 |
| `pclk` / `pclk_div2` | 250 / 125MHz | PCIe PHY | 链路 / DMA 主时钟 |
| `ref_clk` | 100MHz | PCIe | 控制/APB |
| `rgmii_rxc` | 125MHz | PHY | 以太网 RX |
| `cmos*_pclk` | 84MHz | OV5640 | 8bit 像素 |
| `cmos*_pclk_16bit` | ≈42MHz | IOCLKDIV ÷2 | 16bit 像素 |

复位：`board_rst_n`（PLL lock + 1ms）、`eth_rstn`（RGMI 参考时钟 lock）、`ddr_init_done`（DDR3 初始化）、`core_rst_n`/`perst_n`（PCIe）、`rfifo_rst`/`w_rst`/`rst_frame`（帧边界软复位）。

---

## 9. 约束、资源与时序（V3 实测）

- 约束：`project/project.fdc`（1015 行）；DDR3 SSTL15/DQS 差分/60Ω DCI；HSSTLP 与 DDRPHY 位置锁定不可改。
- 时钟约束：free 40ns、pclk 4ns、pclk_div2 8ns、ref 10ns、rgmii 8ns（相移）、cmos 11.9ns；各域 async group。
- 资源（PG2L100H）：LUT 8441/66600（13%）、FF 9114（7%）、DRM 38.5/155（25%）、IO 82/285（29%）、HSSTLP 0.5/1、PCIE 1/1、GPLL 4/6。
- 时序（V3）：**All Constraints Met**；WNS：pclk +0.825、pclk_div2 +1.528、ddr +3.109、eth_rgmii +3.325、ref +6.047。
- 比特流：`project/generate_bitstream/image_pcie_capture.sbit`（2.82MB，压缩 + 40MHz 配置时钟）。

> V1（Camera100K）时序未收敛：`cmos2_pclk_16bit` 推断时钟未约束，跨到 `ddrphy_sysclk` WNS **-8.239ns**（`multiseed_summary.csv` Convergence=Fail）。修复方式：在 fdc 中对 `cmos*_pclk*` 做通配异步组（7 路主工程已采用）。

---

## 10. 构建流程

```
set_arch -family Logos2 -device PG2L100H -speedgrade -6 -package FBG484
add_design ...（source + ipcore）
compile -system_verilog -top_module image_pcie_capture
add_constraint project/project.fdc
synthesize -ads -selected_syn_tool_opt 2
dev_map → pnr → report_timing → gen_bit_stream
```

- 自动化脚本：`project/build_full.tcl`（V3）。
- 工具：Pango Design Suite 2022.2-SP6.1。
- 注意：部分 IP 的 `.idf` 仍标 `PG2L50H-6FBG484`，编译会告警 device 不一致但可复用（V3 `compile/run.log`）。

---

## 11. 与 RK3568 的接口（应用视角）

```
open(/dev/pango_pci_driver)
  ioctl(MAP, 640DW)                        // 分配 2560B coherent 缓冲
  loop 每帧:
    ioctl(SET_WIN, {base, chunks})         // 窗口模式
    for chunk in 0..chunks-1:
      ioctl(DMA_WRITE, 640DW)              // FPGA 推 2560B
      spin ~12µs
      ioctl(READ_FROM_KERNEL, 640DW)       // 拷贝到用户缓冲
```

- 驱动只映射 BAR1；BAR2 由 FPGA 内部 DMA 使用。
- 整帧 2340 块 / 5,990,400B；M1/M2 720 块；M3 360 块。
- RGB565 → BGR 在 `PcieSource::read()` 完成。

---

## 12. 关键设计点与踩坑

1. **统一「相机式」接口**：OV5640/以太网/彩条/融合都归一为 `pclk/vs/de/data[15:0]`，写通道不关心源类型——这是能从 4 路相机平滑切到以太网单源的根本原因。
2. **象限偏移 + 行步长**：4 路各写各的矩形，无需行缓冲/整帧重排。
3. **每路独立时钟域**：各自 `pclk16` → 异步 FIFO → `core_clk`。
4. **写仲裁**：轮询、授权保持到 `bus_req` 拉低；`CH_EN/ch_present` 让未接入通道不参与帧完成。
5. **4 帧乒乓 + 写跳读帧**：`wr_frame+1==rd_frame` 时 +2。
6. **帧基址在 vsync 上升沿锁存**（修撕裂）。
7. **换帧必须等 R_FIFO 预取完成且主机取空**，否则上半帧新帧/下半帧旧帧。
8. **窗口寄存器 0x190/0x1A0 与 DMA 校验寄存器复用**：V3 只读、V4 旁路写；不要按 CFG 0x9000 去访问。
9. **`AUX*_EN` 参数必须显式 1bit**：无位宽 parameter 会被扩成 32bit，拼接后高位掩码被截断。
10. **以太网跨包重同步**：每包识别 `5A 5A`，帧号变化才判新帧，避免丢包后整帧错位。
11. **4KB 边界**：MPS=128B + 2560B 传输 + 页对齐 + 硬件检查四层保护。
12. **文档/代码不一致**：顶层注释 2560×1440、M3 900 块、readRear 0x546000 等均与实现不符，以代码为准。

---

## 13. 文件索引

| 内容 | 路径（相对 `ADAS_Full_Package_20261027/02_FPGA_Project`） |
|---|---|
| 顶层（V3） | `eth_pcie_src/source/image_pcie_capture.v` |
| 相机初始化 | `source/power_on_delay.v`、`reg_config.v`、`i2c_com.v`、`cmos_8_16bit.v` |
| 多路写 | `source/multicam/cam_wr_chan.v`、`cam4_quad_wr.v`、`ddr_frame_rd.v`、`cam_row_align.v`、`cam_decimate.v` |
| 融合 | `source/fusion/stitch_top.v`、`stitch_cal.v`、`stitch_engine.v`、`st_pack_burst.v`、`axi_rd_arb.v` |
| 以太网 | `source/eth/`（rgmii_interface、eth_udp_test、udp/ip/mac/arp、eth_frame_rx、eth_frame_gen） |
| PCIe | `source/pcie/ips2l_pcie_dma.v`、`project/ipcore/pcie_test/` |
| 约束/构建 | `project/project.fdc`、`project/build_full.tcl`、`project/project.pds` |
| 单目工程 | `Camera100K_mycamera/`（source/project/sim/doc + `OV5640_reference`） |
| 7 路主工程 | `fpga_ziguan/Power inspection Dji/Camera_ddr_dma_pcie_rk3568/` |
| 手册 | `02_FPGA_Project/docs/`（FPGA/PCIe/硬件手册） |
