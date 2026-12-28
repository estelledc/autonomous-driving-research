# 086 车端推理与模型量化——带宽账本、INT8/FP8 映射与激活离群值

论文里汇报“模型在桌面 A100 上推理耗时仅 $20\text{ ms}$”，装上实车域控制器后却发现整条感知链路耗时突破 $65\text{ ms}$，且做完训练后 INT8 量化后，$80\text{ m}$ 外原本能检出的行人锥桶成片消失。问题出在两本平时在离线训练代码里看不见的硬账上：**第一，多路高分辨率相机从图像信号处理器（ISP）到计算单元的数据搬运带宽与前后处理开销，远不是纯 GPU 矩阵乘耗时能概括的；第二，Transformer 激活张量里的极端离群值（Outliers）会把 8 比特均匀量化标尺撑爆，要么淹没微弱小目标特征，要么截断关键大幅值信号。**

---

## 一、车端多相机带宽账本与阿姆达尔（Amdahl）流水线瓶颈

### 1. 11 路高分辨率相机的 ISP / DMA / PCIe 内存流量手算

以当前主流城市辅助驾驶与 L4 车型的 11 路环视+远距相机配置为例：$7$ 路 $800$ 万像素（$3840 \times 2160$）长焦/广角相机 + $4$ 路 $300$ 万像素（$1920 \times 1280$）鱼眼/环视相机，采集帧率 $f = 30\text{ Hz}$。

先算单个采样周期的全车总像素量 $N_{\text{px}}$：

$$N_{\text{px}} = 7 \times (3840 \times 2160) + 4 \times (1920 \times 1280) = 58{,}060{,}800 + 9{,}830{,}400 = 67.8912 \times 10^6\text{ px/frame}$$

沿着车端硬件链路逐级核算内存与总线流量（按十进制 $\text{GB/s} = 10^9\text{ B/s}$ 计）：

| 数据所处硬件阶段 | 像素格式与每像素字节 | 单帧体积 | $30\text{ Hz}$ 持续流量 | 硬件链路与工程隐患 |
|---|---|---:|---:|---|
| GMSL2/3 解串进入 SoC CSI-2 / ISP | `RAW12`（$1.5\text{ B/px}$） | $101.84\text{ MB}$ | **$3.06\text{ GB/s}$** | 传感器硬实时流，不可反压暂停 |
| ISP 去马赛克/色调映射后 DMA 写内存 | `NV12 / YUV420`（$1.5\text{ B/px}$） | $101.84\text{ MB}$ | **$3.06\text{ GB/s}$** | 首次写入主存（DRAM）环形缓冲区 |
| **朴素未融合路线**：CPU/GPU 解包全尺寸 `RGB888` 并转 `FP32` 归一化 | `RGB888`（$3\text{ B}$）$\to$ `FP32`（$12\text{ B/px}$） | $814.69\text{ MB}$ | **$24.44\text{ GB/s}$（仅写）** | 读+写双向瞬间吞掉 $>30\text{ GB/s}$ DRAM 带宽；若跨 PCIe Gen4 $\times 8$（理论上限 $\approx 15.75\text{ GB/s}$）传独立显卡，**总线直接堵死** |
| **零拷贝硬件融合路线**：VIC/CUDA 核函数直接读 `NV12` 下采样至 $960 \times 540$ 并输出归一化 `FP16`/`INT8` | `FP16`（$6\text{ B/px}$）或 `INT8`（$3\text{ B/px}$），总像素降至 $5.70\times 10^6$ | $34.21\text{ MB}$（FP16）<br/>$17.11\text{ MB}$（INT8） | **$1.03\text{ GB/s}$（FP16）**<br/>**$0.51\text{ GB/s}$（INT8）** | 相比全尺寸 `FP32` 展开，内存写入带宽削减 **$23\sim 47$ 倍** |

这张表解释了两个核心车端工程事实：
1. **权重体积不等于运行显存**：一个 $1$ 亿（$10^8$）参数的模型，权重由 `FP32`（$400\text{ MB}$）压成 `INT8`（$100\text{ MB}$）看似很小；但推理期多尺度图像特征图、BEV 时序历史缓存、注意力中间激活与 TensorRT 动态形状工作空间（Optimization Profile 的 `max` 尺寸预留 [3]）往往占据数 GB 显存，且共享内存 SoC（如车载 LPDDR5 峰值理论带宽约 $204.8\text{ GB/s}$，实际由 CPU、ISP、GPU、DLA 与显示控制器共同争抢）真正的瓶颈常在**访存带宽**而非峰值算力（TOPS）。
2. **局部算子加速受限于非 GPU 串行开销**：NVIDIA TensorRT 基准测试文档明确区分纯粹的 `GPU Compute Time`、含主机设备拷贝的 `Host Latency`（默认关闭数据传输计时，需显式开启）以及包含应用前后处理的端到端耗时 [1]。在一段串行耗时 $40\text{ ms}$ 的链路中（预处理 $8\text{ ms}$ + 输入拷贝 $4\text{ ms}$ + GPU 推理 $20\text{ ms}$ + 输出回传与后处理解码 $8\text{ ms}$），就算靠量化把 GPU 推理砍半到 $10\text{ ms}$，总耗时也只降到 $30\text{ ms}$（加速比 $40/30 \approx 1.33\times$）；哪怕 GPU 耗时降为 $0$，剩余开销仍锁死在 $20\text{ ms}$。
3. **空间多相机批处理 vs 时间攒批**：同一时刻 $t_0$ 采集的 $6\sim 11$ 路图像拼成 `batch = N_cam` 送入骨干网是零额外等待的空间并行；而为了刷高吞吐量（FPS）攒够连续 $4$ 个时刻（每帧间隔 $50\text{ ms}$）才推理一次，会让第 $1$ 帧白白干等 $3 \times 50 = 150\text{ ms}$ 才开始计算，在实时控制中严禁使用。

---

## 二、INT8 / FP8 量化映射公式与整数累加链路

要让车载芯片的整数张量核（INT8 Tensor Core / NPU MAC）真正跑起来，必须同时把权重 $W$ 和激活 $X$ 映射到低比特（即 `W8A8`；仅量化权重的 `W8A16` 只能省显存带宽，计算时仍需反量化回浮点）。

### 1. 仿射均匀量化与零点精确对齐

遵循工业界标准整数量化方案（Jacob et al., CVPR 2018, §2.1–2.4 [2]），实数张量元素 $x \in \mathbb{R}$ 与 $B$ 比特整数 $q \in [q_{\min}, q_{\max}] \cap \mathbb{Z}$ 之间的正向量化映射与反向反量化重建写为：

$$q = \text{clip}\!\left(\text{round}\!\left(\frac{x}{s}\right) + z,\; q_{\min},\; q_{\max}\right), \qquad \hat{x} = s\,(q - z)$$

式中各项物理含义与硬件约束为：
- **$[q_{\min}, q_{\max}]$**：整数表示上下界。有符号 `INT8` 为 $[-128, 127]$（权重量化常对称取 $[-127, 127]$、令 $z=0$ 以简化交叉项 [2]）；无符号 `UINT8` 为 $[0, 255]$（常用于 ReLU 等非负偏置激活）。
- **量化步长（Scale）$s \in \mathbb{R}_{>0}$**：相邻两个整数刻度对应的实数间隔。若校准得到的实数动态范围为 $[x_{\min}, x_{\max}]$，非对称量化取 $s = \frac{x_{\max} - x_{\min}}{q_{\max} - q_{\min}}$，对称量化取 $s = \frac{\max(|x|)}{127}$。
- **零点（Zero-Point）$z \in \mathbb{Z}$**：实数 $x = 0$ 精确映射到的整数编码（$z = \text{clip}(\text{round}(-x_{\min}/s) + q_{\min}, q_{\min}, q_{\max})$）。强制要求实数 $0$ 无误差对应整数 $z$，是因为卷积边界零填充（Zero-Padding）和稀疏掩码在硬件中直接填整数 $z$，若 $0$ 有舍入偏差，整圈图像边缘都会产生伪响应 [2]。
- **32 位整数累加与定点重缩放**：两个 8 位整数相乘累加极易溢出 8 位甚至 16 位，因此硬件内积核采用 `int32` 累加器，偏置项以步长 $s_{\text{bias}} = s_w s_x$、零点 $z_{\text{bias}} = 0$ 量化为 `int32` 直接相加，最后通过离线预计算的定点乘数 $M = \frac{s_w s_x}{s_y} = 2^{-n} M_0$（$M_0 \in [0.5, 1)$ 用 32 位定点数表示，$2^{-n}$ 用带舍入右移位指令实现）压回下一层的 `INT8` 输出激活，全程不出现任何浮点除法 [2]。

---

## 三、激活离群值截断误差算例：分辨率坍缩 vs 幅值削顶

卷积网络的激活分布相对平缓，而自动驾驶普遍采用的 BEV Transformer 与视觉语言动作模型（VLA）在参数规模增大后，特定特征通道会稳定涌现出幅值比常规通道大 $30\sim 100$ 倍的**系统性激活离群值（Activation Outliers）**（Xiao et al., *SmoothQuant*, ICML 2023, §3 [4]）。若对整个激活张量共用一个标尺 $s$（Per-Tensor 对称 INT8 量化，$z=0,\; q \in [-127, 127]$），就会陷入两难死局。

### 1. 手算算例：同一张量上的两种灾难

设某层 Transformer 线性投影输入激活 $X$ 中，$99.5\%$ 的常规通道数值落在 $[-1.27, +1.27]$ 之间——其中 $80\text{ m}$ 外远距小行人与背景路牌的特征响应分别为 $x_1 = 0.18$ 与 $x_2 = 0.06$（差值 $0.12$ 决定能否检出）；与此同时，第 $42$ 号全局上下文通道出现了一个正常功能所需的离群激活 $x_{\text{out}} = 50.80$。

**策略 A：按最大值无截断定标（Max-Abs Calibration）**
- 为保住离群值不溢出，取步长 $s_A = \frac{50.80}{127} = 0.40$。
- 离群值完美保留：$q_{\text{out}} = \text{round}(50.80 / 0.40) = 127 \implies \hat{x}_{\text{out}} = 50.80$（截断误差为 $0$）。
- **常规通道分辨率彻底坍缩**：整个 $[-1.27, +1.27]$ 区间只能挤在 $\text{round}(\pm 1.27 / 0.40) \in \{-3, -2, -1, 0, 1, 2, 3\}$ **区区 $7$ 个整数刻度里**（$8\text{ bit}$ 退化成不足 $3\text{ bit}$！）。代入小目标特征：

    $$q_1 = \text{round}\!\left(\frac{0.18}{0.40}\right) = \text{round}(0.45) = 0 \implies \hat{x}_1 = 0.00$$

    $$q_2 = \text{round}\!\left(\frac{0.06}{0.40}\right) = \text{round}(0.15) = 0 \implies \hat{x}_2 = 0.00$$

    行人响应与背景响应双双被抹零，远距小目标成片漏检！

**策略 B：按分位数紧缩截断定标（Percentile / KL Clipping）**
- 为保护常规通道精度，校准器按 $99.5\%$ 分位数将截断阈值定在 $\alpha = 2.54$，步长缩小 $20$ 倍至 $s_B = \frac{2.54}{127} = 0.02$。
- 常规通道精细还原：$q_1 = \text{round}(0.18 / 0.02) = 9 \implies \hat{x}_1 = 0.18$；$q_2 = \text{round}(0.06 / 0.02) = 3 \implies \hat{x}_2 = 0.06$，微弱差异毫发无损。
- **离群值惨遭削顶截断**：

    $$q_{\text{out}} = \text{clip}\!\left(\text{round}\!\left(\frac{50.80}{0.02}\right),\; -127,\; 127\right) = \text{clip}(2540,\; -127,\; 127) = 127 \implies \hat{x}_{\text{out}} = 127 \times 0.02 = 2.54$$

    单点截断绝对误差高达 $|\hat{x}_{\text{out}} - x_{\text{out}}| = |2.54 - 50.80| = \mathbf{48.26}$（丢失了 $95\%$ 的信号幅值！），直接导致下游自注意力权重分布错乱或轨迹头输出大幅横摆。

### 2. 三种工程破局机制：通道迁移、QAT 与 FP8 / 微缩放浮点

为什么不能直接给激活张量的每个输入通道 $j$ 单独配一个步长 $s_{x,j}$？因为矩阵乘法 $Y = X W$（$X \in \mathbb{R}^{T \times C_{\text{in}}},\; W \in \mathbb{R}^{C_{\text{in}} \times C_{\text{out}}}$）是在内部归约维度 $C_{\text{in}}$ 上求和 $\sum_{j=1}^{C_{\text{in}}} X_{t,j} W_{j,k}$——如果不同 $j$ 的缩放因子不同，硬件 `int32` 累加器在求和中途没法把不同标尺的乘积直接相加（只能在外维度做 Per-Token $T$ 与 Per-Output-Channel $C_{\text{out}}$ 缩放 [4]）。工业界用三条路线解开这个死结：

1. **SmoothQuant 离线等价缩放迁移**（Xiao et al., ICML 2023 [4]）：在离线导出阶段，对输入通道乘对角缩放向量 $\mathbf{s} \in \mathbb{R}^{C_{\text{in}}}$ 的逆，同时把 $\mathbf{s}$ 乘进权重矩阵（或融合进前一层 LayerNorm 参数）：

    $$Y = \big(X \operatorname{diag}(\mathbf{s})^{-1}\big)\cdot \big(\operatorname{diag}(\mathbf{s}) W\big) = \hat{X}\hat{W}, \qquad s_j = \frac{\max(|X_{:,j}|)^\alpha}{\max(|W_{j,:}|)^{1-\alpha}}\;\; (\alpha \approx 0.5)$$

    以前例第 $42$ 通道为例：设该通道权重最大幅值为 $0.50$，取缩放因子 $s_{42} = \sqrt{50.80 / 0.50} \approx 10.08$，则平滑后激活峰值降为 $50.80 / 10.08 \approx 5.04$，对应权重峰值升为 $0.50 \times 10.08 = 5.04$——两边的动态范围同时落进 `INT8` 舒适区，运行时零额外算子开销。
2. **量化感知训练（QAT）**：在前向传播算图中插入伪量化节点（Fake-Quantization，前向模拟 `round + clip` 阶梯误差，反向用直通估计器 STE 传梯度 [2]），迫使网络在训练期主动压抑极端激活或补偿舍入偏移；常见于对几何精度极度敏感的三维框回归头与轨迹输出头（或对最后一层检测/规划头直接保留 `FP16` 混合精度）。
3. **FP8 与微缩放块浮点（MXFP8）**：新一代车载与云端芯片原生支持 8 位浮点格式（`E4M3` 含 4 位指数 + 3 位尾数，最大正常数 $\pm 448$；`E5M2` 含 5 位指数 + 2 位尾数，动态范围达 $\pm 57344$），利用对数刻度在小数值附近给密刻度、在大数值附近给宽步长；OCP 微缩放标准（Microscaling, Rouhani et al. 2023 [5]）进一步沿着矩阵乘归约维每 $k=32$ 个元素共享一个 8 位纯指数标尺 `E8M0`，从硬件底层隔离局部离群值的波及范围。

---

## 四、失效边界与车端部署验收清单

模型成功编译出 `.engine` / `.bin` 文件只是部署的起点，实车验收必须锁死以下四处失效边界：

- **预处理字节级对齐（Preprocessing Parity）**：离线 PyTorch 用 `PIL/OpenCV` 双线性插值 + `RGB` 顺序训练，车端 ISP 硬核函数用不同的半像素中心对齐约定（`align_corners`）或误传 `BGR` 顺序，程序绝不会报错崩溃，只会表现为车道线整体偏移半米或红绿灯颜色颠倒。上线前必须对同一组原始帧做离线与车端张量逐层余弦相似度与最大绝对误差（Max-Abs Diff）门禁比对。
- **动态尺寸与候选截断**：车端为保证确定性内存与最坏时延，常把最大目标查询数或点云体素数设死上限（如最多保留前 $256$ 个高分体素/目标）。在晚高峰密集路口，第 $257$ 个被硬截断丢弃的候选可能恰恰是近处突然探头的骑行者，截断规则必须绑定距离优先级而非仅按分类置信度截断。
- **舱内热降频（Thermal Throttling）**：夏季暴晒工况下域控制器环境温度飙升，一旦结温触发芯片降频，原本 $25\text{ ms}$ 的推理耗时会被拉长到 $55\text{ ms}$ 并引发下游队列雪崩（见 [087](087-realtime-latency.md)）。车端延迟基准必须在满负载多任务并发（感知 + 定位 + 规划 + 录制同时跑）且稳态热平衡条件下测量 `p99` 与最坏尾部耗时，绝不能拿冷机单跑一个孤立网络的均值充数。

---

## 参考来源

- **[1]** NVIDIA Corporation. *TensorRT Developer Guide — Performance Benchmarking*. https://docs.nvidia.com/deeplearning/tensorrt/latest/performance/benchmarking.html （核对 `GPU Compute Time`、`Host Latency`、传输计时开关与温度/功耗稳态测量规范。）
- **[2]** Benoit Jacob et al. *Quantization and Training of Neural Networks for Efficient Integer-Arithmetic-Only Inference*, CVPR 2018 (arXiv:1712.05877v1), §2.1–2.4 Eq. (1)–(11) & §3. （核对仿射量化公式、零点精确表征零填充要求、`int32` 偏置累加及定点位移重缩放机制。）
- **[3]** NVIDIA Corporation. *TensorRT Developer Guide — Working with Dynamic Shapes (Optimization Profiles)*. https://docs.nvidia.com/deeplearning/tensorrt/latest/inference-library/dynamic-shapes-basics.html （核对动态输入 `min/opt/max` 尺寸配置对工作显存与可用核函数策略的约束。）
- **[4]** Guangxuan Xiao, Ji Lin et al. *SmoothQuant: Accurate and Efficient Post-Training Quantization for Large Language Models*, ICML 2023 (arXiv:2211.10438), §2–§4, Fig. 2–3. （核对激活离群值导致的有效量化位数坍缩、矩阵乘内外维缩放硬件限制及通道等价平滑变换公式。）
- **[5]** Bita Darvish Rouhani et al. *Microscaling Data Formats for Deep Learning*, arXiv:2310.10537, 2023, §2–§3, Table 1. （核对 `FP8 (E4M3/E5M2)` 与 $k=32$ 块共享 `E8M0` 指数标尺的转换规则。）

关联阅读：[016 时间同步](016-time-sync.md) · [064 模块化与端到端](064-modular-end-to-end.md) · [087 实时链路](087-realtime-latency.md) · [术语速查](../glossary.md) · [返回百篇总目录](../catalog.md)
