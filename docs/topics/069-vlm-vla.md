# 自动驾驶 069：驾驶 VLM 与 VLA——离散动作词元、连续扩散/流匹配头与车端百毫秒时延矛盾

当路口出现“交警挥手示意借逆行车道绕过抛锚洒水车”这类长尾场景时，传统封闭类别的 3D 检测框很难表达“交警手势压过双黄线禁令”的开放语义。这推动了预训练**视觉语言模型（VLM）**与**视觉语言动作模型（VLA）**进入自动驾驶。

但“看视频答对一句‘应该减速借道’”和“每 $100\text{ ms}$ 向线控底盘交付一条物理可行、不撞车的连续轨迹”之间隔着两道硬鸿沟：

1. **输出动作空间冲突**：语言模型天生运行在**离散词元（Discrete Tokens）**自回归空间，而车辆运动规划要求平滑、多模态的**连续几何/运动学轨迹**；
2. **车端百毫秒时延矛盾**：几十亿参数大模型自回归吐出几十个思维链（CoT）词元动辄耗时 $500\text{–}1500\text{ ms}$，车速 $54\text{ km/h}$（$15\text{ m/s}$）下模型还没把理由说完，真车已经盲开了十几米。

---

## 1. 三层接入架构：从离线视频问答、快慢双系统到端到端 VLA

阅读任何冠名“驾驶大模型”的工作，第一步不是看参数量，而是查清**模型输出到底交给谁消费**：

```mermaid
flowchart TD
  Cam["同步环视图像 + 自车状态 + 导航指令"] --> Enc["视觉编码器 (ViT) + 语言/多模态主干"]
  Enc -->|"接口 A：纯文本问答"| QA["场景描述与高层建议<br/>(LingoQA / DriveLM VQA)<br/>仅由人类或裁判模型阅读"]
  Enc -->|"接口 B：低频高层元动作 / 稀疏锚点 (1–3 Hz)"| SlowFast["快慢双系统协同 (DriveVLM-Dual / Senna)<br/>高频传统或端到端规划器 (10–20 Hz) 精修轨迹"]
  Enc -->|"接口 C：隐状态 F_h 或 KV Cache"| Head["单系统 VLA 动作头<br/>(离散坐标词元 vs 连续扩散 / 流匹配头)"]
  Head --> Traj["自车系未来轨迹 τ_{1:T} 或 (a_k, κ_k)"]
  Traj --> Ctrl["LQR / MPC 跟踪控制与底盘执行反馈"]
  Ctrl -->|"闭环改变下一帧状态"| Cam
```

### 为什么一句文本“减速停车”离控制契约还差很远？

在 LingoQA（Wayve）或 DriveLM（OpenDriveLab, `arXiv:2312.14150v3`）的视频问答评测中，模型针对问题输出自然语言回答，由 BLEU/CIDEr 或大模型裁判（如 Lingo-Judge）打分。哪怕把感知、预测、规划问答串成有向逻辑图（Graph VQA），一句文本回答“减速停车”依然缺失全部控制定量参数：

- **制动减速度与停车距离差异**：设当前车速 $v_0 = 10\text{ m/s}$（$36\text{ km/h}$），忽略坡度。若按舒适减速度 $a = -2.0\text{ m/s}^2$ 制动，停车耗时 $5.0\text{ s}$、前进距离 $\frac{10^2}{2 \times 2} = \mathbf{25.0\text{ m}}$；若按紧急减速度 $a = -4.0\text{ m/s}^2$ 制动，耗时 $2.5\text{ s}$、前进距离仅为 $\mathbf{12.5\text{ m}}$。斑马线在前方 $18\text{ m}$ 时，两句同样拿满分的“减速停车”对应着“稳稳停在线前”与“直接冲过斑马线撞人”的天壤之别；
- **哪怕输出数值数组，也必须钉死时空参考系契约**：路点 `(10.0, 0.2)` 的原点在后轴中心还是几何中心？$X$ 轴朝车头还是朝正东？对应未来第几秒？对应的是曝光时刻 $t_{\text{exp}}$ 还是推理完成时刻 $t_{\text{exp}} + 0.3\text{ s}$？漏掉任意一项，下游跟踪控制器都会产生系统性几何偏差。

---

## 2. 核心接口对决：离散动作词元 vs 连续扩散 / 流匹配轨迹头

在单系统驾驶 VLA 中，如何从语言模型长出连续轨迹，形成了两条截然不同的技术路线：

| 对比维度 | 路线一：离散动作词元自回归（Discrete Action Tokens） | 路线二：连续扩散 / 流匹配动作头（Continuous Diffusion / Flow Matching） |
|---|---|---|
| **代表工作** | DriveGPT4、早期文本坐标/分箱词表 VLA（如 RT-2 式坐标分箱） | **ReCogDrive**（DiT 扩散头）、**Alpamayo-R1**（Flow Matching 动作专家）、**DiffusionDrive**（锚点截断扩散） |
| **编码与解码机制** | 将未来 $T$ 步坐标 $(x_t, y_t)$ 格式化为数字字符串 `"+1.24, -0.08..."` 或均匀量化为 $K$ 个专属动作词元（如 $256/1024$ 桶），由 LLM **逐词串行自回归** $p(w_1 \dots w_M \mid O)$ | VLM 仅前向提取隐状态 $F_h \in \mathbb{R}^{L \times D}$（或 KV Cache），交由轻量（数千万至数亿参数）扩散 Transformer / 流匹配网络对整条轨迹张量 $\mathbf{x} \in \mathbb{R}^{T \times 2}$ **并行迭代去噪 $2\text{–}5$ 步** |
| **损失函数几何性质** | 词表交叉熵（Cross-Entropy）把第 `100` 桶猜成相邻第 `101` 桶与猜成反向第 `250` 桶施加完全相同的分类惩罚，丢失欧氏度量连续性；文本输出还存在格式解析崩溃风险 | 在连续欧氏或运动学 $(a_k, \kappa_k)$ 空间直接回归速度场/噪声，天然保持度量连续性且能表达左右绕障多峰分布，格式错误率严格为 $0\%$ |
| **推理延迟瓶颈** | 未来 $8$ 个路点用文本表示约需 $40\text{–}60$ 个词元，**每吐 1 个词都要把数十亿参数大模型权重完整搬运一遍** | 大模型只跑 1 次视觉+指令预填充（Prefill），后续 $2\text{–}5$ 步去噪仅在轻量动作专家上运行，延迟降低近一个数量级 |

### 一手同主干实测对照：ReCogDrive Table 4

ReCogDrive（Li et al., ICLR 2026, [arXiv:2506.08052v2](https://arxiv.org/pdf/2506.08052v2), 物理第 9 页 Table 4）在**完全相同的 `InternVL3-8B` 视觉语言主干与 NAVSIM 评测集**上，固定前端不变、专门消融了不同轨迹生成头的精度与单帧耗时：

- **纯文本自回归吐轨迹（Autoregressive Text）**：单帧耗时高达 **$583.9\text{ ms}$**，存在 $0.01\%$ 的文本格式解析失败率，NAVSIM 闭环代理分 PDMS 为 $84.1$；
- **VLM 隐状态直连简单 MLP 回归（VLM + MLP）**：速度降到 **$75.1\text{ ms}$**，但单峰回归在复杂路口严重均值坍缩，PDMS 暴跌至 **$75.5$**；
- **VLM 隐状态条件化连续扩散规划器（DiT Diffusion Head，5 步去噪）**：单帧耗时仅 **$75.0\text{ ms}$**（比文本自回归**提速 $7.79$ 倍**），格式解析错误率 **$0.00\%$**，PDMS 反升至 **$86.5$**（叠加强化学习 DiffGRPO 后达 $90.8$）。

同理，纯端到端规划侧的 **DiffusionDrive（Liao et al., CVPR 2025）** 进一步用训练集 K-Means 聚类出的 $20$ 个多模态轨迹锚点构造截断高斯先验（Truncated Diffusion），把传统 DDPM 从纯噪声开始的几十步去噪压缩到 **仅需 $2$ 步去噪**，兼顾多峰多样性与实时吞吐。

---

## 3. 车端百毫秒级时延账本：显式 CoT 自回归为什么卡脖子？

城市自动驾驶控制环通常要求感知到规划总周期控制在 **$100\text{ ms}$（$10\text{ Hz}$）** 量级以内。把一次 VLA 端到端链路延迟拆成五项相加，就能算清车端部署的真实物理账本：

$$
T_{\text{e2e}} = T_{\text{cam+ISP}} + T_{\text{ViT+prefill}} + N_{\text{CoT}} \cdot t_{\text{decode}} + N_{\text{denoise}} \cdot t_{\text{action}} + T_{\text{ctrl+act}}
$$

### 内存带宽卡死的自回归解码手算算例

为什么显式生成一段 $N_{\text{CoT}} = 80$ 词元的思维链（例如先描述周围三辆车、再分析交通灯、最后写决策理由）在车端芯片上不可承受？

1. **逐词解码是典型的访存带宽受限（Memory-bandwidth Bound）算子**：Batch size $= 1$ 在线驾车时，每自回归生成 $1$ 个新词元，处理器都必须把整个 LLM 的权重从片外显存（DRAM）完整读进计算单元一次。
2. **代入车端芯片物理参数核算**：设部署一个 $7\text{B}$ 参数的 VLM，即便全部压缩为 `INT4` 权重量化（每参数 $0.5\text{ Byte}$，模型权重体积约 $3.5\text{ GB}$）。主流旗舰车规级智驾 SoC（如单颗 NVIDIA Drive Orin，峰值算力 $254\text{ TOPS}$，片外 LPDDR5 理论带宽 $204.8\text{ GB/s}$，按 $70\%$ 实际有效带宽利用率计约为 $143\text{ GB/s}$）仅搬运一次权重就需要：

    $$
    t_{\text{decode}} \ge \frac{3.5\text{ GB}}{143\text{ GB/s}} \approx \mathbf{24.5\text{ ms / token}}
    $$

    哪怕升级到下一代 $500\text{ GB/s}$ 级高带宽车载芯片（有效带宽 $\sim 350\text{ GB/s}$），每吐一个词仍需约 **$10\text{ ms / token}$**。
3. **总延迟与盲开距离后果**：
    - 若强制模型先显式吐出 $N_{\text{CoT}} = 80$ 个推理词元，仅文字生成一项就会吃掉 $80 \times 10\text{ ms} = \mathbf{800\text{ ms}}$（在 Orin 级带宽上则接近 **$2.0\text{ s}$**），加上多相机曝光传输（$\sim 25\text{ ms}$）、ViT 编码与视觉词元 Prefill（$\sim 45\text{ ms}$）、5 步动作专家去噪（$\sim 10\text{ ms}$）与底盘制动建压（$\sim 150\text{ ms}$），总反应时间突破 **$1.0\text{ s}$**；
    - 在城市主干道 $54\text{ km/h}$（$15\text{ m/s}$）车速下，$1.0\text{ s}$ 结果陈旧度（Data Age）意味着**车辆在按一秒前的过期路况盲开 $15.0\text{ m}$**——鬼探头横穿早就撞上了。即便在数据中心级大卡上，Alpamayo-R1（Table 14）也是靠蒸馏轻量化主干并把推理严格卡死在 **$40$ 个词元 + $5$ 步流匹配**，才刚刚压进约 **$99\text{ ms}$**。

### 当前工程化解“推理深度 vs 百毫秒时延”矛盾的四条出路

1. **训练期学推理、推理期关掉显式吐字（Direct / Optional CoT）**：训练时用海量问答与思维链监督把因果知识压进 VLM 视觉—语言表征，实车常规帧直接跳过文字自回归，一次 Prefill 后立刻把隐状态 $F_h$ 喂给连续扩散头（如 ReCogDrive Table 10 与 [FIVE-VLA](../papers/five-vla.md) 的高效直驾模式）；
2. **隐式连续思维链（Latent CoT 并行 Prefill）**：用少量固定个数的连续隐词元（Latent Reasoning Tokens）替代长文本词序列，训练期挂接语言解码器与视觉世界模型解码器做辅助监督，部署期砍掉辅助解码器一次性并行前向（如 [OneVL](../papers/xiaomi-vla.md)）；
3. **快慢双系统异步解耦（System 1 + System 2）**：如 DriveVLM-Dual（Tian et al., `arXiv:2402.12289`），让端到端/传统感知规划快系统以 $10\text{–}20\text{ Hz}$ 独立保底实时避障与车道跟踪，大模型慢系统以 $1\text{–}2\text{ Hz}$ 异步运行在独立预算上，仅输出施工改道、待转区博弈等中长期高层导航引导锚点；
4. **专家混合解耦（MoT）+ 模型蒸馏剪枝**：如 [UniDriveVLA](../papers/xiaomi-vla.md) 将理解、三维稀疏感知与动作规划拆成参数解耦的三个轻量专家协同注意力，避免为实时空间几何计算去跑百亿级通用语言层。

---

## 4. 验收边界：别把问答榜单高分当成上路许可

评估任何驾驶 VLM/VLA 必须逐层核对五道独立证据，绝不允许跨层冒充：

1. **视觉问答分（VQA Score）** 只证明静态图文对齐与语言组织，不证明轨迹几何无碰撞；
2. **言行一致性（Consistency）** 只证明文字与轨迹指向同一侧，不证明右侧借道区没有盲区电动自行车；
3. **开环轨迹误差（ADE / L2）** 低可能只是复用了自车历史速度外推捷径；
4. **闭环仿真得分（PDMS / Bench2Drive DS）** 证明在指定渲染与交通模型下有效，但尚未覆盖车规芯片量化精度损失与真实传感器端到端排队时延（详见 [086 车端推理](086-onboard-inference.md) 与 [087 实时链路](087-realtime-latency.md)）；
5. **实车部署边界** 仍须外挂独立于大模型的确定性安全包络监控与最小风险降级链路（见 [088 故障降级](088-degradation.md)）。

---

## 参考文献与核验锚点

- **连续扩散动作头 vs 离散文本头实测**：Yongkang Li et al., *ReCogDrive: A Reinforced Cognitive Framework for End-to-End Autonomous Driving*, ICLR 2026, [arXiv:2506.08052v2](https://arxiv.org/pdf/2506.08052v2)（§4.2 隐状态条件 DiT、Table 4 文本自回归 $583.9\text{ ms}$ vs 扩散头 $75.0\text{ ms}$ 同主干消融、Table 10 可选 CoT）；Bencheng Liao et al., *DiffusionDrive: Truncated Diffusion Model for End-to-End Autonomous Driving*, CVPR 2025（锚定高斯截断 2 步扩散）。
- **快慢双系统与驾驶 VQA 基准**：Xiaoyu Tian et al., *DriveVLM: The Convergence of Autonomous Driving and Large Vision-Language Models*, [arXiv:2402.12289](https://arxiv.org/abs/2402.12289)（DriveVLM-Dual 异步快慢协同）；Chonghao Sima et al., *DriveLM: Driving with Graph Visual Question Answering*, ECCV 2024, [arXiv:2312.14150v3](https://arxiv.org/abs/2312.14150v3)；Wayve, [LingoQA Benchmark](https://github.com/wayveai/LingoQA)。
- **流匹配 VLA 与词元时延配置**：NVIDIA Research, *Alpamayo-R1*, [arXiv:2511.00088v2](https://arxiv.org/pdf/2511.00088v2)（Table 14 40 词元 + 5 步流匹配约 $99\text{ ms}$ 约束）。
- **关联章节**：[十二章导论 · 第九章](../book/index.md#chapter-09) · [ReCogDrive 精读](../papers/recogdrive.md) · [FIVE-VLA 精读](../papers/five-vla.md) · [驾驶 VLA 架构演进](../papers/xiaomi-vla.md) · [068 Alpamayo](068-alpamayo.md) · [返回百篇总目录](../catalog.md)。
