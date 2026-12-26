# 从输入到论文结论的完整算例

端到端自动驾驶论文常在一张架构图里同时画上图像编码器、交叉注意力（Cross-Attention）、扩散去噪（Diffusion）和强化学习微调，紧接着摆出几张开环与闭环实验表。要真正读透这类工作，不能停留在模块名字上，而要把**张量怎样乘出来、梯度怎样改写生成分布、实验表每一列到底测了什么**逐环算通。

本篇分上下两半：前半段构造一个可逐行手算的微型视觉-注意力-轨迹规划模型，完整走通从像素图块、$Q/K/V$ 注意力权重到轨迹输出与参数梯度更新；后半段将这套精确的计算角色直接映射到两篇真实论文的固定版本原文与原表——[ReCogDrive (arXiv:2506.08052v2)](https://arxiv.org/pdf/2506.08052v2) 的扩散轨迹强化学习微调（DiffGRPO）与 [FIVE-VLA (arXiv:2609.18623v1)](https://arxiv.org/pdf/2609.18623v1) 的历史输入开闭环背离实验。

## 一、从像素矩阵到图块特征张量

设模型输入一张 $2 \times 4$ 的单通道灰度图 $I$（数值 $0$ 表示暗，$2$ 表示亮），目标是预测自车未来两个时刻（$t_1 = 0.5\text{ s}, t_2 = 1.0\text{ s}$）的车身位置：

$$I = \left[\begin{array}{cc|cc} 2 & 2 & 0 & 0 \\ 0 & 0 & 2 & 2 \end{array}\right]$$

沿中间竖线将图像切分为左、右两个 $2 \times 2$ 图块（Patch）。定义一个极简确定性编码器：提取每个图块上行均值与下行均值作为该图块的 2 维特征向量。于是左图块编码为 $[2, 0]$，右图块编码为 $[0, 2]$，按行堆叠成视觉特征矩阵 $X \in \mathbb{R}^{2 \times 2}$：

$$X = \begin{bmatrix} 2 & 0 \\ 0 & 2 \end{bmatrix} \begin{array}{l} \leftarrow \text{Token 1（左图块特征）} \\ \leftarrow \text{Token 2（右图块特征）} \end{array}$$

$X$ 的形状 `[2, 2]` 表示“$N = 2$ 个空间位置（Token），每个位置 $d_{\text{model}} = 2$ 维通道特征”。张量形状只规定内存轴布局，物理含义由模型接口决定——真实视觉主干（如 ResNet 或 ViT）通过多层可训练卷积或线性投影把图像映射为 $X \in \mathbb{R}^{L \times D}$。

## 二、交叉注意力：$Q, K, V$ 投影与加权读取

设规划器发出一条行向量查询 $\mathbf{u} = [1, 0] \in \mathbb{R}^{1 \times 2}$，通过交叉注意力从视觉特征 $X$ 中按需提取信息（机制遵循 [Vaswani et al., Transformer §3.2](https://arxiv.org/abs/1706.03762)）。首先将查询 $\mathbf{u}$ 投影为 $Q$，将视觉特征 $X$ 分别投影为键 $K$（用于匹配打分）和值 $V$（用于内容聚合）：

$$Q = \mathbf{u} W_Q, \qquad K = X W_K, \qquad V = X W_V$$

给定投影参数矩阵（其中 $d_k = 1, d_v = 2$，$\ln 4 \approx 1.386294$）：

$$W_Q = \begin{bmatrix} 1 \\ 0 \end{bmatrix} \in \mathbb{R}^{2 \times 1}, \qquad W_K = \begin{bmatrix} \frac{\ln 4}{2} \\ 0 \end{bmatrix} \in \mathbb{R}^{2 \times 1}, \qquad W_V = \begin{bmatrix} 1 & 0 \\ 0 & 1 \end{bmatrix} \in \mathbb{R}^{2 \times 2}$$

逐项执行矩阵乘法：

$$Q = \begin{bmatrix} 1 & 0 \end{bmatrix}\begin{bmatrix} 1 \\ 0 \end{bmatrix} = \begin{bmatrix} 1 \end{bmatrix} \in \mathbb{R}^{1 \times 1}$$

$$K = \begin{bmatrix} 2 & 0 \\ 0 & 2 \end{bmatrix}\begin{bmatrix} \frac{\ln 4}{2} \\ 0 \end{bmatrix} = \begin{bmatrix} \ln 4 \\ 0 \end{bmatrix} \in \mathbb{R}^{2 \times 1}, \qquad V = X I_2 = \begin{bmatrix} 2 & 0 \\ 0 & 2 \end{bmatrix} \in \mathbb{R}^{2 \times 2}$$

<a id="attention-weights"></a>
### 缩放点积匹配与 Softmax 归一化权重

标准缩放点积注意力公式为：

$$\mathbf{h} = \text{softmax}\!\left(\frac{Q K^T}{\sqrt{d_k}}\right) V$$

1. **计算点积匹配分数**：将 $K$ 转置为 $K^T = [\ln 4,\; 0] \in \mathbb{R}^{1 \times 2}$，得匹配分数 $S = \frac{Q K^T}{\sqrt{1}} = [\ln 4,\; 0]$；
2. **Softmax 归一化**：对同一查询下的各键位置取自然指数并除以总和：

    $$\boldsymbol{\alpha} = \frac{[\exp(\ln 4),\; \exp(0)]}{\exp(\ln 4) + \exp(0)} = \frac{[4,\; 1]}{4 + 1} = [0.8,\; 0.2]$$

3. **聚合值向量 $V$**：

    $$\mathbf{h} = \boldsymbol{\alpha} V = 0.8 \times [2, 0] + 0.2 \times [0, 2] = [1.6,\; 0.4] \in \mathbb{R}^{1 \times 2}$$

**物理含义辨析（为什么注意力权重 $0.8$ 不是“左侧有障碍物的概率”）**：虽然 $\alpha_1 + \alpha_2 = 1$ 且非负，在代数形式上是一个离散概率分布，但它仅仅是**当前查询对两块特征的线性凸组合读取比例**。整个过程中既没有定义“障碍物存在”这一随机事件，也没有使用任何碰撞或占用标签对其进行概率监督与校准。把注意力热力图的高权重直接解读为“模型认出了风险概率”，是阅读视觉与驾驶论文最常见的概念混淆之一。

## 三、规划头输出轨迹与查询条件变化

聚合特征 $\mathbf{h} = [h_1, h_2] = [1.6, 0.4]$ 送入线性规划头预测横向偏移 $y$（单位：$\text{m}$）：

$$y = a h_1 + b h_2, \qquad \text{给定参数 } a = 0.5,\; b = -0.5$$

代入得 $y = 0.5 \times 1.6 + (-0.5) \times 0.4 = 0.6\text{ m}$。设纵向进度固定按恒速外推（$0.5\text{ s}$ 在 $5.0\text{ m}$，$1.0\text{ s}$ 在 $10.0\text{ m}$），两时刻共用横向预测 $y$，则输出二维轨迹矩阵为：

$$\hat{\tau} = \begin{bmatrix} x_1 & y_1 \\ x_2 & y_2 \end{bmatrix} = \begin{bmatrix} 5.0 & 0.6 \\ 10.0 & 0.6 \end{bmatrix}\text{ m}$$

若按多场景、多模态标准接口补齐批次轴 $B=1$、候选模态轴 $K=1$、时间步轴 $T=2$、坐标维度轴 $D=2$，该输出张量的完整形状即为 `[B, K, T, D] = [1, 1, 2, 2]`。

<a id="query-change"></a>
### 对照：固定图像与权重，仅改变查询向量

保持输入图像 $I$、视觉特征 $X$ 和全部参数 $W_Q, W_K, W_V, a, b$ 不变，仅把规划查询从 $\mathbf{u} = [1, 0]$ 切换为 $\mathbf{u}' = [0, 1]$（模拟切换导航指令或自车状态查询）：

- 新查询投影：$Q' = [0, 1] \begin{bmatrix} 1 \\ 0 \end{bmatrix} = [0]$，匹配分数变为 $S' = Q' K^T = [0, 0]$；
- 新注意力权重：$\boldsymbol{\alpha}' = \frac{[\exp(0), \exp(0)]}{1 + 1} = [0.5, 0.5]$；
- 新聚合表示与横向输出：$\mathbf{h}' = 0.5\times[2,0] + 0.5\times[0,2] = [1.0, 1.0]$，$y' = 0.5\times 1.0 - 0.5\times 1.0 = 0.0\text{ m}$。

同一幅图像在不同查询条件下提取出不同的特征组合，进而改变规划轨迹。这正是交叉注意力在条件规划器（如导航指令条件或自车状态条件）中承担的计算职责。

## 四、模仿学习监督与规划头参数更新

回到初始查询 $\mathbf{u} = [1, 0]$（此时 $\mathbf{h} = [1.6, 0.4]$，预测 $y = 0.6\text{ m}$）。设人类专家示范轨迹在 $0.5\text{ s}$ 和 $1.0\text{ s}$ 的横向位置均为 $y^* = 1.0\text{ m}$。采用两时刻横向均方误差（MSE）作为模仿损失：

$$\mathcal{L}_{\text{IL}} = \frac{1}{2}\left[(y - 1.0)^2 + (y - 1.0)^2\right] = (y - 1.0)^2 = (0.6 - 1.0)^2 = 0.16\text{ m}^2$$

固定视觉编码器与注意力参数（模拟冻结上游编码器，只微调规划头 $a, b$），沿链式法则求梯度：

$$\frac{\partial \mathcal{L}_{\text{IL}}}{\partial y} = 2(y - 1.0) = -0.8$$

$$\frac{\partial \mathcal{L}_{\text{IL}}}{\partial a} = \frac{\partial \mathcal{L}_{\text{IL}}}{\partial y} h_1 = -0.8 \times 1.6 = -1.28, \qquad \frac{\partial \mathcal{L}_{\text{IL}}}{\partial b} = \frac{\partial \mathcal{L}_{\text{IL}}}{\partial y} h_2 = -0.8 \times 0.4 = -0.32$$

取学习率 $\eta = 0.1$ 同步更新规划头参数：

$$a' = 0.5 - 0.1 \times (-1.28) = 0.628, \qquad b' = -0.5 - 0.1 \times (-0.32) = -0.468$$

代入更新后的规划头重算：$y_{\text{new}} = 0.628 \times 1.6 + (-0.468) \times 0.4 = 0.8176\text{ m}$，模仿损失从 $0.16\text{ m}^2$ 降至 $(0.8176 - 1.0)^2 \approx 0.03327\text{ m}^2$。若解除编码器冻结，误差梯度 $\frac{\partial \mathcal{L}_{\text{IL}}}{\partial \mathbf{h}} = [-0.4, +0.4]$ 将继续穿过 Softmax 与 $W_Q, W_K, W_V$ 回传至视觉骨干（多层完整反传推导见[九参数网络训练算例](neural-network-training.md)）。

---

## 五、映射到真实架构：ReCogDrive 的 VLM-扩散规划与三阶段训练

带着刚才算清的角色，打开 [ReCogDrive (arXiv:2506.08052v2)](https://arxiv.org/pdf/2506.08052v2) 物理第 5 页的 Figure 3：

![ReCogDrive Figure 3 训练与规划器](../assets/recogdrive-2506.08052v2-figure3.webp)

*图源：ReCogDrive (arXiv:2506.08052v2) p.5 Figure 3。雪花图标代表该阶段参数冻结，火焰图标代表该阶段参数参与梯度更新。*

逐块核对它与前述微型算例的同构与扩展关系：

1. **场景条件特征 $F_h \in \mathbb{R}^{L \times D}$（原文 p.6 §4.2）**：多视角图像与导航提示输入视觉语言模型（VLM），不靠逐字吐出坐标文本开车，而是提取最后一层隐藏状态 $F_h$（$L$ 个认知 Token，每项 $D$ 维）作为交叉注意力的键 $K$ 和值 $V$——对应微型算例中的矩阵 $X$。
2. **基于注意力的扩散规划器（Diffusion Planner）**：下方的紫色解码器以当前带噪轨迹（Noised Action）与历史轨迹融合后作为查询 $Q$，先经轨迹自注意力建模轨迹点间的时空平顺性，再经交叉注意力从 $F_h$ 读取场景语义，并注入自车运动状态与去噪步嵌入（Timestep Embedding）。
3. **严格正交的两条时间轴**：每条轨迹描述未来 $T$ 个物理时刻的道路位置（如 NAVSIM 4 秒 8 个路点），而扩散生成器在单次推理中执行 $K$ 步反向去噪迭代。**每一步去噪都在同时改写整条未来轨迹的全部 $T$ 个路点**，绝不是“去噪 1 步等于车往前开 1 步”。
4. **三阶段解耦训练**：Stage 1 在驾驶问答与规划数据上预训练 VLM；Stage 2 **冻结 VLM**（切断梯度回传以节省显存并保护语义表征），用模仿学习噪声预测损失单独训练扩散规划器；Stage 3 同样冻结 VLM，用基于仿真器评分的强化学习算法 **DiffGRPO** 微调扩散规划器。

## 六、DiffGRPO 公式拆解与一维高斯去噪梯度手算

在 Stage 2 纯模仿学习之后，扩散规划器可能生成偏离可行驶区域或擦碰旁车的样本。ReCogDrive（原文 p.7 Eq. 9–12）引入 **DiffGRPO**：对同一场景采样一组 $G$ 条完整候选轨迹 $\{\tau^{(i)}\}_{i=1}^G$，送入 NAVSIM 非反应式仿真器计算综合指标 PDMS 作为标量奖励 $\{R_i\}_{i=1}^G$，在组内做标准化得到相对优势（Advantage）：

$$A_i = \frac{R_i - \mu_R}{\sigma_R}$$

为避免与道路物理时刻 $t$ 混淆，将原文去噪总步数记作 $K$、去噪步索引记作 $k \in \{1, \dots, K\}$。DiffGRPO 将每一步反向去噪建模为条件高斯转移分布 $\pi_\theta(\mathbf{x}_{k-1} \mid \mathbf{x}_k, F_h) = \mathcal{N}\!\left(\boldsymbol{\mu}_\theta(\mathbf{x}_k, k, F_h),\; \sigma_k^2 I\right)$，其强化学习策略梯度损失项（联合参考策略行为克隆正则项 $\mathcal{L}_{\text{BC}}$）写为：

$$\mathcal{L}_{\text{DiffGRPO}}(\theta) = -\frac{1}{G} \sum_{i=1}^G \frac{1}{K} \sum_{k=1}^K \gamma^{k-1} A_i \ln \pi_\theta\!\left(\mathbf{x}_{k-1}^{(i)} \;\middle|\; \mathbf{x}_k^{(i)}, F_h\right) + \lambda_{\text{BC}}\,\mathcal{L}_{\text{BC}}(\theta)$$

注意式中的折扣因子 $\gamma^{k-1}$ 作用在**去噪步索引 $k$** 上（调节早期粗轮廓去噪与末期精细去噪步的梯度权重），并非强化学习里折现未来道路时间的奖励折扣。

### 手算验证：仿真评分如何移动生成分布的均值 $\mu$

将上述高维去噪链浓缩为 $K = 1$ 步、一维连续变量 $x \in \mathbb{R}$ 的高斯生成策略 $\pi_\mu(x) = \mathcal{N}(\mu, 1^2)$，初始参数 $\mu = 0$。设在同一场景下采样出 $G = 3$ 个候选样本 $x = [-1.0,\; 0.0,\; +1.0]$，经评测器打出的奖励分数依次为 $R = [0.2,\; 0.5,\; 0.8]$：

1. **计算组内相对优势 $A_i$**：
    组均值 $\mu_R = 0.5$，总体标准差 $\sigma_R = \sqrt{\frac{(-0.3)^2 + 0^2 + 0.3^2}{3}} = \sqrt{0.06} \approx 0.244949$，得：

    $$A = \left[\frac{-0.3}{0.244949},\; 0,\; \frac{+0.3}{0.244949}\right] \approx [-1.224745,\; 0.0,\; +1.224745]$$

2. **写出对数概率密度与参数梯度**：
    一维单位方差高斯分布的对数密度为 $\ln \pi_\mu(x) = -\frac{1}{2}\ln(2\pi) - \frac{1}{2}(x - \mu)^2$（对连续变量计算的是**概率密度**而非离散概率），其对均值参数 $\mu$ 的导数为 $\frac{\partial \ln \pi_\mu(x)}{\partial \mu} = x - \mu$。代入 $\mathcal{L}_{\text{RL}} = -\frac{1}{3}\sum_{i=1}^3 A_i \ln \pi_\mu(x_i)$ 求梯度（在 $\mu = 0$ 处计算）：

    $$\frac{\partial \mathcal{L}_{\text{RL}}}{\partial \mu} = \frac{1}{3} \sum_{i=1}^3 A_i (\mu - x_i) = \frac{(-1.224745)(0 - (-1)) + 0 + 1.224745(0 - 1)}{3} \approx -0.816497$$

3. **叠加参考策略行为克隆约束 $\mathcal{L}_{\text{BC}}$ 并更新**：
    设参考策略样本 $x_{\text{ref}} = 0$，权重 $\lambda_{\text{BC}} = 0.1$，对应正则损失 $\lambda_{\text{BC}}\frac{(\mu - 0)^2}{2} = 0.05\mu^2$，在初始点 $\mu = 0$ 处其梯度 $0.1\mu = 0$（后续当 $\mu$ 偏离 $0$ 后，该项会产生拉回 $0$ 的恢复力防止策略崩溃）。取学习率 $\eta = 0.1$ 更新一步：

    $$\mu' = 0 - 0.1 \times (-0.816497) \approx +0.081650$$

对比更新前后高分样本与低分样本的对数生成密度变化：

| 候选样本 $x_i$ | 仿真评分 $R_i$ | 组内优势 $A_i$ | 更新前 $\ln \pi_0(x_i)$ | 更新后 $\ln \pi_{\mu'}(x_i)$ | 采样似然变化趋势 |
|---:|---:|---:|---:|---:|---|
| $-1.0$ | $0.2$ | $-1.2247$ | $-1.418939$ | $-1.503922$ | 生成密度下降（被抑制） |
| $+1.0$ | $0.8$ | $+1.2247$ | $-1.418939$ | $-1.340622$ | 生成密度上升（被鼓励） |

无需人工标注哪条轨迹是唯一真值，组内相对评分通过策略梯度直接把生成分布中心 $\mu$ 推向高分区域、推离低分区域。

## 七、读懂第一类消融表：指标提升背后的子项取舍

核对 ReCogDrive 同版物理第 9 页的 Table 3（NAVSIM `navtest` 组件消融）：

![ReCogDrive Table 3 组件消融](../assets/recogdrive-2506.08052v2-table3.webp)

*图源：ReCogDrive (arXiv:2506.08052v2) p.9 Table 3。对比第 3 行（已含驾驶预训练 VLM + 模仿训练扩散规划器）与第 4 行（加入 DiffGRPO 微调）。*

| 评测指标（NAVSIM `navtest`） | 第 3 行（无 DiffGRPO） | 第 4 行（加 DiffGRPO） | 差值 |
|---|---:|---:|---:|
| 综合评分 PDMS $\uparrow$ | 86.5 | 90.8 | $+4.3$ |
| 自车进度子分 EP $\uparrow$ | 80.9 | 87.3 | $+6.4$ |
| 无责任碰撞子分 NC $\uparrow$ | 98.1 | 97.9 | $-0.2$ |

严谨的证据解读必须同时覆盖收益与边界：

1. **成立的局部结论**：在固定 VLM 与扩散规划器结构的前提下，引入 DiffGRPO 强化微调使 NAVSIM 综合分 PDMS 提升 $4.3$ 分，主要驱动力来自自车通行进度 EP 大幅提升 $6.4$ 分（策略不再过度保守滞留）；
2. **不能抹掉的子项折中与统计边界**：无责任碰撞子分 NC 从 $98.1$ 微降至 $97.9$（$-0.2$），且表中未报告多随机种子标准差，因此不能将“PDMS 提高 $4.3$ 分”夸大改写为“所有安全指标全面提升”或“真实道路碰撞率下降”。

<a id="paper-history"></a>
## 八、读懂第二类对照表：为什么开环误差更低，闭环成功率反而暴跌

切换到 [FIVE-VLA (arXiv:2609.18623v1)](https://arxiv.org/pdf/2609.18623v1) 物理第 10 页的 Table 5。该实验对比了向端到端 VLA 规划器传递时序历史的两种方式：显式喂入过去 3 个时刻的自车位置坐标，或通过论文提出的 RAM 模块传递上一帧的隐式行动特征。

![FIVE-VLA Table 5 历史输入与两种评测](../assets/five-vla-2609.18623v1-table5.webp)

*图源：FIVE-VLA (arXiv:2609.18623v1) p.10 Table 5。左侧为 CARLA Bench2Drive 反应式闭环评测，右侧为 NVIDIA 实车记录日志上的 3 秒开环轨迹误差。*

提取表中三组关键配置的双向指标：

| 时序历史输入配置 | NVIDIA 开环 ADE ($\text{m}$) $\downarrow$ | Bench2Drive 闭环成功率 SR $\uparrow$ |
|---|---:|---:|
| 无记忆模块，无显式历史位置 | $0.549$ | $73.03\%$ |
| 无记忆模块，加入过去 3 个历史位置 | $\mathbf{0.373}$ | $64.39\%$ |
| 加入 RAM 隐式行动记忆，无显式历史位置 | $0.402$ | $\mathbf{77.27\%}$ |

直接对比第 1 行与第 2 行会出现一个极其尖锐的反差：加入过去 3 个历史位置后，**开环 ADE 误差大幅降低了 $0.176\text{ m}$（相对下降 $32.1\%$），但闭环成功率却暴跌了 $8.64$ 个百分点**；而第 3 行 RAM 的开环 ADE（$0.402\text{ m}$）不如第 2 行好看，闭环成功率却升至最高（$77.27\%$）。

拆解这一矛盾需要核查**测试协议与输入分布来源**两层差异：

1. **开环日志中的运动学外推捷径（Shortcut Learning）**：在开环评测中，每一帧喂给模型的“过去 3 个历史位置”始终取自人类专家平滑驾驶的真实录像。由于车辆惯性大、相邻帧速度高度自相关，网络只要学会对过去 3 个专家位置做惯性外推，甚至无需认真看相机里的红绿灯和障碍物，就能在绝大多数直行与缓弯帧上刷出极低的开环 ADE（$0.373\text{ m}$）。
2. **闭环执行时的自产误差回灌（Distribution Shift）**：进入 CARLA 闭环仿真后，历史位置变成了**模型自己前几步控制造出来的轨迹**。一旦模型在入弯或避障时产生轻微偏差，偏航的历史位置被喂回输入端，外推捷径就会顺着错误方向继续放大偏差，引发复合误差累积崩溃（成功率跌至 $64.39\%$）。

同时在实验归因上还需保持克制：该表左列（CARLA 合成仿真）与右列（NVIDIA 真实道路日志）属于两套不同的数据域，支撑了“开环低误差不能等价于闭环高成功率”以及“显式历史位置易诱发闭环退化”的判断，但若要在同一场景分布下严格剥离域差异与历史噪声的影响，仍需在同一闭环基准上补充受控消融。

---

**继续阅读：** [十二章主书：自动驾驶系统导论](../book/index.md#chapter-09) · [ReCogDrive 论文精读](../papers/recogdrive.md) · [FIVE-VLA 论文精读](../papers/five-vla.md) · [从经典理论到前沿架构](../foundations/foundations-to-frontiers.md)
