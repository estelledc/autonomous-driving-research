# 图像块注意力与规划头梯度手算

端到端自动驾驶与 VLA 架构常在一张框图里同时画上图像分块编码、交叉注意力（Cross-Attention）和轨迹规划头。要真正读透论文里的计算图，最直接的办法是构造一个可逐行手算的微型视觉-注意力-规划模型，把**像素图块怎样变成特征矩阵、$Q/K/V$ 注意力权重怎样算出来、换一个查询为何会改变轨迹、以及冻结编码器时模仿损失梯度怎样更新规划头**从头算通。

算通这份微型模型后，再进入 [ReCogDrive](../papers/recogdrive.md)、[FIVE-VLA](../papers/five-vla.md) 与 [UniAD](../topics/065-uniad.md) 的真实架构图与消融表，就能一眼定位每个张量模块的计算角色。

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

## 五、从微型算例映射到真实端到端与 VLA 论文

上面这个 2 图块模型把现代驾驶大模型最核心的四类计算角色浓缩在了几行矩阵乘法里。阅读完整论文时，直接按张量职责一一对号入座：

| 微型算例中的计算角色 | 真实驾驶架构中的对应实现 | 深入拆解入口 |
|---|---|---|
| 视觉图块特征矩阵 $X \in \mathbb{R}^{2\times 2}$ | 多视角相机经 ViT / BEV 编码或 VLM 抽取的场景条件特征 $F_h \in \mathbb{R}^{L\times D}$ | [066 BEVFormer](../topics/066-bevformer.md) · [ReCogDrive](../papers/recogdrive.md) |
| 规划查询 $\mathbf{u}$ 与交叉注意力聚合 $\mathbf{h}$ | 自车规划 Query、带噪轨迹 Query 或行动查询 $Q$ 对场景特征做交叉注意力读取 | [065 UniAD](../topics/065-uniad.md) · [FIVE-VLA](../papers/five-vla.md) |
| 冻结编码器，只更新规划头 $a, b$ | 冻结预训练视觉/VLM 主干（切断上游梯度），分阶段训练扩散/流匹配动作专家 | [ReCogDrive 三阶段训练与 DiffGRPO 手算](../papers/recogdrive.md) |
| 离线专家轨迹 MSE 模仿监督 | 纯开环模仿在闭环中面临复合误差与历史外推捷径，需结合动作记忆或仿真奖励对齐 | [FIVE-VLA 开闭环反转实证](../papers/five-vla.md) · [062 策略分布偏移](../topics/062-policy-distribution-shift.md) |

---

**继续阅读：** [十二章主书：第九章 端到端、VLA 与世界模型](../book/index.md#chapter-09) · [ReCogDrive 论文精读](../papers/recogdrive.md) · [FIVE-VLA 论文精读](../papers/five-vla.md) · [DriveLaW 与 ReWorld 精读](../papers/drivelaw-reworld.md)
