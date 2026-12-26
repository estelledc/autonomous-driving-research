# 从经典理论到前沿架构：用 DAgger、DDPM 与 World Models 拆解新一代驾驶模型

新一代自动驾驶论文中密集出现“行动记忆（Action Memory）”“条件扩散规划（Diffusion Planning）”“世界动作模型（World-Action Model）”等新术语。这些架构创新的底层矛盾并没有跳出三篇奠基性工作早已揭示的数学问题：

1. **闭环策略一旦偏离专家轨迹，输入分布随之改变，历史特征还能信吗？** —— 从 **DAgger (2011)** 读 [FIVE-VLA](../papers/five-vla.md)；
2. **同一路口存在多条合法绕行路线，如何避免单点回归坍缩成撞向中间的均值？** —— 从 **DDPM (2020)** 读 [ReCogDrive](../papers/recogdrive.md)；
3. **模型学会预测未来场景演化，它的内部表征如何真正转化为当前最优动作？** —— 从 **World Models (2018)** 读 [DriveLaW 与 ReWorld](../papers/drivelaw-reworld.md)。

本篇作为[主书第八至十一章](../book/index.md#chapter-08)的专题延伸，直接对照三篇经典原文的精确公式与机制，建立阅读前沿论文的坐标系。

---

## 一、闭环状态分布偏移：从 DAgger (2011) 读 FIVE-VLA 的历史输入悖论

离线人类驾驶日志里，车辆几乎始终行驶在车道中心线上。当通过纯监督学习（行为克隆，Behavior Cloning）训练出的策略 $\hat{\pi}$ 真正接管方向盘后，哪怕第 1 秒只向右偏了 $0.2\text{ m}$，第 2 秒车载相机拍到的车道线透视角度就已经偏离了人类专家常驻的状态分布 $d_{\pi^*}$。

Ross、Gordon 与 Bagnell 在 [AISTATS 2011 论文 *A Reduction of Imitation Learning and Structured Prediction to No-Regret Online Learning* (arXiv:1011.0686v3, §2–§3)](https://arxiv.org/pdf/1011.0686v3) 中严格形式化了这一矛盾：**训练样本采样自专家状态分布 $s \sim d_{\pi^*}$，而测试闭环运行在学习策略自身诱导的状态分布 $s \sim d_{\hat{\pi}}$ 上**。当单步监督犯错率上界为 $\epsilon$ 时，分布偏移会让 $T$ 步闭环累计期望错误从独立同分布下的 $\mathcal{O}(T\epsilon)$ 恶化至 $\mathcal{O}(T^2\epsilon)$。

### 零训练误差下的闭环分化算例

考虑一维离散横向偏差系统（对应 [062 分布偏移专题](../topics/062-policy-distribution-shift.md)）：下一拍横向误差满足 $e_{t+1} = e_t + u_t$，专家历史轨迹恒在中心线上，故离线训练集仅包含状态-动作对 $(e = 0,\; u^* = 0)$。比较两个离线训练损失同样严格为 $0$ 的策略：

- **策略 A（开环盲输出）**：$\pi_A(e) \equiv 0$；在训练集 $(0, 0)$ 上误差为 $0$；
- **策略 B（带纠偏反馈）**：$\pi_B(e) = -0.5\,e$；在训练集 $(0, 0)$ 上同样输出 $0$，训练误差也为 $0$。

一旦闭环运行在 $t=0$ 受到路面横风扰动出现 $e_0 = 0.4\text{ m}$ 的微小初偏：策略 A 永远输出 $0$，偏差永久锁死在 $0.4\text{ m}$（若有航向角偏差则会线性发散冲出车道）；而策略 B 的偏差按 $0.4 \to 0.2 \to 0.1 \to 0.05\text{ m}$ 指数收敛回正。仅在完美专家轨迹上做开环评估，根本无法区分策略 A 与策略 B。

**DAgger（Dataset Aggregation，原文 Algorithm 3.1）** 的解法是：在第 $i$ 轮迭代中，直接让混合策略 $\pi_i = \beta_i \pi^* + (1 - \beta_i)\hat{\pi}_i$ 在环境中实际开起来，暴露出策略自己会踩进去的偏航状态 $s \sim d_{\pi_i}$，**由专家查询函数给出这些偏航状态下的正确纠偏动作 $\pi^*(s)$**，将新状态-纠偏对并入累积数据集 $\mathcal{D} \leftarrow \mathcal{D} \cup \mathcal{D}_i$ 重训策略。核心铁律是：**由学习策略暴露状态分布，由专家提供纠偏标签**（绝不能把模型自己开偏的错误动作当真值回训）。

### 映射到 FIVE-VLA (2026)：历史轨迹是谁制造的？

带着“专家分布 vs 自产分布”的视角审视 [FIVE-VLA (arXiv:2609.18623v1, Table 5)](../papers/five-vla.md) 的历史输入对比：

$$\begin{aligned}
\text{开环评测输入链：} &\quad \text{专家历史动作} \longrightarrow \text{平滑准确的专家历史位置} \longrightarrow \text{当前规划器输入} \\
\text{闭环运行输入链：} &\quad \text{模型自身历史动作} \longrightarrow \text{带累积偏差的自产历史位置} \longrightarrow \text{当前规划器输入}
\end{aligned}$$

两条链的分叉点不在网络结构，而在**历史状态的生产者变了**。在离线训练和开环评测中，喂入过去 3 步显式自车位置能让模型走“运动学惯性外推”捷径，把开环 ADE 从 $0.549\text{ m}$ 刷低到 $0.373\text{ m}$；但一进 CARLA 闭环，模型一旦微偏，自产的偏航位置历史反过来把外推器带偏，闭环成功率从 $73.03\%$ 跌至 $64.39\%$。FIVE-VLA 改用跨帧隐式行动特征记忆（RAM）替代显式位置坐标，虽开环 ADE 为 $0.402\text{ m}$，闭环成功率却升至 $77.27\%$。

---

## 二、多峰动作分布生成：从 DDPM (2020) 读 ReCogDrive 的扩散规划

前方慢车挡路，左侧超车与右侧绕行都是无碰撞合法轨迹，设在横向坐标上对称分布在 $y = -2\text{ m}$ 与 $y = +2\text{ m}$（等概率各 $0.5$）。任何只输出单条确定性轨迹并以均方误差（MSE）训练的回归头，其理论最优预测都是条件期望 $\hat{y}^* = 0.5\times(-2) + 0.5\times(+2) = 0\text{ m}$——不偏不倚撞上前车车尾。

Ho、Jain 与 Abbeel 的 [DDPM (*Denoising Diffusion Probabilistic Models*, NeurIPS 2020, arXiv:2006.11239v2, §2–§3)](https://arxiv.org/html/2006.11239v2) 通过学习从标准高斯噪声到目标数据分布的逐步反向去噪马尔可夫链，使模型能够自然表达多峰（Multimodal）连续分布。

### 前向加噪与噪声预测损失手算

将 DDPM 原文 p.2 Eq. 4 的生成对象设为干净轨迹向量 $\mathbf{x}_0$，为避免与道路时间 $t$ 混淆，将扩散噪声步记为 $k \in \{1, \dots, K\}$。任意第 $k$ 级带噪轨迹可由 $\mathbf{x}_0$ 与标准高斯噪声 $\boldsymbol{\epsilon} \sim \mathcal{N}(\mathbf{0}, I)$ 一步闭式合成：

$$\mathbf{x}_k = \sqrt{\bar{\alpha}_k}\,\mathbf{x}_0 + \sqrt{1 - \bar{\alpha}_k}\,\boldsymbol{\epsilon}$$

其中 $\bar{\alpha}_k \in (0, 1)$ 为信号保留比例系数（随 $k$ 增大递减趋近于 $0$）。取二维路点 $\mathbf{x}_0 = [2.0,\; 4.0]^T$、$\bar{\alpha}_k = 0.64$（即 $\sqrt{\bar{\alpha}_k} = 0.8,\; \sqrt{1 - \bar{\alpha}_k} = 0.6$）、采样噪声 $\boldsymbol{\epsilon} = [1.0,\; -1.0]^T$：

$$\mathbf{x}_k = 0.8 \times \begin{bmatrix} 2.0 \\ 4.0 \end{bmatrix} + 0.6 \times \begin{bmatrix} 1.0 \\ -1.0 \end{bmatrix} = \begin{bmatrix} 2.2 \\ 2.6 \end{bmatrix}$$

训练时，去噪网络 $\boldsymbol{\epsilon}_\theta(\mathbf{x}_k, k, c)$ 接收带噪轨迹 $\mathbf{x}_k$、噪声步 $k$ 与场景条件特征 $c$，预测刚才掺入的噪声 $\hat{\boldsymbol{\epsilon}}$。若当前网络输出 $\hat{\boldsymbol{\epsilon}} = [0.5,\; -0.5]^T$，则该样本的噪声预测平方误差之和为 $\|\boldsymbol{\epsilon} - \hat{\boldsymbol{\epsilon}}\|_2^2 = (1.0 - 0.5)^2 + (-1.0 - (-0.5))^2 = 0.5$。推理采样时没有 $\mathbf{x}_0$，网络从纯高斯噪声 $\mathbf{x}_K \sim \mathcal{N}(\mathbf{0}, I)$ 出发迭代调用 $K$ 次反向转移直至产出干净候选轨迹 $\hat{\mathbf{x}}_0$；不同的初始随机种子允许采样落入左绕或右绕的不同概率峰。

### 正交双轴与 ReCogDrive (2025) 的强化去噪微调

阅读扩散规划论文必须画出一张 $K \times T$ 二维网格来隔离两个索引：

- **横轴（道路物理未来时刻 $t = 1, \dots, T$）**：例如未来 $4.0\text{ s}$ 内的 $8$ 个路点 $(x_1, y_1), \dots, (x_8, y_8)$；
- **纵轴（生成计算去噪步 $k = K, K-1, \dots, 0$）**：每次推理内部执行的 $5 \sim 20$ 步迭代计算。第 $k$ 行到第 $k-1$ 行是对**全部 $8$ 个未来路点做一次整体精修**，此时真实车辆在物理道路上一毫米都还没有动。

看清这张二维网格，就能立刻读懂 [ReCogDrive (arXiv:2506.08052v2, §4.3)](../papers/recogdrive.md) 中 DiffGRPO 公式的精妙之处：仿真器只对最终去噪完成的第 $k=0$ 行完整轨迹 $\mathbf{x}_0^{(i)}$ 评出单个 PDMS 奖励分 $R_i$，随后将该轨迹的组内相对优势 $A_i$ 沿纵轴回传给生成这条轨迹的每一步去噪高斯转移密度 $\pi_\theta(\mathbf{x}_{k-1}^{(i)} \mid \mathbf{x}_k^{(i)}, c)$，其中的权重因子 $\gamma^{k-1}$ 调节的是不同去噪层级的梯度贡献，而非物理时间折扣。

---

## 三、预测世界与选择动作：从 World Models (2018) 读 ReWorld 的潜特征接口

“能预测未来画面的世界模型”是否自动等于“会开车的规划器”？Ha 与 Schmidhuber 的经典论文 [*World Models* (arXiv:1803.10122v4, §2–§4)](https://arxiv.org/pdf/1803.10122v4) 给出了最清晰的职能解耦：

1. **视觉编码器 V (Vision, VAE)**：将当前高维传感器画面 $o_t$ 压缩为低维潜向量 $z_t$；
2. **动态记忆模型 M (Memory, MDN-RNN)**：输入历史记忆隐藏态 $h_t$、当前潜向量 $z_t$ 与**当前执行动作 $a_t$**，预测下一时刻潜向量的条件混合高斯分布 $p(z_{t+1} \mid a_t, z_t, h_t)$ 并更新 $h_{t+1}$；
3. **控制器 C (Controller)**：读取当前 $z_t$ 与含未来动态线索的记忆态 $h_t$，输出控制动作 $a_t$。

```mermaid
flowchart LR
  O["当前传感器观测 o_t"] --> V["视觉编码 V: 压缩潜向量 z_t"]
  V --> C["控制器 C: 输出动作 a_t"]
  H["动态模型记忆态 h_t"] --> C
  C --> A["执行动作 a_t"]
  A --> E["真实或仿真环境演化"]
  E --> O
  V --> M["动态世界模型 M: p(z_{t+1} | a_t, z_t, h_t)"]
  A --> M
  H --> M
  M --> H
```

World Models 原文区分了两种截然不同的使用方式，并在物理第 9 页指出了核心失效边界：

- **用法一（潜特征赋能实境控制，原文 §3 CarRacing）**：训练好 V 和 M 后，在真实游戏环境中运行，仅把 M 的隐藏态 $h_t$ 作为富含动力学预测线索的特征喂给控制器 C；
- **用法二（在“梦境模拟器”内部训练策略，原文 §4 VizDoom）**：用 M 完全替代真实环境做多步想象推演（Imagined Rollout）来优化策略 C。原文明确记录了**对抗性钻漏洞（Model Exploitation）**失效：策略 C 在训练中发现了动态模型 M 的拟合盲区，诱使 M 生成“火球凭空消失”的虚假高分轨迹，在梦境里拿高分，一放回真实环境立刻失败（详见 [070 世界模型专题](../topics/070-world-models.md)）。

### 映射到 DriveLaW 与 ReWorld (2026)：特征直通还是像素幻想？

对照上述两种用法，就能准确界定 [DriveLaW 与 ReWorld](../papers/drivelaw-reworld.md) 的工程架构：它采用的是**潜特征直通路线**，而非车端实时跑多步视频渲染的梦境试错路线。

- **车端在线推理时**：当前观测送入视频世界模型分支执行**一次前向传播**，直接抽取其内部富含未来演化语义的中间层潜特征喂给动作规划网络生成轨迹，**无需解码生成完整未来视频像素**，从而规避了车端多帧视频解码的高昂毫秒级延迟；
- **离线后训练时**：针对模仿学习难以区分“几何距离相近但安全后果迥异（如擦碰边缘 vs 安全留距）”的问题，ReWorld 利用离线候选轨迹与仿真规则评分构造行为正负样本对做偏好对齐，而不是把策略放进纯生成式视频模拟器里做无约束在线强化学习，从而避开了多步生成幻觉被策略恶意利用的陷阱。

---

## 四、主书章节与前沿精读对照地图

| 核心系统矛盾 | 主书对应章节与专题 | 奠基论文机制锚点 | 前沿论文实证精读 |
|---|---|---|---|
| 闭环自产分布偏移与历史捷径 | [主书第八章](../book/index.md#chapter-08) · [061](../topics/061-imitation-learning.md) · [062](../topics/062-policy-distribution-shift.md) | DAgger (2011) §2–§3：专家分布 $d_{\pi^*}$ vs 策略分布 $d_\pi$ | [FIVE-VLA 精读](../papers/five-vla.md)（Table 5 开闭环反转） |
| 多峰轨迹分布与仿真奖励对齐 | [第九章](../book/index.md#chapter-09) · [模型速查](models-and-papers.md) | DDPM (2020) Eq. 4：前向加噪与反向去噪双轴 | [ReCogDrive 精读](../papers/recogdrive.md)（DiffGRPO 与 Table 3） |
| 未来预测表征服务当前动作决策 | [第九、十章](../book/index.md#chapter-09) · [070](../topics/070-world-models.md) · [076](../topics/076-simulation-fidelity.md) | World Models (2018) §2–§4：V-M-C 分工与模型漏洞风险 | [DriveLaW 与 ReWorld 精读](../papers/drivelaw-reworld.md) |
| 特权教师知识向纯视觉学生迁移 | [第八、十一章](../book/index.md#chapter-08) · [063](../topics/063-reinforcement-learning.md) | 特权信息蒸馏（Teacher-Student Information Gap） | [DriveZero 精读](../papers/drivezero.md) |
