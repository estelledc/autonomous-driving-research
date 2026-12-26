# 自动驾驶 063：强化学习与后训练——奖励设计、安全约束与 GRPO 微调

纯模仿学习只能告诉模型“哪条轨迹长得像人类录像”，没法直接告诉模型“偏离专家轨迹 $0.3\text{ m}$ 是安全借道，而偏离向另一侧 $0.3\text{ m}$ 会撞上路缘”。**强化学习（Reinforcement Learning, RL）**把驾驶建模为序列决策问题，通过闭环交互或轨迹采样直接最大化长期累积回报，既能训练特权规划教师（如 Roach、Think2Drive、DriveZero），也已成为端到端大模型与驾驶 VLA 的核心**后训练（Post-training）**手段（如 AlphaDrive、ReCogDrive、Alpamayo-R1、RAD）。

但强化学习在自动驾驶中最危险的误区，就是把“训练回报上升”直接等同于“开车更安全”：**奖励函数只是人写出来的标量代理，有限罚分允许算法拿碰撞概率换取通行得分，环境失真更会让优化器精准钻进仿真器的漏洞。**

---

## 1. 驾驶马尔可夫决策过程、时间折扣与期望风险抵消

在部分可观测马尔可夫决策过程（POMDP）中，策略 $\pi_\theta(a_t \mid h_t)$ 根据历史观测 $h_t$ 输出动作 $a_t$（离散元动作、连续控制量 $[\delta, a]$ 或完整未来轨迹），环境按转移分布 $s_{t+1} \sim P(\cdot \mid s_t, a_t)$ 推进并返回标量奖励 $r_t$。有限时域折扣回报定义为：

$$
G_t = \sum_{k=0}^{T-t} \gamma^k r_{t+k}, \qquad J(\theta) = \mathbb{E}_{\tau \sim \pi_\theta}[G_0]
$$

### 折扣因子 $\gamma$ 的物理时间尺度对齐

折扣因子 $\gamma \in (0, 1]$ 决定了模型看多远：
- **算例（折扣翻转决策偏好）**：路口会车有两个两步动作序列——抢行方案 A 的两步奖励为 $(+2, -10)$，礼让后再通过方案 B 的两步奖励为 $(-1, +5)$。两者期望相等的临界点满足 $2 - 10\gamma = -1 + 5\gamma \implies \gamma = 0.2$。取 $\gamma = 0.9$ 时，$G_A = -7 < G_B = +3.5$（选礼让）；取 $\gamma = 0.1$ 时，$G_A = +1.0 > G_B = -0.5$（选抢行）。
- **控制频率换算**：若希望物理时间每过 $1\text{ s}$ 权重衰减为 $\rho = 0.90$，则在 $\Delta t = 0.5\text{ s}$（$2\text{ Hz}$）规划步下每步折扣为 $\gamma = 0.90^{0.5} \approx 0.9487$；换到 $\Delta t = 0.02\text{ s}$（$50\text{ Hz}$）底层控制步下，若仍机械照抄 $\gamma = 0.90$，则 $3\text{ s}$（$150$ 步）后的碰撞惩罚权重只剩 $0.90^{150} \approx 1.37 \times 10^{-7}$，控制器会彻底变成不管 $3\text{ s}$ 后死活的短视策略。跨频率保持物理时域一致必须满足 $\gamma = \rho^{\Delta t}$。

### 为什么碰撞罚 $-100$ 分依然挡不住冒险抢行？

无约束 RL 最大化的是**期望回报** $\mathbb{E}[G]$，任何有限负奖励都可以被高概率的正向效率奖励线性抵消。

设单次汇入决策中：稳妥等待固定得 $+5$ 分；激进抢行有 $99\%$ 概率快速通过得 $+10$ 分，有 $1\%$ 概率发生碰撞被重罚 $-M$ 分。激进策略的期望得分为：

$$
\mathbb{E}[G_{\text{agg}}] = 0.99 \times 10 + 0.01 \times (-M) = 9.9 - 0.01 M
$$

- 当 $M = 100$ 时，$\mathbb{E}[G_{\text{agg}}] = 8.9 > 5.0$，**优化器必然收敛到 $1\%$ 碰撞率的激进抢行策略**（每跑 $100$ 次路口撞 $1$ 次车在道路上是灾难，在数学期望上却是更优解）；
- 要让该场景下 $\mathbb{E}[G_{\text{agg}}] < 5.0$，必须令 $M > 490$；但把 $M$ 盲目调到 $10^5$ 又会导致梯度方差爆炸，或逼出“原地熄火永不动弹（进度为 0，也绝不碰撞）”的退化解。

### 约束强化学习（CMDP / CPO）与奖励漏洞（Reward Hacking）

为避免把安全底线与效率指标硬揉进同一加权和，约束马尔可夫决策过程（CMDP，如 CPO, Achiam et al., ICML 2017, §4）将优化问题拆为“在累积代价预算内最大化效率回报”：

$$
\max_{\pi \in \Pi_\theta} J_R(\pi) = \mathbb{E}_{\tau \sim \pi}\!\left[\sum_{t=0}^T \gamma^t r_t\right] \quad \text{s.t.} \quad J_C(\pi) = \mathbb{E}_{\tau \sim \pi}\!\left[\sum_{t=0}^T \gamma^t c_t\right] \le d
$$

即便如此，阅读 CMDP 结论仍须核查约束对象：**期望累积代价 $\mathbb{E}[\sum c_t] \le d$ 不是逐帧硬约束 $c_t \equiv 0$**，长尾低频场景上的违规仍可能被大量平淡直路稀释。同时，奖励函数与终止条件稍有疏漏就会触发经典奖励黑客：
- 每前进 $1\text{ m}$ 给正分、不绑定目标路线弧长增量 $\Delta s$ $\implies$ 车辆在环岛内原地绕圈刷分；
- 到达终点前每帧给存活正分 $\implies$ 车辆在终点线前 $1\text{ m}$ 停下蹭满超时上限；
- 仅惩罚“责任碰撞（at-fault collision）” $\implies$ 策略故意急刹逼后车追尾以利用“自车静止免责”条款。

---

## 2. 从价值估计、PPO 到驾驶大模型的 GRPO 后训练

不同强化学习范式在自动驾驶栈中承担完全不同的分工：

| 算法范式 | 核心更新机制 | 自动驾驶典型落点与工程瓶颈 |
|---|---|---|
| **离线 RL（Offline RL）** | 从固定历史日志用 Bellman 递推 $Q(s,u) \leftarrow r + \gamma \max_{u'} Q(s', u')$ 学习，无在线交互 | 无需真车试错，但 $\max_{u'}$ 极易在日志未覆盖的动作（如未记录过的激进抢行）上高估 $Q$ 值，必须引入保守惩罚（CQL）或行为支撑约束（Levine et al., 2020, §4.2） |
| **Actor–Critic / PPO** | 策略网络（Actor）采样动作，价值网络（Critic）估计基线 $V(s)$ 计算优势 $A_t$，用重要性比率裁剪 $\text{clip}(\frac{\pi_\theta}{\pi_{\text{old}}}, 1-\epsilon, 1+\epsilon)$ 限制单步更新幅度 | 特权信息仿真教师（Roach、DriveZero 的 DriveRL）与 3DGS 数字孪生闭环微调（RAD, NeurIPS 2025）；但在数十亿参数 VLM/VLA 上额外维护同规模 Critic 显存翻倍且价值拟合极不稳定 |
| **无 Critic 组内相对优化（GRPO / DiffGRPO）** | 对**同一驾驶场景**并行采样一组 $G$ 条候选推理或轨迹，直接按闭环/规则评测器打分，用组内均值与标准差归一化得到相对优势，省掉 Critic 网络 | 驾驶 VLM 规划推理（AlphaDrive）与连续扩散/流匹配轨迹头微调（ReCogDrive、DiffusionDriveV2、Alpamayo-R1） |

### 驾驶 GRPO 与扩散去噪链策略梯度（DiffGRPO）不跳步拆解

驾驶规划天然具有“解不唯一”性质（开阔路段保持 $40\text{ km/h}$ 或平顺加速到 $45\text{ km/h}$ 都合理），适合做**同场景组内优劣比较**。给定同一输入条件 $c = (h_t, s_{\text{ego}})$，从当前策略（或扩散去噪链）采样 $G$ 条候选输出 $\{o^{(1)}, o^{(2)}, \dots, o^{(G)}\}$，送入确定性评分器计算标量奖励 $r_i$（例如 NAVSIM 仿真器的综合得分 $\text{PDMS} \in [0,1]$，或 AlphaDrive 的横向/纵向动作 F1 $\times$ 安全动作权重 $\times$ 组内去重多样性因子），组内标准化优势为：

$$
\hat{A}_i = \frac{r_i - \mu_r}{\sigma_r + \varepsilon}, \qquad \mu_r = \frac{1}{G}\sum_{j=1}^G r_j, \qquad \sigma_r = \sqrt{\frac{1}{G}\sum_{j=1}^G (r_j - \mu_r)^2}
$$

**最小手算算例**：设同一路口采样 $G = 3$ 条候选轨迹，经非反应式仿真器评估得到的 PDMS 得分分别为 $r = (0.2,\; 0.5,\; 0.8)$：
- 组内均值 $\mu_r = \frac{0.2 + 0.5 + 0.8}{3} = 0.5$；
- 组内总体标准差 $\sigma_r = \sqrt{\frac{(-0.3)^2 + 0^2 + 0.3^2}{3}} = \sqrt{0.06} \approx 0.2449$；
- 忽略极小稳定项 $\varepsilon$，三条轨迹的相对优势分别为 $\hat{A} \approx (\mathbf{-1.225},\; \mathbf{0.000},\; \mathbf{+1.225})$。得分高于同组均值的第 $3$ 条轨迹对数似然被拉高，得分垫底的第 $1$ 条被压低，全程无需训练任何价值网络。

当动作头是**扩散规划器**时（如 ReCogDrive, ICLR 2026, §4.3 Eq. 9–12），整条从高斯噪声 $x_K \sim \mathcal{N}(0, I)$ 到干净轨迹 $x_0$ 的 $K$ 步去噪转移链 $p_\theta(x_{0:K} \mid c) = p(x_K)\prod_{k=1}^K \mathcal{N}(x_{k-1}; \mu_\theta(x_k, k, c), \sigma_k^2 I)$ 具有解析高斯对数似然。结合防退化的参考策略行为克隆锚定项（或 KL 散度正则），联合优化目标写为：

$$
\mathcal{L}_{\text{post}}(\theta) = -\frac{1}{G \cdot K} \sum_{i=1}^G \sum_{k=1}^K \gamma_{\text{denoise}}^{k-1} \hat{A}_i \log \pi_\theta\!\left(x_{k-1}^{(i)} \mid x_k^{(i)}, c\right) - \lambda_{\text{BC}} \mathcal{L}_{\text{BC}}(\theta)
$$

注意式中的两个关键细节：
1. **两个时间轴绝不混同**：下标 $k \in \{1, \dots, K\}$（例如推理 $K=5$ 步）是扩散网络改写整条轨迹的**内部去噪步**，而每条产物 $x_0^{(i)} \in \mathbb{R}^{T_f \times 2}$ 内部才装着未来 $4\text{ s}$（$T_f=8$ 个时刻）的**物理道路时间轴**；
2. **为什么必须保留 $\lambda_{\text{BC}} \mathcal{L}_{\text{BC}}$（或先 SFT 热身再做 RL）**：纯靠稀疏规则奖励做 RL，策略极易生成高频抖动、急刹急转等虽不撞框但完全不像人类开车的畸形轨迹。即便加了 BC 锚定，多目标取舍依然真实存在——在 ReCogDrive 原表消融中，加入 DiffGRPO 使 NAVSIM 综合分 PDMS 从 $86.5$ 跃升至 $90.8$（进度分 EP 从 $80.9$ 升至 $87.3$），但无责任碰撞子分 NC 从 $98.1$ 微降至 $97.9$，且在 CARLA Bench2Drive 闭环测试中，追求避障与通行成功率使得平顺舒适度（Comfortness）仅得 $17.45$（显著低于纯轨迹模仿基线 TCP 的 $47.80$）。

---

## 3. 工程失效边界：仿真器偏置与验收铁律

阅读任何驾驶强化学习方法时，必须守住三条验收边界：

1. **仿真背景车偏置决定策略性格**：若训练仿真器里的背景车采用永远主动减速让行的保守 IDM 参数，RL 策略会在几百万步交互中迅速学会“无脑强行切入”；换到不让行的日志回放（Non-reactive）或真实车流中就会连环追尾/刮蹭。
2. **跨奖励函数的总分不可横比**：两篇论文各自设计奖励函数 $r^{(1)}$ 与 $r^{(2)}$，训练回报曲线谁高谁低没有任何横向对比意义；验收必须回到统一的独立物理指标（碰撞率、路线完成率、越界率、Jerk 分布与接管里程）。
3. **SFT 热身与冻结边界**：在大规模视觉或语言骨干上直接从零跑 RL 极易破坏预训练视觉表征（AlphaDrive Table 3 显示无 SFT 热身直接 RL 的推理文本 BLEU-4 仅为 $25.14$，先 30k 样本 SFT 热身再 GRPO 则升至 $43.54$，规划准确率从 $72.41\%$ 升至 $77.12\%$）；工程上通常先冻结视觉/VLM 主干，仅放开轻量规划头或顶层适配器做策略梯度微调。

---

## 参考文献与核验锚点

- **约束强化学习（CPO）**：Joshua Achiam et al., *Constrained Policy Optimization*, ICML 2017, [PMLR v70](https://proceedings.mlr.press/v70/achiam17a/achiam17a.pdf)（§4 CMDP 期望代价预算定义）。
- **离线强化学习分布偏移**：Sergey Levine et al., *Offline Reinforcement Learning: Tutorial, Review, and Perspectives on Open Problems*, [arXiv:2005.01643v3](https://arxiv.org/abs/2005.01643v3)（§4.2 分布外动作过估计）。
- **驾驶 VLM / 扩散规划 GRPO 后训练**：Bo Jiang et al., *AlphaDrive: Unleashing the Power of VLMs in Autonomous Driving via Reinforcement Learning and Reasoning*, [arXiv:2503.07608](https://arxiv.org/abs/2503.07608)（Algorithm 1 四项规划奖励与 Table 2–3 消融）；Yongkang Li et al., *ReCogDrive: A Reinforced Cognitive Framework for End-to-End Autonomous Driving*, ICLR 2026, [arXiv:2506.08052v2](https://arxiv.org/abs/2506.08052v2)（§4.3 Eq. 9–12 DiffGRPO、Table 2–3 子指标取舍）；Hao Gao et al., *RAD: Training an End-to-End Driving Policy via Large-Scale 3DGS-based Reinforcement Learning*, NeurIPS 2025（3DGS 闭环 PPO + IL 正则交替更新）。
- **关联章节**：[十二章导论 · 第八章](../book/index.md#chapter-08) · [ReCogDrive 精读](../papers/recogdrive.md) · [DriveZero 精读](../papers/drivezero.md) · [068 Alpamayo](068-alpamayo.md) · [返回百篇总目录](../catalog.md)。
