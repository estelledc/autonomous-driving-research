# 042 多模态预测：未来分支、概率与评价

前车驶近 Y 型分叉路口，左转车道中心线在横向 $-4.0\text{ m}$，右转车道中心线在横向 $+4.0\text{ m}$，正中间 $0.0\text{ m}$ 是一道混凝土分流隔离墩。仅凭过去 $2\text{ s}$ 的直行减速轨迹，左右两条去向的真实条件概率各占 $50\%$。如果强迫神经网络只输出一条未来轨迹并用均方误差（MSE）训练，网络收敛出的最优解既不是左转也不是右转，而是笔直撞向正中间 $0.0\text{ m}$ 的隔离墩。

多模态轨迹预测（Multimodal Trajectory Prediction）中的“模态”指同一历史条件下的**多个未来行为模式（Modes of the Future Distribution）**，而非相机、激光雷达这类传感器模态。它的核心任务是在一次前向推理中输出 $K$ 条有物理意义的候选轨迹及其概率分布，解决均值坍缩（Mode Averaging）与多头无序竞争导致的模式坍缩（Mode Collapse）。

## 一、为什么单模态 MSE 必然撞上分流岛

设给定历史与地图上下文 $\mathbf{X}$ 时，真实未来终点 $Y \in \mathbb{R}$ 服从双分支混合分布：$P(Y = -4 \mid \mathbf{X}) = 0.5$，$P(Y = +4 \mid \mathbf{X}) = 0.5$。若模型只输出单一确定性点预测 $\hat{y}$，最小化条件期望平方误差：

$$
\mathcal{L}_{\text{MSE}}(\hat{y}) = \mathbb{E}_{Y \mid \mathbf{X}}\big[(Y - \hat{y})^2\big] = 0.5(\hat{y} + 4)^2 + 0.5(\hat{y} - 4)^2 = \hat{y}^2 + 16
$$

对 $\hat{y}$ 求导令 $2\hat{y} = 0$，唯一全局极小值点严格落在 $\hat{y}^* = 0\text{ m}$，此时期望损失为 $16\text{ m}^2$；而如果模型诚实选择任一条合法车道（$\hat{y} = -4\text{ m}$ 或 $+4\text{ m}$），另一半样本会产生 $8\text{ m}$ 偏差，期望损失翻倍升至 $0.5 \times 0 + 0.5 \times 64 = 32\text{ m}^2$。

这是平方损失（以及任何凸对称单点损失在对称双峰分布下）的数学必然：**单模态回归拟合的是条件期望 $\mathbb{E}[\mathbf{Y} \mid \mathbf{X}]$，当高概率区域是非凸分叉流形时，条件均值恰恰掉进两个合法流形之间的零密度禁区**。

## 二、标准输入输出张量契约与局部坐标归一化

现代多模态预测网络在批大小 $B$ 下遵循标准化的张量接口：

```mermaid
flowchart LR
  A["历史状态 [B, N_a, T_h, D_a]"] --> C["局部刚体归一化 R(-ψ₀)(p - p₀)"]
  B["矢量地图折线 [B, N_m, P, D_m]"] --> C
  C --> D["时空场景编码器"]
  D --> E["多模态解码头 (锚点 / 意图查询)"]
  E --> F["K 条参数化轨迹 [B, K, T_f, 5] 与概率 [B, K]"]
```

1. **输入张量**：
    - **智能体历史状态** $\mathbf{S}_p \in \mathbb{R}^{B \times N_a \times T_h \times D_a}$：$N_a$ 为场景内交通参与者数量，$T_h$ 为历史帧数（如 Argoverse 1 为 $10\text{ Hz} \times 2\text{ s} = 20$ 帧，Argoverse 2 为 $50$ 帧），特征维 $D_a$ 包含二维位置 $(x, y)$、速度 $(v_x, v_y)$、航向 $(\cos\psi, \sin\psi)$、包围盒长宽及有效观测掩码 `mask`；
    - **矢量地图折线** $\mathbf{M} \in \mathbb{R}^{B \times N_m \times P \times D_m}$（或顶视语义栅格 $\mathbb{R}^{B \times H \times W \times C}$）：$N_m$ 为局部范围内车道中心线/人行横道条数，每条折线采样 $P$ 个有向线段点，属性维 $D_m$ 含坐标、切向向量、车道线类型与实时信号灯状态。
2. **局部相对坐标系归一化（防止全局坐标漂移）**：
    世界地图坐标数值跨度可达数千至数万米（如城市 UTM 坐标 $(452310.5, 4478120.2)\text{ m}$）。若直接把全局绝对坐标喂进 MLP，车辆在城东与城西做完全相同的路口左转，输入数值完全不同，且 `float32` 尾数精度损耗与平移外推会导致严重泛化退化。因此必须以目标智能体当前帧 $t=0$ 的位置 $\mathbf{p}_0 = [x_0, y_0]^\top$ 为原点、航向 $\psi_0$ 为局部正轴做 $\text{SE}(2)$ 刚体归一化：

    $$
    \tilde{\mathbf{p}} = \mathbf{R}(-\psi_0)(\mathbf{p} - \mathbf{p}_0) = \begin{bmatrix} \cos\psi_0 & \sin\psi_0 \\ -\sin\psi_0 & \cos\psi_0 \end{bmatrix} \begin{bmatrix} x - x_0 \\ y - y_0 \end{bmatrix}
    $$

    Chai 等在 MultiPath（`arXiv:1910.05449v1` 附录 B.3 Figure 8）消融证实：去掉局部航向旋转对齐（`No heading-norm`）后，不仅全范围指标显著恶化，模型还被迫消耗数倍的锚点簇 $K$ 去冗余记忆不同朝向下的同一种转弯几何。
3. **多模态参数化输出**：
    对目标智能体输出 $K$ 个模态（常用 $K=6$ 或 $16$）的混合分布 $\{(p_k, \hat{\mathbf{Y}}_k)\}_{k=1}^K$：
    - **离散模态概率**：$p_k = \frac{\exp(z_k)}{\sum_{j=1}^K \exp(z_j)}$，形状 `[B, K]`，满足 $\sum_{k=1}^K p_k = 1$，在整个未来窗口 $t = 1 \dots T_f$ 内保持同一模态身份（严禁第 $1\text{ s}$ 取左转模态、第 $2\text{ s}$ 跳去右转模态拼出瞬移轨迹）；
    - **连续轨迹与单模态偶然不确定性**：形状 `[B, K, T_f, 5]`（如 MultiPath 对每步输出二元高斯参数 $(\mu_{x,t}^k, \mu_{y,t}^k, \log\sigma_{x,t}^k, \log\sigma_{y,t}^k, \rho_t^k)$）或 `[B, K, T_f, 4]`（如 HiVT / QCNet 输出各向独立拉普拉斯位置与尺度 $(\mu_{x,t}^k, \mu_{y,t}^k, b_{x,t}^k, b_{y,t}^k)$）。整段未来轨迹的概率密度写为时序混合模型：

        $$
        p(\mathbf{Y} \mid \mathbf{X}) = \sum_{k=1}^K p_k(\mathbf{X}) \prod_{t=1}^{T_f} \phi\big(\mathbf{y}_t \mid \hat{\boldsymbol{\mu}}_{k,t}(\mathbf{X}), \hat{\boldsymbol{\Sigma}}_{k,t}(\mathbf{X})\big)
        $$

## 三、Winner-Takes-All（WTA）损失与锚点防坍缩机制

在每一次真实驾驶记录里，尽管路口存在多种可能，**历史日志只观测并记录了实际发生的那唯一一条真值轨迹** $\mathbf{Y}^{\text{gt}} = \{\mathbf{y}_t^{\text{gt}}\}_{t=1}^{T_f}$。如果让全部 $K$ 个预测头同时向同一个 $\mathbf{Y}^{\text{gt}}$ 回归，$K$ 条轨迹又会全部坍缩成同一条均值线。

工业界与主流论文统一采用 **Winner-Takes-All（WTA，亦称 Variety Loss）回归 + 正样本模态分类**的联合损失：

1. **正样本模态指派 $k^*$**：
    - **有预定义锚点（Anchor-based，如 MultiPath）**：事先在训练集局部归一化轨迹空间用 k-means 聚类或均匀采样固定 $K$ 条原型锚点轨迹 $\{\mathbf{A}_k\}_{k=1}^K$，按锚点与真值的欧氏距离硬指派唯一赢家 $k^* = \arg\min_{k} \sum_{t=1}^{T_f} \|\mathbf{a}_{k,t} - \mathbf{y}_t^{\text{gt}}\|_2^2$；网络只预测相对锚点的残差偏移 $\hat{\boldsymbol{\mu}}_{k,t} = \mathbf{a}_{k,t} + \Delta\boldsymbol{\mu}_{k,t}(\mathbf{X})$。
    - **无锚点动态匹配（Anchor-free / Query-based，如 LaneGCN、HiVT）**：直接取当前前向预测中终点误差（或全程平均误差）最小的模态为赢家 $k^* = \arg\min_{k} \|\hat{\boldsymbol{\mu}}_{k,T_f} - \mathbf{y}_{T_f}^{\text{gt}}\|_2$。
2. **WTA 负对数似然回归 + 分类总损失**：

    $$
    \mathcal{L} = \underbrace{-\log p_{k^*}(\mathbf{X})}_{\mathcal{L}_{\text{cls}}} + \lambda \underbrace{\left(-\frac{1}{T_f}\sum_{t=1}^{T_f} \log \phi\big(\mathbf{y}_t^{\text{gt}} \mid \hat{\boldsymbol{\mu}}_{k^*, t}, \hat{\boldsymbol{\Sigma}}_{k^*, t}\big)\right)}_{\mathcal{L}_{\text{reg}}}
    $$

    - **训练与推理梯度路径差异**：训练反向传播时，**只有赢家模态 $k^*$ 的回归分支获得非零坐标梯度**，其余 $k \neq k^*$ 的回归头梯度严格为零（不会被强行拉向当前单次真值，从而保住各自负责的未来分支）；而在分类分支 $\mathcal{L}_{\text{cls}}$ 中，$k^*$ 的 logit 被推高，其余 $K-1$ 个未命中模态通过 `softmax` 分母获得负梯度压低权重。QCNet（CVPR 2023 `Sec. 3.4`）还进一步在分类混合似然损失中对位置和尺度做 `stop-gradient`，防止分类误差反向拽偏稀有模态的轨迹几何。
    - **为什么纯无先验 `Min-of-K` 容易死掉几个头**：若不引入空间锚点或空间意图查询先验，随机初始化恰好离数据中心稍近的 1–2 个预测头会在早期包揽几乎所有样本的 $k^*$，越训越准、越准越抢单；其余头永远分不到梯度而沦为“僵尸头”。MultiPath Figure 2(e) 在三岔路口合成实验上连续跑 5 次随机初始化 × 4 组学习率，纯 `Min-of-K`（$K=5$）全部坍缩到仅剩 1–2 个活跃模态。

## 四、手算算例：一次 WTA 前向指派与损失回传

设单步简化未来终点（$T_f = 1$）在局部坐标系下的真值为 $\mathbf{y}^{\text{gt}} = (12.0,\ 3.5)\text{ m}$（左前方变道）。模型含 $K=3$ 个模态头，某次前向输出均值 $\hat{\boldsymbol{\mu}}_k$、固定各向同性拉普拉斯尺度 $b = 0.5\text{ m}$ 及分类 logits $\mathbf{z} = [1.2,\ 1.5,\ -0.3]^\top$：

| 模态 $k$ | 预测位置 $\hat{\boldsymbol{\mu}}_k$ | 分类 Logit $z_k$ | Softmax 概率 $p_k$ | 相对真值 $L_2$ 距离 | 回归梯度是否回传 |
|---:|---|---:|---:|---:|---|
| $k=1$（左变道） | $(12.4,\ 3.2)\text{ m}$ | $1.2$ | $0.3887$ | **$0.50\text{ m}$（赢家 $k^*=1$）** | **是** |
| $k=2$（直行） | $(14.0,\ 0.0)\text{ m}$ | $1.5$ | $0.5246$ | $4.03\text{ m}$ | 否（保护直行分支） |
| $k=3$（右变道） | $(10.0,\ -3.5)\text{ m}$ | $-0.3$ | $0.0867$ | $7.28\text{ m}$ | 否（保护右变道分支） |

逐项核算损失数值：

1. **分类概率与交叉熵**：$\sum_j e^{z_j} = e^{1.2} + e^{1.5} + e^{-0.3} \approx 3.3201 + 4.4817 + 0.7408 = 8.5426$，赢家 $k^*=1$ 当前仅排第二（$p_1 = 3.3201 / 8.5426 \approx 0.3887$，低于直行模态的 $0.5246$）。分类损失为：

    $$
    \mathcal{L}_{\text{cls}} = -\ln(0.3887) \approx 0.9451
    $$

    对 logits 的梯度为 $\frac{\partial \mathcal{L}_{\text{cls}}}{\partial \mathbf{z}} = \mathbf{p} - \mathbf{e}_1 = [-0.6113,\ +0.5246,\ +0.0867]^\top$，推动 $z_1$ 上升、$z_2$ 下降。
2. **赢家拉普拉斯 NLL 回归损失**：二维独立拉普拉斯密度 $\phi(\mathbf{y} \mid \boldsymbol{\mu}, b) = \frac{1}{(2b)^2}\exp\left(-\frac{|y_x-\mu_x| + |y_y-\mu_y|}{b}\right)$。对 $k^*=1$，$|12.0 - 12.4| + |3.5 - 3.2| = 0.4 + 0.3 = 0.7\text{ m}$，当 $b = 0.5\text{ m}$ 时 $2\ln(2b) = 2\ln(1.0) = 0$，故：

    $$
    \mathcal{L}_{\text{reg}} = 2\ln(2b) + \frac{|\Delta x| + |\Delta y|}{b} = 0 + \frac{0.7}{0.5} = 1.4000
    $$

3. **评测错觉警示**：在这一帧输出上，若只查概率第一名（Top-1 模态 $k=2$），终点误差高达 **$4.03\text{ m}$**；但若计算允许事后看真值挑最优的 `minFDE_3`，指标立刻变成漂亮的 **$0.50\text{ m}$**。`minFDE_K` 很低只证明“候选篮子里装进了接近真值的那条轨迹”，绝不代表模型事前已经把它排到了第一名（详见 [049 预测指标](049-prediction-metrics.md)）。

## 五、一手论文证据锚点

- **MultiPath（Chai 等，CoRL 2019，`arXiv:1910.05449v1`）**：第 3 节式 (1)–(3) 提出静态轨迹锚点上的离散意图分布 + 时步条件高斯残差 GMM，只需一次前向推理即可获得解析似然与 $K$ 条 MAP 轨迹。第 4.3 节 Table 1 在 $385$ 万真实驾驶片段（$80\text{ m}\times 80\text{ m}$ 顶视 $15$ 通道输入，预测 $6\text{ s}$ / $30$ 帧）上对比显示：单模态回归 `Regression μ` 的 `ADE` 为 $1.17\text{ m}$；无预设锚点的 `Min-of-K μ` 因模式坍缩 `minADE_5` 停在 $0.87\text{ m}$（且调大到 $K=15$ 也仅 $0.86\text{ m}$，完全无法继续扩展覆盖）；而带预聚类锚点的 `MultiPath μ`（$K=64$）将 `minADE_5` 压低至 **$0.58\text{ m}$**、`minADE_15` 达 **$0.46\text{ m}$**，`MultiPath μ, Σ`（$K=16$）将对数似然从单模态高斯回归的 $3.64\text{ nats}$ 提升至 **$4.37\text{ nats}$**，同时避免了 CVAE 采样法 $5$ 次训练中有 $1$ 次彻底发散（`CVAE` 全均值 `minADE_5 = 1.82 ± 2.35 m`）的不确定性。

## 六、失效边界与工程代价

1. **固定锚点集的覆盖盲区与地域偏置**：k-means 锚点受训练集频率支配（如北美右行数据集中左转弯半径普遍大于右转弯，见 MultiPath 附录 C Figure 9），在急掉头、倒车或临时绕障等长尾机动上若无邻近锚点，残差回归偏移过大仍会失真。
2. **概率归一化不等于概率校准，更不等于完备覆盖**：$\sum_{k=1}^K p_k = 1$ 只是 `softmax` 的代数恒等式。若 $K=6$ 条轨迹全部沿着直行车道微调快慢、漏掉了“横穿掉头”分支，这 $6$ 条直行轨迹的概率加和照样等于 $100\%$（见 [048 分布外行为](048-ood-behavior.md)）。
3. **单车多模态不具备多车联合相容性**：给场景里 $10$ 辆车各自独立输出 $6$ 条边缘候选轨迹，直接做笛卡尔积会产生 $6^{10} \approx 6.05 \times 10^7$ 种组合，且极易拼出“两车同时抢占同一路口物理空间”的自相矛盾场景，这正是 [045 联合预测](045-joint-prediction.md) 要解决的问题。

---

- **对应导论章节**：[主书第 5 章：运动预测与多智能体交互](../book/index.md#chapter-05) · [核心术语速查](../glossary.md)
- **上一篇**：[041 运动学预测：恒速、加速度与转弯](041-kinematic-prediction.md) · **下一篇**：[043 意图与目标：从线索到目标条件轨迹](043-intent-goals.md) · [返回百篇总目录](../catalog.md)
