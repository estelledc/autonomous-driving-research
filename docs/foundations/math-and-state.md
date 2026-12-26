# 自动驾驶数学与状态速查：物理量纲、刚体变换、张量布局与优化符号

自动驾驶论文将物理世界中的道路、传感器与车辆动作编码为向量、矩阵、多维张量、条件分布和受约束优化问题。阅读公式时，最高效的办法不是死记符号表，而是逐项核对**物理量纲、参考坐标系、数据对应时刻以及优化的目标变量**。

## 一、三个时间尺度：采样频率、链路延迟与预测时域

同一篇系统论文里常同时出现三个带时间单位的参数，它们描述完全不同的物理过程：

| 参数写法 | 物理含义 | 常见误读纠正 |
|---|---|---|
| 更新频率 $f = 10\text{ Hz}$ | 模块每秒输出 $10$ 次结果，相邻两次输出间隔 $\Delta t = 0.1\text{ s}$ | 流水线吞吐率 $10\text{ Hz}$ **不等于**单帧端到端处理延迟小于 $0.1\text{ s}$（多级流水线可并行排队） |
| 端到端延迟 $\tau_d = 0.15\text{ s}$ | 从传感器完成曝光 $t_{\text{exp}}$ 到执行器产生响应 $t_{\text{act}}$ 经过的墙钟时间 | 必须在论文中查清计时起点与终点；仅报告 GPU 网络前向 $20\text{ ms}$ 会漏掉传输、排队与底盘滞后 |
| 规划/预测时域 $T_h = 3.0\text{ s}$ | 单次输出轨迹向未来延伸的时间跨度（如 $0.5\text{ s}$ 一点共 $6$ 个路点） | 预测未来 $3\text{ s}$ **绝不等于**闭眼盲开 $3\text{ s}$；滚动重规划每 $0.1\text{ s}$ 就会用新观测覆盖剩余旧计划 |

量纲换算是一切运动学核算的起点。例如高速巡航车速 $v = 108\text{ km/h} = \frac{108 \times 1000\text{ m}}{3600\text{ s}} = 30\text{ m/s}$；若感知到控制的端到端数据年龄为 $\tau_d = 0.15\text{ s}$，车辆在拿到结果前已向前驶出 $v \tau_d = 4.5\text{ m}$。任何多传感器空间融合若不做时间戳对齐（详见 [016 时间同步](../topics/016-time-sync.md)与 [087 实时延迟](../topics/087-realtime-latency.md)），在高速下都会产生米级错位。

## 二、参考坐标系与二维刚体变换 $SE(2)$

脱离参考坐标系讨论一组坐标数字没有任何几何意义。按车载通用右手系约定（[ROS REP 103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst)），平面车体坐标系 $B$ 以车辆后轴中心为原点，$+x_B$ 指向车头前方，$+y_B$ 指向车身正左方（单位：$\text{m}$）。

设自车后轴中心在固定全局地图系 $W$ 中的平移位置为 $\mathbf{t}_{WB} = [x_0, y_0]^T$，车头相对于地图 $+x_W$ 轴逆时针旋转的航向角（Yaw）为 $\psi$。车体系下某障碍物点 $\mathbf{p}_B = [x_B, y_B]^T$ 变换到全局地图系 $\mathbf{p}_W = [x_W, y_W]^T$ 的二维刚体变换公式为：

$$\mathbf{p}_W = R(\psi)\,\mathbf{p}_B + \mathbf{t}_{WB}, \qquad R(\psi) = \begin{bmatrix} \cos\psi & -\sin\psi \\ \sin\psi & \cos\psi \end{bmatrix} \in SO(2)$$

旋转矩阵 $R(\psi)$ 满足正交性质 $R(\psi)^T R(\psi) = I_2$ 且 $\det R(\psi) = +1$，因此其逆矩阵直接等于转置矩阵 $R(\psi)^{-1} = R(\psi)^T = R(-\psi)$。从全局地图系反求车体系坐标时，**必须先减去车体原点平移，再左乘 $R(\psi)^T$**：

$$\mathbf{p}_B = R(\psi)^T (\mathbf{p}_W - \mathbf{t}_{WB})$$

**数值推演（任意角 $\psi = 30^\circ$）**：设自车位于地图 $\mathbf{t}_{WB} = [50, 20]^T\text{ m}$，航向角 $\psi = 30^\circ$（$\cos 30^\circ \approx 0.8660, \sin 30^\circ = 0.5$）。激光雷达在车头正前方 $10\text{ m}$、偏左 $4\text{ m}$ 处测得路沿点 $\mathbf{p}_B = [10, 4]^T\text{ m}$：

1. **先旋转方向向量**：

    $$R(30^\circ)\mathbf{p}_B = \begin{bmatrix} 0.8660 & -0.5 \\ 0.5 & 0.8660 \end{bmatrix}\begin{bmatrix} 10 \\ 4 \end{bmatrix} = \begin{bmatrix} 8.660 - 2.0 \\ 5.0 + 3.464 \end{bmatrix} = \begin{bmatrix} 6.660 \\ 8.464 \end{bmatrix}\text{ m}$$

2. **再叠加车体地图原点**：

    $$\mathbf{p}_W = \begin{bmatrix} 6.660 \\ 8.464 \end{bmatrix} + \begin{bmatrix} 50 \\ 20 \end{bmatrix} = \begin{bmatrix} 56.660 \\ 28.464 \end{bmatrix}\text{ m}$$

若忽略旋转直接相加 $\mathbf{p}_B + \mathbf{t}_{WB} = [60, 24]^T\text{ m}$，落点会产生 $\sqrt{(60-56.66)^2 + (24-28.464)^2} \approx 5.58\text{ m}$ 的横向偏置，足以把路边护栏错投进主车道中央。

工程系统还严格区分两套世界参考系（[ROS REP 105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)）：局部里程计系 `odom` 由轮速与 IMU 连续积分生成，保证短时平滑无跳变但随里程缓慢漂移，供底层控制器做高频微分与轨迹跟踪；全局地图系 `map` 融合 GNSS 或高精地图匹配消除累积漂移，但定位修正瞬间会产生分米级离散跳变，绝不能直接对 `map` 坐标做差分求车速（完整三维齐次变换矩阵 $SE(3)$ 算例见[场景课 2：左转刚体变换](business/02-coordinates.md)与 [018 坐标专题](../topics/018-coordinate-frames.md)）。

## 三、从状态向量到多轴张量（Tensor Shapes）

单条预测轨迹在 $T$ 个离散未来时刻上记录状态分量（例如二维位置 $[x_t, y_t]$，或扩展状态 $[x_t, y_t, \cos\psi_t, \sin\psi_t, v_t]$），构成形状为 `[T, D]` 的二维矩阵。当网络在一次前向计算中批量处理 $B$ 个场景、为每个目标输出 $K$ 条多模态候选轨迹时，数据组织为四阶张量 $\hat{Y} \in \mathbb{R}^{B \times K \times T \times D}$：

| 轴序号与符号 | 示例取值 | 物理含义与切片维度变化 |
|---|---|---|
| 第 0 轴 `B` (Batch) | $B = 2$ | 并行处理的独立场景样本数；取 `Y[0]` 得单场景 `[3, 6, 2]` |
| 第 1 轴 `K` (Modes) | $K = 3$ | 同一目标的多模态候选分支数；取 `Y[0, 1]` 得第 2 条候选轨迹 `[6, 2]` |
| 第 2 轴 `T` (Horizon) | $T = 6$ | 未来离散时间步（如 $0.5\text{ s} \sim 3.0\text{ s}$）；取 `Y[0, 1, 5]` 得 $3.0\text{ s}$ 终点坐标 `[2]` |
| 第 3 轴 `D` (State Dim) | $D = 2$ | 每个路点的物理字段（如 $[x, y]$，单位 $\text{m}$） |

阅读架构图或开源代码时，必须核对轴排列顺序是 `[B, K, T, D]` 还是时间优先的 `[T, B, K, D]`。两个形状为 `[4, 4, 2]` 的张量如果弄反了候选轴 $K=4$ 与时间轴 $T=4$，矩阵运算不会报维度错误，但会把跨模态的点连成折线求速度，算出完全荒谬的物理量。

## 四、范数、距离量纲与轨迹误差聚合

给定时刻 $t$ 的预测二维位置 $\hat{\mathbf{p}}_t = [\hat{x}_t, \hat{y}_t]^T$ 与真实参考位置 $\mathbf{p}_t = [x_t, y_t]^T$，误差向量为 $\mathbf{e}_t = \hat{\mathbf{p}}_t - \mathbf{p}_t = [\Delta x_t, \Delta y_t]^T$。论文中常用的三种度量尺度量纲截然不同：

1. **欧氏距离（$\ell_2$ 范数）**：$\|\mathbf{e}_t\|_2 = \sqrt{\Delta x_t^2 + \Delta y_t^2}$，单位为**米（$\text{m}$）**。例如 $\mathbf{e}_t = [3, 4]^T\text{ m}$ 时，$\|\mathbf{e}_t\|_2 = 5\text{ m}$。
2. **平方欧氏误差（Squared $\ell_2$）**：$\|\mathbf{e}_t\|_2^2 = \Delta x_t^2 + \Delta y_t^2 = 25\text{ m}^2$，单位为**平方米（$\text{m}^2$）**，常用于训练损失（处处光滑可导且对大偏差施加更大梯度），但绝不能直接当作米数汇报。
3. **曼哈顿距离 / Smooth L1**：$\|\mathbf{e}_t\|_1 = |\Delta x_t| + |\Delta y_t| = 7\text{ m}$，在误差较大时梯度恒定为 $\pm 1$，对标注野值（Outliers）比平方损失更稳健。

沿时间轴 $t = 1, \dots, T$ 聚合单条轨迹的欧氏距离，即得标准开环位移指标（详见 [049 预测指标](../topics/049-prediction-metrics.md)）：

$$\text{ADE} = \frac{1}{T} \sum_{t=1}^T \|\hat{\mathbf{p}}_t - \mathbf{p}_t\|_2, \qquad \text{FDE} = \|\hat{\mathbf{p}}_T - \mathbf{p}_T\|_2$$

若 $T=4$ 个时刻的逐点距离误差依次为 $[0.5, 1.0, 1.5, 3.0]\text{ m}$，则全时段均值 $\text{ADE} = 1.5\text{ m}$，终点误差 $\text{FDE} = 3.0\text{ m}$。注意 ADE 与 FDE 只度量预测点到日志参考点的几何距离，不直接检查车体矩形包络是否擦碰路沿或邻车。

## 五、条件概率、动作依赖与期望代价敏感性

不确定性建模必须显式写出条件集合。在交互汇入或遮挡路口，旁车未来行为 $Y$ 不仅取决于历史观测 $O$，还取决于自车即将采取的候选动作 $A$（详见 [046 动作条件预测](../topics/046-action-conditioned-prediction.md)）：

$$P(Y = \text{让行} \mid O, A = \text{果断切入}) \neq P(Y = \text{让行} \mid O, A = \text{原地等待})$$

设在公交站盲区场景下，令未知事件“盲区有行人横穿”的条件概率为 $p = P(E = 1 \mid O) \in [0, 1]$，无人概率为 $1 - p$。对比自车两种候选动作的代价矩阵（数值代表风险与通行耗时综合损失）：

| 自车候选动作 $A$ | 有人横穿（概率 $p$）的代价 | 无人横穿（概率 $1-p$）的代价 | 条件期望代价 $\mathbb{E}[C(A) \mid O]$ |
|---|---:|---:|---|
| $A_1$：维持原速通过 | $100$ | $0$ | $100p$ |
| $A_2$：预防性减速备刹 | $10$ | $2$ | $10p + 2(1 - p) = 2 + 8p$ |

当 $p = 0.10$ 时，$\mathbb{E}[C(A_1)] = 10 > \mathbb{E}[C(A_2)] = 2.8$，期望准则选择预防性减速。令两项期望相等求解决策翻转临界点：

$$100p = 2 + 8p \implies p^* = \frac{2}{92} = \frac{1}{46} \approx 0.02174$$

只要感知或先验模型把盲区行人概率低估到 $2.17\%$ 以下，纯期望最小化就会切回高速直穿。正因神经网络输出的置信度在长尾场景下极易失准（Uncalibrated），安全关键规划器不能仅靠软期望加权，还必须叠加可见性盲区速度上限等硬安全约束。

## 六、区分三种最优化：训练损失、在线规划代价与离线评测指标

外观相似的目标函数，因下方求极小的决策变量不同，运行在系统完全不同的生命周期里：

| 优化形式 | 决策变量与可行域 | 运行时机与物理职责 |
|---|---|---|
| $\theta^* = \arg\min_{\theta} \mathcal{L}(\theta; \mathcal{D}_{\text{train}})$ | 神经网络权重参数 $\theta$ | **离线训练期**：在海量样本上通过梯度下降拟合映射规律，车端部署后 $\theta^*$ 固定 |
| $\tau^* = \arg\min_{\tau \in \mathcal{F}(x_t)} J(\tau; x_t, \hat{Y})$ | 当前时刻未来几秒的控制/轨迹 $\tau$ | **车端在线运行期（如每 $100\text{ ms}$ 一次）**：在满足动力学与避碰硬约束集 $\mathcal{F}(x_t)$ 内求解当次最优动作（详见 [054 优化规划](../topics/054-optimization-planning.md)） |
| $M(\pi) = \frac{1}{N}\sum_{i=1}^N m(\tau_i, \mathcal{E}_i)$ | 无优化变量（纯统计求值） | **离线验证/仿真评测期**：固定策略与测试协议统计碰撞率、完成率与舒适度，严禁把测试集指标反传进训练 |

提醒两个高频符号细节：$\min_{\tau} J(\tau)$ 返回的是**最小代价值（标量分数）**，而 $\arg\min_{\tau} J(\tau)$ 返回的是**取得该最小值的轨迹 $\tau^*$ 本身**；此外，在软代价 $J(\tau)$ 中给碰撞项乘一个大权重（如 $w_{\text{coll}} = 1000$）仍然允许极端情况下用碰撞去交换其他巨大代价项，在数学上不等价于硬不等式约束 $\tau \in \mathcal{F}_{\text{free}}$。

## 七、常用数学符号速查表

| 论文常见符号 | 读法与核查要点 |
|---|---|
| $\sum_{t=1}^T x_t$ / $\frac{1}{N}\sum_{i=1}^N$ | 离散求和 / 均值；先查清是对**时间步 $t$、目标数 $M$、模态 $k$ 还是样本批次 $B$** 归约，以及是否剔除了无效掩码项 |
| $\mathbb{E}_{x \sim p}[\cdot]$ | 按概率分布 $p$ 求期望；查清 $p$ 是经验数据集分布、高斯先验还是当前策略采样分布 |
| $\mathbf{p} \in \mathbb{R}^3,\; T \in SE(3)$ | 三维实向量 / 三维刚体位姿变换群（含 $3\times 3$ 旋转 $R \in SO(3)$ 与平移 $\mathbf{t} \in \mathbb{R}^3$） |
| $\lVert\mathbf{v}\rVert_2,\; \lVert\mathbf{r}\rVert_\Omega^2$ | 欧氏范数 $\sqrt{\mathbf{v}^T\mathbf{v}}$ / 马氏加权范数平方 $\mathbf{r}^T \Omega \mathbf{r}$（其中信息矩阵 $\Omega = \Sigma^{-1}$） |
| $\nabla_\theta \mathcal{L}$ 或 $\frac{\partial \mathcal{L}}{\partial \theta}$ | 损失对参数向量的梯度，指向 $\mathcal{L}$ 局部上升最快的方向；梯度下降沿 $-\nabla_\theta \mathcal{L}$ 更新 |
| $\odot$ | 哈达玛积（Hadamard Product），即两个同形状张量按对应元素逐一相乘 |

---

**继续阅读：** [深度学习与驾驶论文阅读速查](models-and-papers.md) · [六个工程业务场景课](business/index.md) · [十二章主书](../book/index.md#chapter-01)
