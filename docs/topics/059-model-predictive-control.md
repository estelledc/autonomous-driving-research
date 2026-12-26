# 059 模型预测控制：滚动优化的机制

前方 $25\text{ m}$ 处是一道急弯，同时方向盘转向电机的最大物理转速被限制在 $\dot{\delta}_{\max} = 30^\circ/\text{s}$。反应式几何控制器（如 Stanley 或 PID，见 [058 轨迹跟踪](058-trajectory-tracking.md)）只盯着脚下这一点的误差，等车头压到入弯点才下令打满方向，受转向电机转速限制，轮子花 $0.5\text{ s}$ 才转到位，车身早已冲出外侧车道线；反过来，如果一次性算好未来 $3.0\text{ s}$ 的开环控制序列闭眼执行到底，路面一阵横风或轮胎侧偏刚度偏差就会随时间不断累积偏航。

模型预测控制（Model Predictive Control, MPC）把**“沿动力学模型向前推演 $N$ 步受约束二次规划（QP）”**与**“仅执行第 $0$ 步最优动作、下一周期拿实测新状态重算（Receding Horizon）”**合二为一：既能看见 $1.5\text{ s}$ 后的弯道曲率而提前柔和打方向，又能每 $20\text{ ms}$ 用真实反馈刷新起点抵消扰动。

## 一、横向跟踪误差离散线性时变（LTV）状态空间与 QP 矩阵展开

直接在全局 $(X, Y, \psi)$ 非线性动力学上每 $20\text{ ms}$ 解一次非凸 NLP 代价昂贵。工业界车端横向控制（以 Autoware Universe `autoware_mpc_lateral_controller` 标准实现为例）普遍沿参考轨迹建立**线性时变（Linear Time-Varying, LTV）跟踪误差状态空间**，并显式把转向执行器一阶滞后状态 $\delta$ 纳入状态向量！

### 1. 五维误差状态向量与离散 LTV 转移方程
在第 $i \in \{0, 1, \dots, N-1\}$ 个预测步（预测步长 $\Delta t$，时域 $T_p = N \Delta t$，该步参考车速 $v_{x,i}$、参考曲率 $\kappa_{\text{ref},i}$ 均由参考轨迹给定），定义状态向量 $\mathbf{x}_i \in \mathbb{R}^5$ 与标量控制输入 $u_i \in \mathbb{R}$：

$$
\mathbf{x}_i = \begin{bmatrix} e_{y,i} & \dot{e}_{y,i} & e_{\psi,i} & \dot{e}_{\psi,i} & \delta_i \end{bmatrix}^\top, \qquad u_i = \delta_{\text{cmd},i}
$$

其中 $e_y$ 为横向误差，$e_\psi$ 为航向误差，$\delta_i$ 为轮端实际转角（满足 $\dot{\delta} = \frac{\delta_{\text{cmd}} - \delta}{\tau_s}$），$u_i = \delta_{\text{cmd},i}$ 为控制器下发的目标转角。结合二自由度线性轮胎动力学（见 [057 车辆模型](057-vehicle-models.md)，低速段则退化为运动学矩阵）并在步长 $\Delta t$ 上做双线性（Tustin）或零阶保持离散化，得到每步系数随 $v_{x,i}$ 时变的线性仿射状态转移方程：

$$
\mathbf{x}_{i+1} = \mathbf{A}_i \mathbf{x}_i + \mathbf{B}_i u_i + \mathbf{W}_i \kappa_{\text{ref},i}, \qquad \mathbf{x}_0 = \hat{\mathbf{x}}_{\text{comp}}
$$

注意已知未来各步参考曲率序列 $\{\kappa_{\text{ref},0}, \dots, \kappa_{\text{ref},N-1}\}$ 直接通过扰动矩阵 $\mathbf{W}_i$ 进入未来状态递推——**这就是 MPC 无需手工凑前馈增益、就能根据前方弯道曲率自动提前准备转向角的数学根源**。

### 2. 多步预测堆叠矩阵与受约束二次规划（QP）形式
将未来 $N$ 步状态与控制堆叠为大向量 $\mathbf{X} = [\mathbf{x}_1^\top, \dots, \mathbf{x}_N^\top]^\top \in \mathbb{R}^{5N}$、$\mathbf{U} = [u_0, \dots, u_{N-1}]^\top \in \mathbb{R}^N$、$\mathbf{K}_{\text{ref}} = [\kappa_{\text{ref},0}, \dots, \kappa_{\text{ref},N-1}]^\top \in \mathbb{R}^N$。沿状态方程递推展开可得稠密线性预测关系（或保留 $\mathbf{X}, \mathbf{U}$ 为联合变量构造带状稀疏等式矩阵交 OSQP 求解）：

$$
\mathbf{X} = \bar{\mathbf{A}}\,\mathbf{x}_0 + \bar{\mathbf{B}}\,\mathbf{U} + \bar{\mathbf{W}}\,\mathbf{K}_{\text{ref}}
$$

最小化含状态跟踪误差、控制幅值、**相邻步转向速率差分 $\Delta u_i = u_i - u_{i-1}$** 与终端状态代价 $\mathbf{Q}_f \succeq 0$ 的二次目标，并同时满足转角物理饱和与转向角速度硬约束：

$$
\min_{\mathbf{U}} \ J = \mathbf{x}_N^\top \mathbf{Q}_f \mathbf{x}_N + \sum_{i=0}^{N-1} \Big( \mathbf{x}_i^\top \mathbf{Q} \mathbf{x}_i + R\, u_i^2 + R_\Delta (u_i - u_{i-1})^2 \Big)
$$

$$
\text{s.t.} \quad |u_i| \le \delta_{\max}, \qquad |u_i - u_{i-1}| \le \dot{\delta}_{\max}\,\Delta t, \qquad |e_{y,i}| \le e_{y,\text{corridor},i} + \epsilon_i
$$

注意时间步长与差分约束的耦合关系：若把预测步长 $\Delta t$ 从 $0.10\text{ s}$ 加密到 $0.05\text{ s}$ 而总步数 $N=30$ 不变，预测视野就从 $3.0\text{ s}$ 砍半缩水成 $1.5\text{ s}$，且每步允许转角变化上限 $\dot{\delta}_{\max}\Delta t$ 必须同步减半！

## 二、车端生死线：纯延迟前向初态补偿、执行器死区与求解耗时账本

在实车上跑 MPC，**不加延迟补偿调出来的增益比简单 PID 画龙还要剧烈**。原因在于从定位传感器采样、预处理、OSQP 迭代求解、CAN 总线报文排队，到底层转向柱电机克服静摩擦真正开始动作，存在不可忽视的端到端纯延迟 $\tau_d$（量产线控底盘典型 $\tau_d \approx 80\text{–}160\text{ ms}$）。

```mermaid
flowchart LR
  A["当前传感器测量状态 x̂(t₀)"] --> B["读取环形缓冲区中尚未生效的历史指令队列 {u_hist}"]
  B --> C["沿车辆模型前向积分 τ_d 秒 → 预测生效时刻初态 x₀ = x̂(t₀ + τ_d)"]
  C --> D["构建 LTV-QP 并在周期死线内求解 U* = [u₀*, ..., u_{N-1}*]ᵀ"]
  D --> E["仅取出首步 u₀* → 叠加转向机械死区补偿 → 写入历史队列并下发 CAN"]
```

1. **纯延迟 $\tau_d$ 的历史输入前向积分补偿（Input Delay Compensation）**：
    假设当前时刻为 $t_0$，由于存在纯延迟 $\tau_d$，我们在本周期算出来的控制量 $u_0^*$ 要等到未来时刻 **$t_0 + \tau_d$** 才能真正作用到车轮上！而在 $[t_0,\ t_0 + \tau_d]$ 这段真空期里，车轮实际正在执行的是我们在过去 $[t_0 - \tau_d,\ t_0]$ 期间已经发出去的历史指令队列（全部保存在控制器环形内存缓冲区里）。因此，**绝对不能把 $t_0$ 的测量状态 $\hat{\mathbf{x}}(t_0)$ 直接当成 QP 的初态 $\mathbf{x}_0$**，必须先用存储的历史指令队列沿状态方程从 $t_0$ 前向递推积分 $\tau_d$ 秒，算出 $\hat{\mathbf{x}}(t_0 + \tau_d)$ 作为 QP 的真实起点 $\mathbf{x}_0$，并从参考轨迹的 $t_0 + \tau_d$ 处对齐截取 $\mathbf{K}_{\text{ref}}$。
2. **转向执行器机械死区（Deadband）与摩擦滞回**：
    底层转向齿轮齿条与助力柱存在约 $\delta_{\text{db}} \approx 0.1^\circ\text{–}0.3^\circ$（方向盘端约 $1.5^\circ\text{–}4^\circ$）的静摩擦死区：当 $|u_0^* - \delta| < \delta_{\text{db}}$ 时车轮纹丝不动，误差慢慢积累到跨过死区阈值那一刻车轮又猛跳一下，形成持续左右摆动的**极限环自激振荡（Limit Cycle）**。工程上需辨识死区宽度做平滑光滑逆补偿（如 `tanh` 软死区前馈），同时在底层电机环保留角速度阻尼抑制高频抖振。

## 三、手算算例：两步滚动抗扰推演与 $120\text{ ms}$ 延迟无补偿失稳账本

### 算例 1：两步滚动优化为何不照搬上一轮算好的第二步？
用一维离散系统 $x_{i+1} = x_i + u_i$ 手算滚动机制。设预测时域 $N = 2$ 步，无约束二次代价 $J = x_2^2 + u_0^2 + u_1^2$。
代入 $x_2 = x_0 + u_0 + u_1$，令偏导为零：

$$
\frac{\partial J}{\partial u_0} = 2(x_0 + u_0 + u_1) + 2 u_0 = 0, \qquad \frac{\partial J}{\partial u_1} = 2(x_0 + u_0 + u_1) + 2 u_1 = 0
$$

唯一全局解析解为 $u_0^* = u_1^* = -\frac{1}{3}x_0$（预测末端 $x_2 = \frac{1}{3}x_0$）。
- **$k=0$ 轮（初态 $x_0 = 1.50$）**：算得两步计划 $(u_{0|0}^*, u_{1|0}^*) = (-0.50,\ -0.50)$，预计状态走 $1.50 \to 1.00 \to 0.50$。**系统只下发首步 $u_0 = -0.50$**；
- **注入路面横风扰动 $+0.20$**：到 $k=1$ 时刻实测新状态没有落到预计的 $1.00$，而是被吹偏到了 $\hat{x}_1 = 1.50 - 0.50 + 0.20 = \mathbf{1.20}$；
- **$k=1$ 轮滚动重算**：以 $\hat{x}_1 = 1.20$ 为新起点再看未来两步，立刻求得新首步指令 $u_{0|1}^* = -\frac{1}{3}(1.20) = \mathbf{-0.40}$！同时注意：即便**没有任何外部扰动**（$\hat{x}_1 = 1.00$），新一轮向后滑动了一步预测窗重算给出的是 $u_{0|1}^* = -\frac{1}{3} \approx -0.333$，依然不同于旧计划里的第二步 $-0.50$——因为有限时域末端没有加匹配无限时域 Riccati 解的终端代价权重 $Q_f = \frac{1+\sqrt{5}}{2} \approx 1.618$（验证：若加上终端权重 $Q_f x_2^2$，无扰动下的滚动计划就会与无限时域 LQR 增益完全时间一致！）。

### 算例 2：控制周期 $20\text{ ms}$ 下的超时陷阱与 $120\text{ ms}$ 纯延迟空间错位
设高速巡航 $v_x = 25.0\text{ m/s}$（$90\text{ km/h}$），横向控制周期设定为 $T_c = 20\text{ ms}$（$50\text{ Hz}$）：
1. **求解器单项达标不等于端到端准时**：若状态同步与 LTV 矩阵线性化耗时 $5\text{ ms}$、OSQP 在多约束激活的最坏尾延迟（p99）下耗时 $14\text{ ms}$、后处理与总线打包耗时 $4\text{ ms}$，单轮总计算耗时达 $23\text{ ms} > 20\text{ ms}$ 死线，直接造成控制丢帧抖动；
2. **$120\text{ ms}$ 总链路纯延迟的位置与航向错位**：加上底层线控转向电机响应延迟后总纯延迟 $\tau_d = 0.120\text{ s}$。在这 $0.120\text{ s}$ 内，车身已向前飞驰了 $25.0 \times 0.120 = \mathbf{3.00\text{ m}}$！若当时车身存在 $e_\psi = 0.05\text{ rad}$（约 $2.86^\circ$）的航向偏差角且未做前向初态预测补偿，等控制指令真正推到车轮上时，横向误差已经额外多漂出了 $\Delta e_y \approx v_x e_\psi \tau_d = 25.0 \times 0.05 \times 0.12 = \mathbf{0.15\text{ m}}$，控制器总是对着 $3\text{ m}$ 以前的过期误差反向猛打，必然激发出左右发散摆振。

## 四、一手工程源码与理论证据锚点

1. **Autoware Universe `autoware_mpc_lateral_controller`**：其算法文档与源码完整实现了含一阶转向时间常数 $\tau_s$ 的离散误差动力学、参考曲率前馈扰动项 $\mathbf{W}_i \kappa_{\text{ref},i}$ 以及基于历史控制队列积分的 `input_delay` 纯延迟状态补偿机制。
2. **终端约束与递归可行性（Borrelli, Bemporad, Morari, *Predictive Control for Linear and Hybrid Systems*）**：“这一轮 QP 有解”绝不自动保证“执行完首步 $u_0^*$ 后下一轮 QP 依然有解”。若预测视野太短（如仅看未来 $0.8\text{ s}$）且未对末端状态施加终端不变集约束 $\mathbf{x}_N \in \mathcal{X}_f$ 或代数 Riccati 终端矩阵 $\mathbf{Q}_f$，MPC 可能会为了眼前几步贴线好看而高速冲向窄弯边缘，把物理无解的烂摊子甩给 $0.8\text{ s}$ 后的下一轮求解器。

## 五、失效边界与工程代价

1. **热启动（Warm Start）在参考轨迹跳变时的污染**：ADMM 求解器（如 OSQP）常复用上一周期的原始/对偶解加速收敛；但当上层行为规划突然从“跟车”切换为“向右借道避障”导致参考线阶跃改变时，旧对偶乘子远离新最优解，热启动反而可能拖慢收敛甚至引发前期数值振荡，发生参考线模式切换时应重置求解器缓存。
2. **超时与不可行时的确定性兜底**：车端实时线程严禁无限等待求解器收敛，必须配置硬迭代/时间上限；一旦捕获 `MAX_ITER` 或 `INFEASIBLE`，立即平滑降级至上一周期有效轨迹的次步移位序列 $u_{1|k-1}^*$ 或无求解失败风险的 Stanley 几何保底控制律（见 [088 降级与最小风险策略](088-degradation.md)）。

---

- **对应导论章节**：[第七章 让计划真正发生：控制与实时反馈](../book/index.md#chapter-07) · [核心术语速查](../glossary.md)
- **上一篇**：[058 轨迹跟踪：横向和纵向控制](058-trajectory-tracking.md) · **下一篇**：[060 舒适性与可执行性：平顺制动与约束耦合](060-comfort-feasibility.md) · [返回百篇总目录](../catalog.md)
