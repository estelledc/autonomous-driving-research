# 041 运动学预测：恒速、加速度与转弯

前车正以 $10\text{ m/s}$ 的车速驶入匝道弯心，或是在红灯前以 $-2\text{ m/s}^2$ 的减速度平稳刹车。如果预测模块直接把当前时刻的速度向量往未来画一条匀速直线，弯道上的前车两秒后就会在预测图里横穿外侧护栏；而如果机械套用恒加速度二次曲线外推到第 $6\text{ s}$，公式又会算出“前车刹停后开始以 $-2\text{ m/s}$ 在路口倒车”。

运动学预测（Kinematic Prediction）不依赖神经网络权重，也不用高精地图语义，而是直接对上游跟踪器估计出的物理运动状态积分外推。它既是毫秒级兜底的安全冗余基线，也是检验复杂深度学习预测器到底在哪些场景真正学到了交互与道路先验的标尺。

## 一、输入状态、坐标系约定与输出契约

运动学预测器位于多目标跟踪（见 [023 目标跟踪](023-tracking.md) 与 [034 卡尔曼滤波](034-kalman-filter.md)）与下游运动规划之间，无需离线训练，仅在在线推理时按固定时间步执行确定性状态转移与协方差传播。

```mermaid
flowchart LR
  A["多帧感知与跟踪滤波"] --> B["统一固定世界系状态 x₀ 与协方差 P₀"]
  B --> C["时间戳对齐 Δt_lag 外推补偿"]
  C --> D["运动学状态转移 (CV / CA / CTRV)"]
  D --> E["未来轨迹序列 {(p̂_m, P_m)} 交付规划"]
```

- **坐标系前提**：所有状态必须先转换到**与自车运动解耦的固定局部世界坐标系**（如 `map` 或 `odom` 系，见 [018 坐标系](018-coordinate-frames.md)）。若把自车车体系（`base_link`）下测得的相对速度直接当成世界速度外推，自车以 $15\text{ m/s}$ 前进并轻微转向时，路边静止的护栏都会被预测成迎面横扫过来的移动障碍物。
- **输入向量与量纲**：针对场景中 $N_a$ 个跟踪目标，在观测截止时刻 $t_0$ 接收状态均值向量与状态协方差矩阵：
    - 平面笛卡尔状态：位置 $\mathbf{p}_0 = [x_0, y_0]^\top$（单位 $\text{m}$），速度向量 $\mathbf{v}_0 = [v_{x0}, v_{y0}]^\top$（单位 $\text{m/s}$），加速度向量 $\mathbf{a}_0 = [a_{x0}, a_{y0}]^\top$（单位 $\text{m/s}^2$）；
    - 极坐标/航向耦合状态：平面速率 $v_0 = \|\mathbf{v}_0\|_2$（单位 $\text{m/s}$），航向角 $\psi_0 \in (-\pi, \pi]$（单位 $\text{rad}$，逆时针为正），横摆角速度（转率）$\omega_0 = \dot{\psi}_0$（单位 $\text{rad/s}$）；
    - 初始估计误差协方差：$\mathbf{P}_0 \in \mathbb{R}^{d_s \times d_s}$（$d_s \in \{4, 5, 6\}$）。
- **输出张量契约**：给定未来预测时域 $T_f$ 个离散采样步 $\tau_m = m \Delta t$（例如 $\Delta t = 0.1\text{ s}$、$T_f = 30$ 对应未来 $3.0\text{ s}$，或 $\Delta t = 0.5\text{ s}$、$T_f = 12$ 对应未来 $6.0\text{ s}$），输出未来高斯轨迹序列：均值张量形状为 `[N_a, T_f, 2]`，位置协方差张量形状为 `[N_a, T_f, 2, 2]`。时间戳必须与坐标严格绑定——两条空间相交的轨迹若到达同一冲突点相差 $3\text{ s}$ 是安全错峰，同时到达则是碰撞。

## 二、三类核心运动学外推方程与物理边界

### 1. 恒速向量模型（CV, Constant Velocity）

CV 模型假设未来时域 $\tau > 0$ 内目标在固定世界系下的**速度向量**保持不变（即速率大小与航向角同时恒定）：

$$
\hat{\mathbf{p}}_{\text{CV}}(\tau) = \mathbf{p}_0 + \mathbf{v}_0 \tau = \begin{bmatrix} x_0 + v_{x0}\tau \\ y_0 + v_{y0}\tau \end{bmatrix}
$$

许多初学者容易把“恒速模型”误读为“车速表读数不变”。实际上，车辆以恒定速率 $10\text{ m/s}$ 沿匝道转弯时，$\|\mathbf{v}(\tau)\|_2 = 10\text{ m/s}$ 虽然没变，但速度分量 $(v_x, v_y)$ 随车头旋转时刻变化，已不再满足 $\mathbf{v}(\tau) = \mathbf{v}_0$。

### 2. 带零速截断的恒加速度模型（CA, Constant Acceleration）

当目标处于明显制动或起步加速阶段时，保留纵向加速度 $a_0$（沿当前航向单位向量 $\mathbf{u}_0 = [\cos\psi_0, \sin\psi_0]^\top$）可刻画速率变化。对于普通前行交通流，车辆刹停在红灯或前车后方时不会自动挂倒挡后退，因此必须施加**零速非负截断（Stopping Clamping）**。设初始切向速率 $v_0 > 0$，切向减速度 $a_0 < 0$，刹停耗时为 $\tau_{\text{stop}} = -v_0 / a_0$，分段外推式为：

$$
\hat{\mathbf{p}}_{\text{CA}}(\tau) = \begin{cases}
\mathbf{p}_0 + \left(v_0 \tau + \dfrac{1}{2} a_0 \tau^2\right)\mathbf{u}_0, & 0 \le \tau < \tau_{\text{stop}} \\[8pt]
\mathbf{p}_0 - \dfrac{v_0^2}{2 a_0}\mathbf{u}_0, & \tau \ge \tau_{\text{stop}}
\end{cases}
$$

工程实现中常见的一处低级 Bug 是“只把输出速度 $\hat{v}(\tau) = \max(0, v_0 + a_0\tau)$ 截断为零，却忘了同步在 $\tau_{\text{stop}}$ 处冻结位置积分公式”，导致输出状态出现“速度为零但坐标仍在往后退”的物理矛盾。

### 3. 恒转率与恒速率模型（CTRV, Constant Turn Rate and Velocity）

针对弯道行驶，假设速率 $v_0$ 与横摆角速度 $\omega_0$ 恒定，则未来时刻航向角为 $\psi(\tau) = \psi_0 + \omega_0 \tau$。在无侧滑质点假设下对 $[\dot{x}(t), \dot{y}(t)]^\top = [v_0\cos\psi(t), v_0\sin\psi(t)]^\top$ 从 $0$ 到 $\tau$ 精确积分：

$$
\hat{\mathbf{p}}_{\text{CTRV}}(\tau) = \begin{cases}
\begin{bmatrix}
x_0 + \dfrac{v_0}{\omega_0}\big(\sin(\psi_0 + \omega_0\tau) - \sin\psi_0\big) \\[8pt]
y_0 + \dfrac{v_0}{\omega_0}\big(\cos\psi_0 - \cos(\psi_0 + \omega_0\tau)\big)
\end{bmatrix}, & |\omega_0| \ge \epsilon_\omega \\[22pt]
\begin{bmatrix}
x_0 + v_0 \tau \cos\psi_0 \\[4pt]
y_0 + v_0 \tau \sin\psi_0
\end{bmatrix}, & |\omega_0| < \epsilon_\omega
\end{cases}
$$

式中分母含 $\omega_0$，直行时 $\omega_0 \to 0$ 直接做浮点除法会触发 `0/0` 数值发散；由泰勒展开 $\sin(\psi_0 + \omega_0\tau) - \sin\psi_0 \approx \omega_0\tau\cos\psi_0$ 可知，代码必须在 $|\omega_0| < \epsilon_\omega$（例如 $10^{-4}\text{ rad/s}$）时平滑切换回直线分支。

## 三、误差放大阶次与不确定性协方差传播

上游跟踪器输入的位置、速度和加速度永远带有观测噪声与滤波残差。设一维初始误差分别为 $\delta p_0, \delta v_0, \delta a_0$，另有通信与处理滞后 $\Delta t_{\text{lag}}$ 未做对齐，则预测窗口 $\tau$ 处的位置总偏差为：

$$
\delta p(\tau) = \delta p_0 - v_0 \Delta t_{\text{lag}} + \tau\,\delta v_0 + \frac{1}{2}\tau^2\,\delta a_0
$$

模型阶数越高，对高阶导数噪声越敏感：速度估计偏高 $0.5\text{ m/s}$ 在 $\tau = 4\text{ s}$ 时线性放大为 $2.0\text{ m}$；而真实匀速行驶的目标若被跟踪器因检测框抖动误估出 $\delta a_0 = +0.5\text{ m/s}^2$ 的伪加速度，在 $\tau = 4\text{ s}$ 时会按平方律凭空制造 $\frac{1}{2} \times 0.5 \times 16 = 4.0\text{ m}$ 的超调偏差。这也是短时跟踪噪声较大时，二阶 CA 模型在长时域（$>3\text{ s}$）的平均误差反而经常劣于一阶 CV 模型的原因。

在概率形式下，以一维近似恒速（连续白噪声加速度驱动，过程噪声功率谱密度为 $q_v$，单位 $\text{m}^2/\text{s}^3$）为例，状态转移矩阵 $\mathbf{F}(\tau) = \begin{bmatrix} 1 & \tau \\ 0 & 1 \end{bmatrix}$，过程噪声协方差 $\mathbf{Q}(\tau) = q_v \begin{bmatrix} \tau^3/3 & \tau^2/2 \\ \tau^2/2 & \tau \end{bmatrix}$。由线性高斯协方差传播 $\mathbf{P}(\tau) = \mathbf{F}(\tau)\mathbf{P}_0\mathbf{F}(\tau)^\top + \mathbf{Q}(\tau)$，未来时刻 $\tau$ 的位置方差为：

$$
\text{Var}[p(\tau)] = \sigma_{p_0}^2 + 2\tau\,\text{Cov}(p_0, v_0) + \tau^2 \sigma_{v_0}^2 + \frac{1}{3} q_v \tau^3
$$

## 四、手算算例：三种运动假设的偏差与方差对比

设时刻 $t_0 = 0$，前车位于局部世界系原点 $(x_0, y_0) = (0, 0)\text{ m}$，初始航向沿 $x$ 轴正方向 $\psi_0 = 0\text{ rad}$，速率 $v_0 = 10.0\text{ m/s}$。我们分三种工况手算核对：

1. **弯道工况（CV vs CTRV）**：前车正沿半径 $R = 50\text{ m}$ 的匝道左转，真实横摆角速度 $\omega_0 = v_0 / R = 10.0 / 50.0 = 0.20\text{ rad/s}$，考察 $\tau = 2.0\text{ s}$ 时的位置（弧度角 $\omega_0\tau = 0.40\text{ rad}$）：
    - **CV 直线外推**：$\hat{\mathbf{p}}_{\text{CV}}(2.0) = (10.0 \times 2.0,\ 0) = (20.00,\ 0.00)\text{ m}$；
    - **CTRV 圆弧外推**：

        $$
        \hat{x}(2.0) = \frac{10.0}{0.20}\sin(0.40) = 50 \times 0.38942 = 19.47\text{ m}
        $$

        $$
        \hat{y}(2.0) = \frac{10.0}{0.20}\big(1 - \cos(0.40)\big) = 50 \times (1 - 0.92106) = 3.95\text{ m}
        $$

    - **物理含义**：两段曲线走过的弧长都是 $20.0\text{ m}$，但仅 $2.0\text{ s}$ 后，CV 模型在横向（$y$ 轴）就已经偏出 **$3.95\text{ m}$**——超过一条标准城市车道宽度（$3.5\text{ m}$），足以把本车道正常过弯的前车误判为跨线切入隔壁车道。

2. **制动刹停工况（未截断二次式 vs 零速截断 CA）**：前车沿直线以 $a_0 = -2.0\text{ m/s}^2$ 减速，刹停时刻 $\tau_{\text{stop}} = -10.0 / (-2.0) = 5.0\text{ s}$：

| 预测时刻 $\tau$ | CV 预测位置 | 未截断二次公式位置 | 零速截断 CA 位置 | 零速截断 CA 速度 |
|---:|---:|---:|---:|---:|
| $1.0\text{ s}$ | $10.0\text{ m}$ | $9.0\text{ m}$ | $9.0\text{ m}$ | $8.0\text{ m/s}$ |
| $2.0\text{ s}$ | $20.0\text{ m}$ | $16.0\text{ m}$ | $16.0\text{ m}$ | $6.0\text{ m/s}$ |
| $5.0\text{ s}$ | $50.0\text{ m}$ | $25.0\text{ m}$ | $25.0\text{ m}$ | $0.0\text{ m/s}$ |
| $6.0\text{ s}$ | $60.0\text{ m}$ | $24.0\text{ m}$（伪倒车） | $25.0\text{ m}$（静止保持） | $0.0\text{ m/s}$ |

3. **方差传播算例**：设初始位置标准差 $\sigma_{p_0} = 0.20\text{ m}$，速度标准差 $\sigma_{v_0} = 0.50\text{ m/s}$，初态误差不相关 $\text{Cov}(p_0, v_0) = 0$，过程噪声强度 $q_v = 0.30\text{ m}^2/\text{s}^3$。在 $\tau = 2.0\text{ s}$ 时：
    - 仅传播初态误差：$\text{Var}_{\text{init}} = 0.20^2 + 2.0^2 \times 0.50^2 = 0.04 + 1.00 = 1.04\text{ m}^2$（标准差 $1.02\text{ m}$）；
    - 计入机动过程噪声：$\text{Var}_{\text{total}} = 1.04 + \frac{1}{3} \times 0.30 \times 2.0^3 = 1.04 + 0.80 = 1.84\text{ m}^2$（标准差 $1.36\text{ m}$，$95\%$ 双侧区间半宽约 $2.66\text{ m}$）。

## 五、一手代码与基准证据锚点

1. **nuScenes 物理预测基线源码**：在官方 `nuscenes-devkit` 的 `python-sdk/nuscenes/prediction/models/physics.py` 中，`ConstantVelocityHeading` 从目标历史标注辅助接口读取标量速率与航向角构造速度向量 $\mathbf{v}_0 = [v_0\cos\psi_0, v_0\sin\psi_0]^\top$ 线性外推；`PhysicsOracle` 则同时并行计算 CV、CA、CTRV 与恒转率恒加速度（CTRA）四组物理公式，再用真实未来轨迹事后挑选误差最小的一组，用来度量纯运动学模型簇的理论上界。
2. **Stone Soup 状态转移与过程噪声实现**：开源跟踪框架 Stone Soup（`stonesoup.models.transition.linear`）给出了 `ConstantVelocity` 与 `ConstantAcceleration` 离散时间转移矩阵与连续白噪声积分协方差 $\mathbf{Q}(\Delta t)$ 的标准实现，将“均值按恒速外推”与“速度受布朗扰动漂移”统一在同一个线性高斯核内。
3. **大规模真实路测中的运动学基线水位**：Chai 等在 MultiPath（CoRL 2019, `arXiv:1910.05449v1`）第 4.3 节 Table 1 与附录 A.1 Figure 4 中，在 $385$ 万条北美真实驾驶样本（预测时域 $6\text{ s}$）上对比了过去轨迹线性拟合恒速基线（`Linear`）与深度多模态模型：`Linear` 的整体 $6\text{ s}$ 平均位移误差（ADE）为 **$3.26\text{ m}$**，而单模态深度回归为 $1.17\text{ m}$、MultiPath 多模态 `minADE_5` 为 $0.58\text{ m}$；按终点动作切片（Figure 4）可见，在**静止（Stationary）和低速蠕行（Slow, $<8\text{ m}$）**切片上运动学基线与深度模型差距极小，误差主要爆炸在**左转、右转与加减速变道**切片。

## 六、失效边界与工程警示

1. **单峰误差椭圆无法表达拓扑分叉**：把过程噪声 $q_v$ 调大只能把直线两侧的高斯椭圆吹胖成一整片扇形禁区，既覆盖不准“左转进横路”与“直行过路口”两条分离的车道中心线，还会把中间不可通行的安全岛填满高碰撞概率，导致自车规划无路可走。这正是引入多模态预测（见 [042 多模态预测](042-multimodal-prediction.md)）的直接动因。
2. **缺乏道路几何与交互闭环意识**：CTRV 不知道弯道在何处结束回正（出弯后仍继续画圆圈），也不知道前方红灯停止线或自车正在切入抢道（见 [002 匝道汇入](002-merging.md)）。在时域超过 $1.5\text{–}2.0\text{ s}$ 的城市路口，纯运动学外推必须让位于地图与交互驱动模型。
3. **评测中的“非因果平滑泄漏”陷阱**：部分数据集的官方跟踪速度字段是由离线双向平滑器（同时用了 $t_0$ 之前和之后的观测框）差分算出的。拿带未来信息的平滑速度跑 CV 基线会虚高其短时精度；与吃纯因果在线感知状态的模型对比时，必须统一用 $t \le t_0$ 的历史帧估计初速度。

---

- **对应导论章节**：[第五章 别人接下来会怎么走：预测与交互](../book/index.md#chapter-05) · [核心术语速查](../glossary.md)
- **上一篇**：[040 定位完整性：误差保护界与及时告警](040-localization-integrity.md) · **下一篇**：[042 多模态预测：未来分支、概率与评价](042-multimodal-prediction.md) · [返回百篇总目录](../catalog.md)
