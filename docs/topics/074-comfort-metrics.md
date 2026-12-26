# 自动驾驶 074：舒适性评分——数值微分噪声放大、Savitzky–Golay 滤波与全时域严格阈值

同样是从 $36\text{ km/h}$（$10\text{ m/s}$）减速到停止，老司机会用 $1.0\text{ s}$ 渐进踩下踏板把减速度平滑推到 $-2.0\text{ m/s}^2$，乘客几乎不会前倾；新手或粗糙的控制器在 $0.1\text{ s}$ 内一脚跺到底达到同样的 $-2.0\text{ m/s}^2$，乘客立刻会被安全带猛勒一下。

刻画乘坐平顺性不仅要看**加速度（Acceleration，$\text{m/s}^2$）**，还要看加速度对时间的变化率——**加加速度 / 冲击度（Jerk，$j = \frac{da}{dt}$，单位 $\text{m/s}^3$）**以及转弯角运动。但在工程评测中，“舒适分从 $0$ 涨到 $1$”常常并不是车开得更稳了，而仅仅是换了采样频率、加宽了平滑滤波窗口，或者测量参考点从车体中心换到了后轴中心。

---

## 1. 六维平顺性物理量：持续载荷与瞬态冲击缺一不可

人体前庭与躯干对两类机械刺激同时敏感：**持续作用力（加速度过载）**与**力的突变率（Jerk 冲击）**。

1. **纵向加速度 $a_x$ 与纵向冲击度 $j_x = \dot{a}_x$**：
   - 渐进建压：$1.0\text{ s}$ 内从 $0$ 降至 $-2.0\text{ m/s}^2$，平均纵向冲击度 $\bar{j}_x = \frac{-2.0 - 0}{1.0} = \mathbf{-2.0\text{ m/s}^3}$；
   - 阶跃跺刹：$0.1\text{ s}$ 内从 $0$ 降至 $-2.0\text{ m/s}^2$，平均纵向冲击度 $\bar{j}_x = \frac{-2.0 - 0}{0.1} = \mathbf{-20.0\text{ m/s}^3}$（瞬态冲击放大十倍）。
2. **横向向心加速度 $a_y$、偏航角速度 $\dot{\psi}$ 与偏航角加速度 $\ddot{\psi}$**：
   - 仅有“低 Jerk”远不足以保证舒适：车辆以恒定车速 $v$ 沿固定半径 $R$ 的匝道做稳态圆周转弯时，冲击度 $j \approx 0$，但乘客全程承受恒定侧向离心加速度 $a_y \approx \frac{v^2}{R}$。车速从 $10\text{ m/s}$ 提到 $15\text{ m/s}$ 通过同一半径 $R = 50\text{ m}$ 弯道，$a_y$ 从 $\frac{100}{50} = 2.0\text{ m/s}^2$ 平方级飙升至 $\frac{225}{50} = \mathbf{4.5\text{ m/s}^2}$，足以把后排乘客甩向车门；
   - **跨 $\pm\pi$ 角度解缠绕（Phase Unwrap）**：车头朝向从 $+179^\circ$ 顺时针微转 $2^\circ$ 跨过正后方边界变为 $-179^\circ$（耗时 $\Delta t = 0.1\text{ s}$），真实偏航角速度仅为 $+20^\circ/\text{s} \approx 0.349\text{ rad/s}$；若忘了先做相位连续化展开（`np.unwrap`）直接相减，差分器会算出 $\frac{-179^\circ - 179^\circ}{0.1\text{ s}} = \mathbf{-3580^\circ/\text{s}}$ 的虚假灾难尖峰（`nuplan-devkit` 在 `extract_ego_yaw_rate` 中专门先执行 `phase unwrap` 再求导）。

---

## 2. 数值微分的噪声放大定律与 Savitzky–Golay 滤波尺度

实车 IMU 或轮速差分测得的加速度序列不可避免带有高频测量毛刺 $a_{\text{meas}}(t_k) = a_{\text{true}}(t_k) + \varepsilon_k$。一旦直接做一阶前向有限差分 $\hat{j}_k = \frac{a_{\text{meas}}(t_k) - a_{\text{meas}}(t_{k-1})}{\Delta t}$，测量噪声会被极小的时间步长 $\Delta t$ 剧烈放大。

### 差分噪声标准差推导与手算算例

设相邻两次加速度测量误差 $\varepsilon_k, \varepsilon_{k-1}$ 独立同分布且方差为 $\sigma_a^2$，则差分后 Jerk 噪声的标准差为：

$$
\sigma_j = \frac{\sqrt{\text{Var}(\varepsilon_k - \varepsilon_{k-1})}}{\Delta t} = \frac{\sqrt{2}\,\sigma_a}{\Delta t}
$$

**具体数字对比**：设车辆正在匀速巡航（真实 $a_{\text{true}} \equiv 0,\; j_{\text{true}} \equiv 0$），传感器相邻两帧读数仅出现 $+0.05\text{ m/s}^2$ 与 $-0.05\text{ m/s}^2$ 的微弱对称抖动（幅值差 $0.10\text{ m/s}^2$）：
- 在 **$10\text{ Hz}$（$\Delta t = 0.10\text{ s}$）** 采样下，直接差分冒出 $\frac{-0.10}{0.10} = \mathbf{-1.0\text{ m/s}^3}$ 的假波动；
- 升级到 **$100\text{ Hz}$（$\Delta t = 0.01\text{ s}$）** 高频采集后，同样 $0.10\text{ m/s}^2$ 的传感器底噪直接炸出 $\frac{-0.10}{0.01} = \mathbf{-10.0\text{ m/s}^3}$ 的虚假超限尖峰！采样越密，裸差分越没法看。

### Savitzky–Golay 局部多项式平滑的窗口时间陷阱

为了压制高频微分噪声，`nuplan-devkit`（固定提交 `e924167`，`state_extractors.py`）没有直接裸差分，而是先对加速度序列跑一次 **Savitzky–Golay（S-G）滤波器**（在长度为 $M$ 个采样点的滑动窗口内用最小二乘拟合低阶多项式），再在平滑序列上用 S-G 多项式导数估计 Jerk。这里藏着两个跨基准横比时极易踩中的工程陷阱：

1. **固定样本点数窗口 $M \ne$ 固定物理平滑时长**：`scipy.signal.savgol_filter` 的 `window_length` 参数单位是**样本个数**而非秒。同样设 `window_length = 15`：
   - 在 $10\text{ Hz}$（$\Delta t = 0.10\text{ s}$）日志上，单窗横跨 $(15 - 1) \times 0.10 = \mathbf{1.40\text{ s}}$，会把持续 $0.3\text{ s}$ 的真实点刹冲击大幅削平；
   - 在 $50\text{ Hz}$（$\Delta t = 0.02\text{ s}$）控制日志上，同一参数仅覆盖 $(15 - 1) \times 0.02 = \mathbf{0.28\text{ s}}$，保留的峰值高得多。**不对齐采样率与物理滤波带宽，任何“Jerk 峰值下降 30%”的对比都毫无物理意义。**
2. **非均匀时间戳下的均值步长失真**：`state_extractors.py` 中的 `approximate_derivatives` 仅校验时间差为正，随后直接取整段序列的**平均时间间隔** $\overline{\Delta t}$ 作为统一 `delta` 传给 `savgol_filter`。若实车总线因丢帧出现 `0.0, 0.1, 0.3 s` 的不等距时间戳（真实匀加速增长 $a(t) = t$，真实导数恒为 $1.0\text{ m/s}^3$），按平均间隔 $\overline{\Delta t} = 0.15\text{ s}$ 除相邻差值就会扭曲成 $0.1/0.15 \approx 0.67$ 与 $0.2/0.15 \approx 1.33\text{ m/s}^3$。此外，离线评测用的中心对称窗口偷看了每个时刻未来的样本，不能零延迟搬到车端实时控制环中。

---

## 3. 锚定 `nuplan-devkit` 源码的三处底层核查细节

深入 `ego_is_comfortable.py`、`ego_jerk.py`、`within_bound_metric_base.py` 与 `dynamic_car_state.py`，还有三处只看指标名称绝对猜不到的代码定义：

```mermaid
flowchart LR
  Raw["轨迹状态序列与时间戳"] --> Pos["提取对应参考点信号<br/>(质心 2D vs 后轴模长)"]
  Pos --> SG["Savitzky-Golay 平滑与多项式求导<br/>(角度先做 phase unwrap)"]
  SG --> Pt["逐样本严格开区间判定<br/>lower < x_k < upper (全帧成立)"]
  Pt --> And["6 项子指标逻辑全与 (AND)<br/>全部通过 = 1，任一单帧越界 = 0"]
```

### (1) “加速度模长的导数” $\ne$ “加速度导数向量的模长”

在 `ego_jerk.py` 中，所谓的整体 Jerk（`EgoJerkStatistics`）传入了 `acceleration_coordinate='magnitude'`：代码**先算二维加速度的标量模长 $\|\mathbf{a}(t)\|_2$，再对这个标量对时间求导 $\frac{d}{dt}\|\mathbf{a}(t)\|_2$**。

在向量微积分中，这两个量根本不相等：

$$
\left|\frac{d}{dt}\|\mathbf{a}(t)\|_2\right| \le \left\|\frac{d\mathbf{a}(t)}{dt}\right\|_2
$$

**反例验证**：令车辆在水平面内承受幅值恒为 $1\text{ m/s}^2$、方向匀速旋转的加速度向量 $\mathbf{a}(t) = (\cos t,\; \sin t)\text{ m/s}^2$：
- **先取模再求导**：$\|\mathbf{a}(t)\|_2 = \sqrt{\cos^2 t + \sin^2 t} \equiv 1 \implies \frac{d}{dt}\|\mathbf{a}(t)\|_2 = \mathbf{0\text{ m/s}^3}$（完全归零！）；
- **先对向量求导再取模**：$\frac{d\mathbf{a}}{dt} = (-\sin t,\; \cos t) \implies \left\|\frac{d\mathbf{a}}{dt}\right\|_2 = \mathbf{1\text{ m/s}^3}$。
纯方向快速摆动（如麋鹿测试连续左右急打方向，横向力从 $+a_y$ 翻向 $-a_y$ 途经同模长旋转）会被“模长的导数”漏掉部分方向变化分量，必须靠另外并列的纵向 Jerk 与偏航角加速度子项补齐。

### (2) 车体几何中心 vs 后轴中心：刚体不同位置的加速度本来就不一样

在 `state_extractors.py` 与 `dynamic_car_state.py` 中，提取 $x, y$ 分量加速度读取的是 `center_acceleration_2d`（**车辆几何中心**），而提取 `magnitude` 时调用的 `dynamic_car_state.acceleration` 底层实际返回的是**后轴中心（Rear Axle）加速度向量的模**。对平面旋转刚体，设后轴到车体中心距离为 $l_r$（如 $1.4\text{ m}$），两者加速度相差切向角加速项与向心项：

$$
\mathbf{a}_{\text{center}} = \mathbf{a}_{\text{rear}} + \ddot{\psi}(\hat{\mathbf{k}} \times \mathbf{r}_{RC}) - \dot{\psi}^2 \mathbf{r}_{RC}
$$

急打方向入弯瞬间 $\ddot{\psi} = 1.5\text{ rad/s}^2$ 时，车体中心横向加速度比后轴中心直接多出 $l_r \ddot{\psi} = 2.1\text{ m/s}^2$，坐在前排或后排的真实体感加速度与后轴规划参考点必须按刚体运动学换算。

### (3) 六项指标 × 全帧严格开区间的“一票否决” vs 分段比例

- **nuPlan 的全时域一票否决**：`EgoIsComfortableStatistics` 同时考核 **6 项子指标**（整体模长 Jerk、横向加速度、纵向加速度上下界、纵向 Jerk、偏航角加速度、偏航角速度）；`WithinBoundMetricBase` 对每一项要求整个场景序列**所有采样点严格满足 `min_bound < x_t < max_bound`**，6 项全部通过才得 `1.0`，哪怕 $150$ 帧里有 **唯一 $1$ 帧** 恰好等于阈值（或因躲避突然冲出的行人做了一次必要的救命急刹），整场舒适分直接清零为 **`0.0`**。（相比之下，[078 Bench2Drive](078-bench2drive.md) 的平滑度脚本则按每 $20$ 帧切一段统计通过段占比，并跳过末尾不足 $20$ 帧的余数，两套聚合协议不可混读。）
- **安全与舒适的优先级铁律**：面对鬼探头紧急避险时，突破舒适减速度上限（如踩出 $-7.0\text{ m/s}^2$ 导致舒适分归零）是完全正确的保命动作——读评测表时若发现某策略通过“限制最大减速度不超过 $-2.5\text{ m/s}^2$”刷出了 $100\%$ 舒适分，必须立刻去查它的紧急制动碰撞率有没有因此爆表（例如 ReCogDrive 在 Bench2Drive 上紧急制动成功率达 $69.09\%$，代价正是平顺分降至 $17.45$）。

---

## 参考文献与核验锚点

- **`nuplan-devkit` 固定提交源码**（commit `e9241677997dd86bfc0bcd44817ab04fe631405b`）：
  - [`ego_is_comfortable.py`](https://github.com/motional/nuplan-devkit/blob/e9241677997dd86bfc0bcd44817ab04fe631405b/nuplan/planning/metrics/evaluation_metrics/common/ego_is_comfortable.py)（六类子指标全通过逻辑与）；
  - [`state_extractors.py`](https://github.com/motional/nuplan-devkit/blob/e9241677997dd86bfc0bcd44817ab04fe631405b/nuplan/planning/metrics/utils/state_extractors.py)（Savitzky–Golay 滤波求导、`phase unwrap` 与平均时间步 `delta`）；
  - [`within_bound_metric_base.py`](https://github.com/motional/nuplan-devkit/blob/e9241677997dd86bfc0bcd44817ab04fe631405b/nuplan/planning/metrics/evaluation_metrics/base/within_bound_metric_base.py)（严格开区间逐点越界判断）；
  - [`ego_jerk.py`](https://github.com/motional/nuplan-devkit/blob/e9241677997dd86bfc0bcd44817ab04fe631405b/nuplan/planning/metrics/evaluation_metrics/common/ego_jerk.py) 与 [`dynamic_car_state.py`](https://github.com/motional/nuplan-devkit/blob/e9241677997dd86bfc0bcd44817ab04fe631405b/nuplan/common/actor_state/dynamic_car_state.py)（模长导数顺序及几何中心 vs 后轴中心加速度字段差异）。
- **滤波算子定义**：SciPy Signal Reference, [`scipy.signal.savgol_filter`](https://docs.scipy.org/doc/scipy/reference/generated/scipy.signal.savgol_filter.html)。
- **关联章节**：[十二章导论 · 第七章](../book/index.md#chapter-07) · [032 惯性测量](032-inertial-measurement.md) · [060 舒适性与可执行性](060-comfort-feasibility.md) · [077 nuPlan 与 NAVSIM](077-nuplan.md) · [返回百篇总目录](../catalog.md)。
