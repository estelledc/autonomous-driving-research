# 056 风险规划：概率、后果与最坏情况

前方斑马线旁站着一位低头看手机的行人：预测器给出他 $99\%$ 概率留在路缘等待、$1\%$ 概率突然迈步横穿。如果规划器只最小化期望代价，或者只看 $95\%$ 分位数（VaR），这 $1\%$ 的致命横穿就会被高概率的通行收益直接淹没；如果改成“每 $0.1\text{ s}$ 采样步的碰撞概率不超过 $1\%$”，一条持续 $10\text{ s}$（$100$ 步）的轨迹累积碰撞风险界又可能失控飙升；而若走向最坏情况鲁棒包络，把路边每一位行人都当成随时以最大冲刺速度扑向马路的全向禁区，车辆在城市街道上将寸步难行。

风险与安全约束规划（Risk-Aware & Safety-Critical Planning）将不确定性分布、事件严重度与时间跨度纳入严格的数学优化与正向不变集框架，核心工具涵盖**机会约束确定性收缩（Chance Constraints）**、**条件风险价值（CVaR）尾部优化**以及底层实时**控制屏障函数安全滤波器（CBF-QP）**。

## 一、四种不确定性决策范式的数学定义与适用边界

设自车控制/轨迹决策为 $\mathbf{u}$，环境随机扰动或他车不确定未来为 $\boldsymbol{\omega} \sim \mathbb{P}$，标量损失函数为 $L(\mathbf{u}, \boldsymbol{\omega})$，碰撞或越界违规事件记为 $C(\mathbf{u}, \boldsymbol{\omega})$（对应安全裕度函数 $h(\mathbf{u}, \boldsymbol{\omega}) < 0$）：

| 风险建模范式 | 数学目标或约束形式 | 关注焦点 | 核心脆弱点 |
|---|---|---|---|
| **期望损失最小化** | $\min_{\mathbf{u}} \mathbb{E}[L(\mathbf{u}, \boldsymbol{\omega})]$ | 长期平均表现 | 高频微利可抵消极低频灾难（尾部盲区） |
| **机会约束（Chance Constraint）** | $\mathbb{P}\big(h(\mathbf{u}, \boldsymbol{\omega}) < 0\big) \le \epsilon$ | 违规事件发生频率上限 | 只限制发生概率，未区分越界 $1\text{ cm}$ 还是高速正撞；严重依赖尾部分布准确性 |
| **尾部条件风险价值（$\text{CVaR}_\alpha$）** | $\min_{\mathbf{u}} \text{CVaR}_\alpha\big(L(\mathbf{u}, \boldsymbol{\omega})\big)$ | 最差 $(1-\alpha)$ 概率质量的平均损失 | 保持凸性可防极端大损，但仍依赖损失标量化权重设计 |
| **最坏情况鲁棒 / 可达集屏障** | $h(\mathbf{u}, \boldsymbol{\omega}) \ge 0,\ \forall \boldsymbol{\omega} \in \Omega$ | 有界集合 $\Omega$ 内零违规硬保证 | 若集合 $\Omega$ 设得过大则车辆冻死；若真实扰动跳出 $\Omega$ 保证即失效 |

### 1. VaR 的非凸盲区与 $\text{CVaR}_\alpha$（超额尾部期望）的凸优化形式
在置信水平 $\alpha \in (0, 1)$（如 $\alpha = 0.95$）下，风险价值 $\text{VaR}_\alpha(L) = \inf\{\beta \in \mathbb{R} : \mathbb{P}(L \le \beta) \ge \alpha\}$ 只是分布的 $\alpha$ 分位数：它不仅对决策变量非凸，而且**完全看不见超过分位数门槛之后那 $(1-\alpha)$ 尾巴到底有多惨烈**。Rockafellar 与 Uryasev 证明**条件风险价值 $\text{CVaR}_\alpha$**（最差 $1-\alpha$ 概率质量的期望损失）等价于如下关于 $(\mathbf{u}, \beta)$ 联合凸的变分极小化公式（Stanford EE364A *Chance Constrained Optimization*）：

$$
\text{CVaR}_\alpha\big(L(\mathbf{u}, \boldsymbol{\omega})\big) = \min_{\beta \in \mathbb{R}} \left\{ \beta + \frac{1}{1 - \alpha} \mathbb{E}\Big[\max\big(L(\mathbf{u}, \boldsymbol{\omega}) - \beta,\ 0\big)\Big] \right\}
$$

该式即使面对含离散概率原子的多模态轨迹分布也精确成立，可直接化为线性/凸规划辅助变量求解。

### 2. 高斯机会约束确定性收缩与多时步 Boole 并集预算分配
设某时刻自车与障碍物沿法向的带符号净距 $D = \mu_d(\mathbf{u}) + \xi$ 服从高斯分布 $\mathcal{N}(\mu_d(\mathbf{u}), \sigma_d^2)$（$D < 0$ 表示碰撞）。要求单步碰撞概率 $\mathbb{P}(D < 0) = \Phi\left(-\frac{\mu_d(\mathbf{u})}{\sigma_d}\right) \le \epsilon$（当 $\epsilon \le 0.5$ 时 $\Phi^{-1}(1-\epsilon) \ge 0$），可精确转化为**确定性凸边界外扩（Constraint Tightening）**：

$$
\mu_d(\mathbf{u}) \ge \Phi^{-1}(1 - \epsilon)\,\sigma_d
$$

对于包含 $N$ 个时间步、$M$ 个周围障碍物的整段规划时域，“整段轨迹至少发生一次碰撞”是并集事件 $C_{\text{traj}} = \bigcup_{k=1}^N \bigcup_{j=1}^M C_{k,j}$。由于相邻帧位置误差强相关，**既不能按独立同分布连乘，也不能把单步 $\epsilon$ 当成整段风险**；无需任何独立性假设的严格上界是 **Boole 并集不等式（Union Bound）**：

$$
\mathbb{P}(C_{\text{traj}}) = \mathbb{P}\left(\bigcup_{k=1}^N \bigcup_{j=1}^M C_{k,j}\right) \le \sum_{k=1}^N \sum_{j=1}^M \mathbb{P}(C_{k,j}) \le \sum_{k=1}^N \sum_{j=1}^M \epsilon_{k,j} \le \epsilon_{\text{total}}
$$

工程上将整段总风险预算 $\epsilon_{\text{total}}$ 分配给各时间步与近距障碍物 $\epsilon_{k,j}$（远离冲突区的对象分极小预算以省去无效退让），即可获得整段离散检查点的概率上界保证。

## 二、控制屏障函数（CBF-QP）：底层实时正向不变安全滤波器

上层运动规划通常以 $10\text{ Hz}$ 运行，相邻两次规划间若有前车急刹，可由运行在 $50\text{–}100\text{ Hz}$ 的**控制屏障函数二次规划（CBF-QP，Ames 等，ECC 2019）**充当最后一道最小侵入式安全滤网。

```mermaid
flowchart LR
  A["上层规划 / 巡航名义控制量 u_nom"] --> C["实时 CBF-QP 最小扰动二次规划"]
  B["高频底盘与雷达状态 x → 安全裕度 h(x) 及李导数 L_f h, L_g h"] --> C
  C --> D{"名义控制是否满足 ḣ(x, u_nom) ≥ -α(h(x)) ?"}
  D -->|"满足 (安全集内部远离边界)"| E["零干预透传: u* = u_nom"]
  D -->|"违约 (逼近安全边界 h → 0)"| F["投影至切平面边界: 输出最小修正安全控制 u*"]
```

考虑控制仿射非线性系统 $\dot{\mathbf{x}} = f(\mathbf{x}) + g(\mathbf{x})\mathbf{u}$（$\mathbf{u} \in \mathcal{U}$），定义连续可微安全函数 $h(\mathbf{x})$ 的零超水平集为安全集 $\mathcal{C} = \{\mathbf{x} \in \mathbb{R}^n : h(\mathbf{x}) \ge 0\}$。根据 Nagumo 定理与 Ames 等（ECC 2019 Theorem 2），若存在扩展 $\mathcal{K}_\infty$ 类函数 $\alpha(\cdot)$（常用线性形式 $\alpha(h) = \gamma h,\ \gamma > 0$）使得控制量满足**对控制 $\mathbf{u}$ 呈线性仿射**的屏障导数不等式：

$$
\dot{h}(\mathbf{x}, \mathbf{u}) + \alpha\big(h(\mathbf{x})\big) = \underbrace{\frac{\partial h}{\partial \mathbf{x}} f(\mathbf{x})}_{L_f h(\mathbf{x})} + \underbrace{\frac{\partial h}{\partial \mathbf{x}} g(\mathbf{x})}_{L_g h(\mathbf{x})} \mathbf{u} + \gamma\, h(\mathbf{x}) \ge 0
$$

则只要初始状态 $\mathbf{x}(0) \in \mathcal{C}$，状态轨迹就永远不会跌出安全集（$h(\mathbf{x}(t)) \ge h(\mathbf{x}(0)) e^{-\gamma t} \ge 0$，即**安全集正向不变性 Forward Invariance**）。在线控制只需每周期解一个极低维凸 QP（单约束无饱和时甚至有解析 KKT 闭式解）：

$$
\mathbf{u}^*(\mathbf{x}) = \arg\min_{\mathbf{u} \in \mathcal{U}} \ \frac{1}{2}\big\|\mathbf{u} - \mathbf{u}_{\text{nom}}(\mathbf{x})\big\|_2^2 \qquad \text{s.t.} \quad L_f h(\mathbf{x}) + L_g h(\mathbf{x})\mathbf{u} \ge -\gamma\, h(\mathbf{x})
$$

当 $h(\mathbf{x}) \gg 0$（离前车很远）时，右端 $-\gamma h(\mathbf{x})$ 是很大的负数，约束松弛不激活，$\mathbf{u}^* = \mathbf{u}_{\text{nom}}$ 完全不干扰舒适巡航；当 $h(\mathbf{x}) \to 0^+$（贴近安全时距红线）时，不等式收紧为 $\dot{h} \ge 0$，平滑但坚决地阻止距离进一步跌破零。

## 三、手算算例：VaR vs CVaR 尾部辨析、方差低估风险爆炸与跟车 CBF-QP 接管

### 算例 1：平均损失相同且 $\text{VaR}_{0.95} = 0$ 时，$\text{CVaR}_{0.95}$ 如何揪出尾部灾难？
对比两个候选方案的无量纲风险损失分布：
- **方案 A（侥幸穿行）**：$99\%$ 概率损失为 $0$，$1\%$ 概率发生严重冲突损失为 $100$；
- **方案 B（稳妥减速）**：$100\%$ 概率产生固定时间延迟损失 $1$。

逐项手算对比：
1. **期望损失**：$\mathbb{E}[L_A] = 0.99 \times 0 + 0.01 \times 100 = \mathbf{1.0}$，$\mathbb{E}[L_B] = \mathbf{1.0}$（均值完全打平，无法区分）；
2. **$95\%$ 分位数 $\text{VaR}_{0.95}$**：方案 A 在累计概率达 $95\%$ 处损失仍为 $\text{VaR}_{0.95}(L_A) = \mathbf{0.0} < \text{VaR}_{0.95}(L_B) = 1.0$（看 $\text{VaR}_{0.95}$ 甚至误判冒险方案 A 零风险更优！）；
3. **$95\%$ 条件风险价值 $\text{CVaR}_{0.95}$**：代入凸极小化式（对方案 A 最优阈值取在分位数 $\beta^* = 0$）：

    $$
    \text{CVaR}_{0.95}(L_A) = 0 + \frac{1}{1 - 0.95}\big(0.99 \times 0 + 0.01 \times 100\big) = \frac{1.0}{0.05} = \mathbf{20.0} \gg \text{CVaR}_{0.95}(L_B) = \mathbf{1.0}
    $$

    最差 $5\%$ 概率质量由“$1\%$ 的损失 $100$”与“$4\%$ 的损失 $0$”组成，条件均值精准升至 $20.0$，果断淘汰冒险方案 A。

### 算例 2：预测方差低估一半，真实越界率暴涨 $12$ 倍
设单步机会约束要求横向越界概率 $\epsilon = 1.0\%$（查标准正态表 $\Phi^{-1}(0.99) \approx 2.326$）。预测器汇报位置标准差为 $\hat{\sigma}_d = 0.50\text{ m}$，规划器据此留出确定性安全余量 $\mu_d = 2.326 \times 0.50 = \mathbf{1.163\text{ m}}$。
然而在夜间大雨工况下，上游感知与预测未校准，客观真实位置标准差其实是 $\sigma_{\text{true}} = 1.00\text{ m}$。此时 $1.163\text{ m}$ 的净距对应的真实越界概率变为：

$$
\mathbb{P}_{\text{true}}(D < 0) = \Phi\left(-\frac{1.163}{1.00}\right) = \Phi(-1.163) \approx \mathbf{12.24\%}
$$

**规划器数学公式一行没写错，仅仅因为上游喂进来的不确定性标准差低估了一半，实际碰撞越界概率就从标称的 $1.0\%$ 飙升到了 $12.24\%$**！

### 算例 3：高速跟车 CBF-QP 安全接管手算
设一维纵向跟车模型：自车车速 $v = 15.0\text{ m/s}$，前车车速 $v_l = 10.0\text{ m/s}$（两车正以 $-5.0\text{ m/s}$ 接近），两车当前车间净距 $\Delta x = x_l - x = 18.0\text{ m}$，状态导数 $\Delta\dot{x} = v_l - v$，$\dot{v} = u$（自车纵向加速度控制量）。
定义安全车头时距屏障函数（设安全时距 $T_h = 1.2\text{ s}$）：

$$
h(\mathbf{x}) = \Delta x - T_h v = 18.0 - 1.2 \times 15.0 = \mathbf{0.0\text{ m}} \quad (\text{恰好触达安全集边界 } \partial\mathcal{C})
$$

假定此时上层神经网络策略出现误判，下发了加速名义指令 $u_{\text{nom}} = +1.0\text{ m/s}^2$。取衰减率 $\gamma = 2.0\text{ s}^{-1}$，计算 CBF 线性约束：

$$
\dot{h} + \gamma h = (v_l - v) - T_h u + \gamma h = (10.0 - 15.0) - 1.2 u + 2.0 \times 0.0 \ge 0 \implies -5.0 - 1.2 u \ge 0 \implies u \le -\frac{5.0}{1.2} \approx \mathbf{-4.17\text{ m/s}^2}
$$

名义指令 $+1.0\text{ m/s}^2$ 严重违约！最小化 $\frac{1}{2}(u - 1.0)^2$ 受限于 $u \le -4.17$ 的唯一最优投影解立即输出 **$u^* = -4.17\text{ m/s}^2$**，在 $1\text{ ms}$ 内拦截错误加速指令并果断制动保住车头时距。

## 四、一手论文与理论证据锚点

1. **Ames 等（*Control Barrier Functions: Theory and Applications*, ECC 2019，`arXiv:1903.11199`）**：系统建立了控制李雅普诺夫函数与控制屏障函数联合二次规划（CLF-CBF-QP）框架（当稳定性目标与安全性冲突时，仅对稳定性 CLF 加松弛变量 $\delta$，绝不对安全 CBF 硬约束松弛）。
2. **Wang, Jasour, Williams（*Non-Gaussian Chance-Constrained Trajectory Planning*, `arXiv:2002.10999v4`）**：针对真实交通中偏态、重尾与多模态混合非高斯误差，利用高阶分布矩与集中不等式（如 Cantelli / VP 不等式）构造无需高斯假设的保守概率上界——注意若算出的理论上界为 $3\%$ 而阈值为 $1\%$，仅代表该上界不足以签发安全证明，不等同于真实风险必等于 $3\%$。

## 五、失效边界与工程代价

1. **执行器输入限幅下的 CBF 可行性崩溃**：在算例 3 中，如果当时路面结冰导致物理最大减速度只有 $u_{\min} = -2.5\text{ m/s}^2$，那么 CBF 要求的 $u \le -4.17\text{ m/s}^2$ 与物理控制集 $u \in [-2.5, +2.0]$ 交集为空，CBF-QP 当场不可行崩溃！这是因为 $h = \Delta x - T_h v$ 没有把有限最大减速度的制动余量计入屏障函数——输入受限系统必须使用**包含最大制动刹停距离的备份安全函数** $h_{\text{stop}}(\mathbf{x}) = \Delta x - \frac{(v - v_l)_+^2}{2 |a_{\min}|} \ge 0$。
2. **滚动重规划不会自动清零累积行程风险**：每 $0.1\text{ s}$ 重新解一次“未来 $5\text{ s}$ 风险 $\le 1\%$”的机会约束规划，绝不意味着跑一整天 $8$ 小时的累积碰撞概率也 $\le 1\%$；评估长里程安全性必须回到独立闭环仿真与真实路测泊松曝光率统计（见 [079 安全论证](079-safety-case.md) 与 [092 安全统计口径](092-waymo-safety-statistics.md)）。

---

- **对应导论章节**：[第六章 自己应该怎么走：规划是一场有约束的选择](../book/index.md#chapter-06) · [第十章 怎样知道车开得更好：评测与证据](../book/index.md#chapter-10)
- **上一篇**：[055 时空规划：速度与动态冲突](055-spatiotemporal-planning.md) · **下一篇**：[057 车辆模型：运动学与动力学的边界](057-vehicle-models.md) · [返回百篇总目录](../catalog.md)
