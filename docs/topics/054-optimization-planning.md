# 054 优化规划：目标、约束与局部最优

前方左侧压线停着一台卸货厢式货车，右侧 $1.5\text{ m}$ 外是施工水马，中间留出一条微微呈 S 型弯曲的可通行窄缝。离散多项式采样（见 [053 采样规划](053-sampling-planning.md)）预先固定的几条终点曲线要么前角擦左车、要么后轮擦水马；而数值优化规划（Optimization-Based Motion Planning）把整条轨迹离散成数十个连续可调的控制点变量，在毫秒级时间内精确捏出一条既严格贴合左右净距走廊、又让方向盘曲率变化率（横向加加速度）最小的最优光滑曲线。

但优化器绝不是“把所有愿望塞进公式就能自动吐出全局最优”的魔法盒：直接在二维平面上写圆盘避障 $(x - x_{\text{obs}})^2 + (y - y_{\text{obs}})^2 \ge r^2$ 是一个**高度非凸问题**（从左绕和从右绕中间隔着障碍物，梯度下降落进哪一侧取决于初值）；把硬边界图省事改成有限权重的二次惩罚项，又会在关键时刻放出越界擦碰的轨迹。

## 一、为什么必须“先定同伦走廊凸化，再解凸二次规划（QP）”？

在二维平面里，假设原点 $(0, 0)$ 处停着半径 $r = 1.0\text{ m}$ 的障碍物。左绕点 $\mathbf{p}_L = (0, +2.0)\text{ m}$ 和右绕点 $\mathbf{p}_R = (0, -2.0)\text{ m}$ 都在无碰撞自由空间内，但两者的凸组合中点 $\frac{1}{2}\mathbf{p}_L + \frac{1}{2}\mathbf{p}_R = (0, 0)$ 恰恰穿进障碍物正中心！这意味着**包含左右绕行多分支的原始避障可行域不是凸集**。通用非线性规划（NLP，如 IPOPT / SQP）在此类非凸空间求解时不仅耗时波动大，还极易卡在糟糕的局部极小值里。

```mermaid
flowchart LR
  A["上游行为决策 / DP 粗搜选定绕行同伦分支 (左绕或右绕)"] --> B["沿参考线提取每步线性凸走廊 [l_min(s_k), l_max(s_k)]"]
  B --> C["构造半正定海森矩阵 P ⪰ 0 与分段三阶连续等式/不等式矩阵 A"]
  C --> D["凸二次规划求解器 (OSQP): 0.5 zᵀPz + qᵀz, l_bnd ≤ Az ≤ u_bnd"]
  D --> E{"核验求解器返回码 status 与松弛量 ε"}
  E -->|"solved 且硬边界零违约"| F["还原笛卡尔平滑路径/速度曲线交付下游"]
  E -->|"primal_infeasible / 超时"| G["触发备用走廊重算或安全降级制动"]
```

工业界（如 Baidu Apollo EM Planner / Piecewise-Jerk Planner 与 Autoware Path Optimizer）的标准破局方案是**“决策凸化 + 凸二次规划（Convex QP）”**：先由行为层或粗动态规划（DP）拍板每个障碍物从左侧绕还是右侧绕，将可行空间锁死在一条单连通的线性上下界走廊 $l_{\min}(s) \le l(s) \le l_{\max}(s)$ 内；一旦可行域变成线性多面体且目标函数为正定/半正定二次型，**任何局部最优解在数学上就严格等价于唯一全局最优解**，可用 ADMM 算子分裂求解器（如 OSQP）在 $2\text{–}5\text{ ms}$ 内稳定求出。

## 二、Frenet 分段常三阶导路径平滑 QP 的完整矩阵方程

沿平滑参考线以等弧长步长 $\Delta s$（例如 $\Delta s = 0.5\text{ m}$，$N = 120$ 步覆盖 $60\text{ m}$）离散化。定义每个桩点 $k \in \{0, 1, \dots, N-1\}$ 的三维横向状态为偏移 $l_k = l(s_k)$、一阶弧长导数（相对参考线切角近似）$l'_k = \frac{dl}{ds}(s_k)$、二阶弧长导数（相对曲率近似）$l''_k = \frac{d^2 l}{ds^2}(s_k)$，相邻两桩点间的**三阶导数（空间横向加加速度）**记为分段常数 $\dddot{l}_k = \frac{l''_{k+1} - l''_k}{\Delta s}$。

将全部待优化决策变量堆叠为列向量 $\mathbf{z} = [l_0, l'_0, l''_0, \dots, l_{N-1}, l'_{N-1}, l''_{N-1}]^\top \in \mathbb{R}^{3N}$，对接 OSQP 标准形式：

$$
\min_{\mathbf{z} \in \mathbb{R}^{3N}} \ \frac{1}{2}\mathbf{z}^\top \mathbf{P}\mathbf{z} + \mathbf{q}^\top \mathbf{z} \qquad \text{s.t.} \quad \mathbf{l}_{\text{bnd}} \le \mathbf{A}\mathbf{z} \le \mathbf{u}_{\text{bnd}}
$$

### 1. 二次目标函数（平滑性 + 参考线贴合度）

$$
J(\mathbf{z}) = \sum_{k=0}^{N-1} \Big( w_l (l_k - l_{\text{ref},k})^2 + w_{dl} {l'_k}^2 + w_{ddl} {l''_k}^2 \Big) + w_{dddl} \sum_{k=0}^{N-2} \left(\frac{l''_{k+1} - l''_k}{\Delta s}\right)^2
$$

各项物理职责一目了然：
- $w_l (l_k - l_{\text{ref},k})^2$：把路径拉向期望中心线 $l_{\text{ref},k}$（展开后交叉项 $-2 w_l l_{\text{ref},k} l_k$ 填入线性向量 $\mathbf{q}$，平方项填入对称半正定矩阵 $\mathbf{P} \succeq 0$）；
- $w_{dl} {l'_k}^2$：抑制车身相对车道切线的斜穿摆角；
- $w_{ddl} {l''_k}^2$：最小化额外转向曲率（减小横向加速度）；
- $w_{dddl} \left(\frac{l''_{k+1} - l''_k}{\Delta s}\right)^2$：**核心三阶平滑项（$\dddot{l}^2$）**，直接惩罚曲率随弧长的突变率，保证方向盘转动速率连续柔和（纵向速度平滑 QP 结构完全同构，仅需将弧长变量 $(l, l', l'', \dddot{l}, \Delta s)$ 替换为时间变量 $(s, \dot{s}, \ddot{s}, \dddot{s}, \Delta t)$）。

### 2. 等式连续性与障碍物走廊不等式约束（统一拼入稀疏矩阵 $\mathbf{A}$）
- **初始状态锚定等式**（上下界相等 $\mathbf{l}_{\text{bnd}} = \mathbf{u}_{\text{bnd}}$）：$[l_0, l'_0, l''_0]^\top = [l_{\text{init}}, l'_{\text{init}}, l''_{\text{init}}]^\top$；
- **分段常三阶导精确积分连续性等式**（$k = 0, \dots, N-2$，对 $\dddot{l}(s) \equiv \frac{l''_{k+1} - l''_k}{\Delta s}$ 在 $[s_k, s_{k+1}]$ 积分一次和两次）：

    $$
    l'_{k+1} - l'_k - \frac{\Delta s}{2} l''_k - \frac{\Delta s}{2} l''_{k+1} = 0
    $$

    $$
    l_{k+1} - l_k - \Delta s\, l'_k - \frac{\Delta s^2}{3} l''_k - \frac{\Delta s^2}{6} l''_{k+1} = 0
    $$

- **障碍物走廊与整车前后轴外廓不等式约束**：不仅后轴中心 $l_k$ 不能出走廊，设后轴到车头前悬距离为 $d_f$、到车尾后悬距离为 $d_r$、车宽为 $W$，在小偏角线性近似下，车头与车尾左右四个角点必须同时落在无碰走廊 $[l_{\min}(s_k), l_{\max}(s_k)]$ 内：

    $$
    l_{\min}(s_k) + \frac{W}{2} \le l_k + d_f l'_k \le l_{\max}(s_k) - \frac{W}{2}, \qquad l_{\min}(s_k) + \frac{W}{2} \le l_k - d_r l'_k \le l_{\max}(s_k) - \frac{W}{2}
    $$

- **转向曲率物理上限约束**：$|l''_k + \kappa_r(s_k)| \le \kappa_{\max} = \frac{\tan\delta_{\max}}{L}$。

## 三、手算算例：纵向制动 QP 的边界激活与不可行证明、软硬约束越界反例

### 算例 1：两步纵向制动 QP 从无约束最优 $\to$ 边界激活 $\to$ 物理不可行的完整推演
设自车初速度 $v_0 = 4.0\text{ m/s}$，分两段各 $\Delta t = 1.0\text{ s}$ 施加分段常加速度 $a_0, a_1$。物理制动硬约束要求：(1) $2.0\text{ s}$ 末车速精确归零 $v_2 = v_0 + a_0 + a_1 = 0 \implies a_0 + a_1 = -4.0$；(2) 每段加速度受路面与制动上限限制 $a_k \in [-3.0,\ 0.0]\text{ m/s}^2$。最小化制动能量平滑目标 $J = a_0^2 + a_1^2$。

先写出 $2.0\text{ s}$ 末精确总位移：$s_1 = 4.0 \times 1 + \frac{1}{2}a_0(1)^2 = 4.0 + 0.5 a_0$，$v_1 = 4.0 + a_0$；$s_2 = s_1 + v_1(1) + \frac{1}{2}a_1(1)^2 = 8.0 + 1.5 a_0 + 0.5 a_1$。代入等式 $a_1 = -4.0 - a_0$，化简得到**位移与首段减速度的线性精确关系**：

$$
s_2 = 8.0 + 1.5 a_0 + 0.5(-4.0 - a_0) = \mathbf{6.0 + a_0}
$$

考察三种停止线距离约束 $s_2 \le s_{\max}$ 下的 QP 解：
1. **宽松停止线（$s_{\max} = 5.0\text{ m}$）**：代入 $J(a_0) = a_0^2 + (-4 - a_0)^2 = 2a_0^2 + 8a_0 + 16$，求导得无约束极值 $a_0^* = -2.0,\ a_1^* = -2.0\text{ m/s}^2$，此时位移 $s_2 = 6.0 - 2.0 = \mathbf{4.0\text{ m}} \le 5.0\text{ m}$，约束未激活，$J^* = 8.0$；
2. **紧凑停止线（$s_{\max} = 3.5\text{ m}$）**：不等式 $6.0 + a_0 \le 3.5 \implies a_0 \le -2.5\text{ m/s}^2$ 激活！因 $J(a_0)$ 在 $a_0 < -2.0$ 严格单调递减，全局最优解紧贴边界：**$a_0^* = -2.5,\ a_1^* = -1.5\text{ m/s}^2$**（前重后轻制动），精确停在 $s_2 = \mathbf{3.5\text{ m}}$，$J^* = 6.25 + 2.25 = 8.5$；
3. **超限停止线（$s_{\max} = 2.5\text{ m}$）**：停止线要求 $6.0 + a_0 \le 2.5 \implies a_0 \le -3.5\text{ m/s}^2$，与轮胎/执行器减速度下界 $a_0 \ge -3.0\text{ m/s}^2$ 直接冲突（即使首段拉满 $-3.0$、次段 $-1.0$，最短物理停车距离仍为 $3.0\text{ m} > 2.5\text{ m}$）！此时可行集为空集 $\varnothing$，OSQP 严格返回 **`primal_infeasible`（原问题不可行证书）**——这不是求解器不够聪明，而是当前车速与制动上限下物理必越线，系统必须立即切入紧急避险（如触发最大附着 AEB 或借道转向避让）。

### 算例 2：把硬边界改成有限二次惩罚为何必然泄漏越界？
设参考线吸引目标偏好 $y \to 1.0\text{ m}$，而护栏硬边界要求 $y \le 0.0\text{ m}$。硬约束 QP 解显然紧贴边界 $y^* = 0.0\text{ m}$。
若删掉硬约束，改写成无约束软惩罚目标 $J_{\text{soft}}(y) = (y - 1)^2 + \lambda \cdot \max(y, 0)^2$（$\lambda > 0$）：在 $y > 0$ 侧求导令 $2(y - 1) + 2\lambda y = 0$，解析最优解恒为：

$$
y^* = \frac{1}{1 + \lambda} > 0
$$

哪怕把惩罚权重调到 $\lambda = 99$，最优解依然越过护栏 $y^* = 0.01\text{ m}$；若多处代价叠加把吸引项放大十倍，越界量同步放大十倍！工程上的规范做法是：**物理刚体碰撞红线必须保留为硬不等式约束，仅在硬红线内侧的“舒适安全余量缓冲带（Buffer Zone）”上引入非负松弛变量 $\epsilon_k \ge 0$**（令 $l_k \le l_{\max,\text{comfort}} + \epsilon_k$ 且同时严守 $l_k \le l_{\max,\text{hard}}$，并在目标中对 $\epsilon_k$ 施加 L1 精确惩罚 + 二次惩罚），既防止轻微压上缓冲带就报无解宕机，又死守物理不碰撞底线。

## 四、一手论文与求解器文档证据锚点

1. **Baidu Apollo EM / Piecewise-Jerk Motion Planner（Fan 等，`arXiv:1807.08048`）**：确立了工业界广泛采用的 Frenet 迭代路径 QP + 速度 QP 分段常三阶导架构，实车控制周期内单次 QP 维度约 $300\text{–}600$ 维，耗时控制在数毫秒级。
2. **OSQP 求解器收敛判据与状态码契约（Stellato 等，*Math. Prog. Comp.* 2020 及官方文档 `Status values and errors`）**：基于交替方向乘子法（ADMM）监控原始残差 $\| \mathbf{A}\mathbf{z} - \mathbf{y} \|_\infty \le \epsilon_{\text{prim}}$ 与对偶残差。车端代码严禁“只要拿到返回的浮点数组就往控制器塞”，必须显式分支处理返回码：`OSQP_SOLVED`（正常收敛）、`OSQP_SOLVED_INACCURATE`（仅满足放宽 $10$ 倍的残差容差，需复核硬边界最大违约量）、`OSQP_PRIMAL_INFEASIBLE`（走廊矛盾无解）与 `OSQP_MAX_ITER_REACHED / TIME_LIMIT_REACHED`（未收敛超时，返回的中间迭代向量可能严重断裂不连续！）。

## 五、失效边界与工程代价

1. **小航向差线性化在大角度绕障时的几何失真**：上述四角的线性包络式 $l_k + d_f l'_k \pm W/2$ 隐含了 $\sin(\theta - \theta_r) \approx l'$、$\cos(\theta - \theta_r) \approx 1$ 的小角度近似。当窄路大角度斜穿（$|\theta - \theta_r| > 25^\circ$）时，真实横向半宽投影为 $\frac{W}{2}\cos\Delta\theta + d_f \sin\Delta\theta$，线性式会产生数十厘米的角点包络误差，需切回笛卡尔序列凸化（SCP / SQP）迭代线性化。
2. **量纲尺度失衡导致海森矩阵病态**：若把位移单位写成毫米（数值 $10^3$）而曲率仍是 $\text{m}^{-1}$（数值 $10^{-2}$），$\mathbf{P}$ 矩阵条件数恶化超 $10^{10}$，一阶 ADMM 迭代数会从几十步暴增至数千步超时，所有状态与权重必须按物理特征尺度做无量纲归一化。

---

- **对应导论章节**：[第六章 自己应该怎么走：规划是一场有约束的选择](../book/index.md#chapter-06) · [核心术语速查](../glossary.md)
- **上一篇**：[053 采样规划：PRM、RRT 与 RRT*](053-sampling-planning.md) · **下一篇**：[055 时空规划：速度与动态冲突](055-spatiotemporal-planning.md) · [返回百篇总目录](../catalog.md)
