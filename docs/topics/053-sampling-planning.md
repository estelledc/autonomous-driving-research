# 053 采样规划：PRM、RRT 与 RRT*

自动驾驶中的“采样规划（Sampling-Based Planning）”包含两条适用场景截然不同、在工程文献里却常常同名出现的技术支流：
1. **开放无结构连续空间中的随机树/路网采样（PRM、RRT、RRT*）**：在缺乏车道中心线引导的露天矿区、异形停车场或高维机械臂/拖挂车状态空间中，不预先划分密集网格，而是通过随机撒点生长连通树；
2. **结构化道路中的 Frenet 自然坐标系 $(s, l)$ 纵横向解耦多项式轨迹采样（Werling 等，ICRA 2010）**：在城市与高速车道上，顺着参考中心线把二维弯曲运动拆解为纵向弧长进度 $s(t)$ 与横向偏移 $l(t)$，批量采样终端状态并解析生成平滑五次/四次多项式轨迹簇。

把这两套采样机制的状态传播方程、最优性收敛条件以及 **Frenet 坐标系在大曲率急弯处的几何奇异崩溃边界**放在一起对照，才能清楚何时该用随机树、何时该用多项式晶格（Lattice）。

## 一、随机采样规划：PRM、RRT 与 RRT* 渐近最优重连

### 1. RRT 增量生长与 RRT* 父节点重选 + 邻域重连（Rewire）
设连续构型空间为 $\mathcal{X} \subset \mathbb{R}^d$，自由无碰撞子空间为 $\mathcal{X}_{\text{free}}$。
- **PRM（概率路线图）**：离线或多查询阶段在 $\mathcal{X}_{\text{free}}$ 随机采样点集并连接局部无碰邻居构成无向路网图，适合静态环境多次查询；但在每秒都在变化的动态道路交通中，旧边每帧都需重验碰撞，复用收益低。
- **RRT（快速探索随机树，LaValle）**：从根节点 $\mathbf{x}_{\text{init}}$ 出发，每轮均匀采样 $\mathbf{x}_{\text{rand}}$，在现有树中找最近节点 $\mathbf{x}_{\text{near}}$（得益于 Voronoi 区域体积偏置，周围越空旷的树节点被抽中概率越大，驱动树快速朝未知空地扩张），用局部运动学控制器 `Steer` 朝目标推进步长 $\eta$ 得到 $\mathbf{x}_{\text{new}}$；若整段连续运动通过扫掠碰撞校验（`MotionValidator`），即接入树中。**但标准 RRT 从不修改既有父子边，搜出的路径带有明显的随机锯齿绕远，即使采样无穷多次也绝不收敛到最优解**（Karaman & Frazzoli, IJRR 2011, `arXiv:1105.1186v1` 定理证明标准 RRT 几乎必然收敛到次优解）。
- **RRT*（渐近最优随机树，`arXiv:1105.1186v1` 第 3.3 节 Algorithm 6）**：在 $\mathbf{x}_{\text{new}}$ 周围半径 $r_n = \min\left\{\gamma\left(\frac{\ln n}{n}\right)^{1/d},\ \eta\right\}$（$n$ 为当前节点总数）的超球邻域 $\mathcal{X}_{\text{near}}$ 内增加两步局部树重构：
    1. **ChooseParent（挑最便宜父节点）**：不盲目连最近邻，而是遍历 $\mathbf{x} \in \mathcal{X}_{\text{near}}$，选择满足无碰连接且使累计代价 $\text{Cost}(\mathbf{x}) + c(\mathbf{x}, \mathbf{x}_{\text{new}})$ 最小的节点作为 $\mathbf{x}_{\text{new}}$ 的父节点；
    2. **Rewire（反向重连改善老邻居）**：再遍历 $\mathbf{x} \in \mathcal{X}_{\text{near}}$，若改道经由 $\mathbf{x}_{\text{new}}$ 到达 $\mathbf{x}$ 无碰撞且代价更低（$\text{Cost}(\mathbf{x}_{\text{new}}) + c(\mathbf{x}_{\text{new}}, \mathbf{x}) < \text{Cost}(\mathbf{x})$），则剪断 $\mathbf{x}$ 原父边，改挂到 $\mathbf{x}_{\text{new}}$ 名下并递归更新其子树累计代价。

在正间隙鲁棒可行假设下，RRT* 同时具备**概率完备性**（$n \to \infty$ 时找到解概率趋于 $1$）与**渐近最优性**（$n \to \infty$ 时最优路径代价几乎必然收敛于 $c^*$）；但在车端硬实时预算（如 $50\text{ ms}$）内，有限次采样**既不保证必能穿过极窄通道，也不提供当前解距全局最优的确定性误差上界**。

## 二、结构化道路采样：Frenet $(s, l)$ 解耦与最小 Jerk 多项式簇

在弯曲车道上用笛卡尔坐标 $(x(t), y(t))$ 直接耦合规划，连写一条“沿弯道匀速居中行驶”都要频繁对齐切线与法线。Werling 等在经典论文 *Optimal Trajectory Generation for Dynamic Street Scenarios in a Frenet Frame*（IEEE ICRA 2010）中引入以平滑参考中心线 $\mathbf{r}(s)$（弧长参数 $s$、切向角 $\theta_r(s)$、曲率 $\kappa_r(s)$、单位左法向量 $\mathbf{n}_r(s) = [-\sin\theta_r(s), \cos\theta_r(s)]^\top$）为基底的 **Frenet 自然坐标系 $(s, l)$**：

$$
\mathbf{p}(s, l) = \mathbf{r}(s) + l\,\mathbf{n}_r(s)
$$

```mermaid
flowchart LR
  A["笛卡尔初态转 Frenet: (s₀, ṡ₀, s̈₀) 与 (l₀, l̇₀, l̈₀)"] --> B["批量采样终端网格 (T_i, l_j, ṡ_k)"]
  B --> C["解析闭合求解横向五次多项式 l(t) + 纵向四次/五次多项式 s(t)"]
  C --> D["逆变换回笛卡尔系 (x, y, θ, κ, v, a)"]
  D --> E["硬剔除超最大曲率 κ_max / 最大加速度 / 碰撞轨迹，取 J 最小者"]
```

### 1. 为什么用五次与四次多项式？
为了保证乘坐平顺性并精确衔接当前时刻的连续状态（位置、速度、加速度跨周期无跳变），Werling 证明在固定时长 $T$ 内最小化加加速度平方积分（Minimum-Jerk Functional）$J_t = \int_0^T \dddot{q}(t)^2 dt$ 的变分极值解恰为多项式：
- **横向变道/避障偏移 $l(t)$（两端固定 6 个边界条件 $\to$ 五次多项式）**：
    给定初态 $(l_0, \dot{l}_0, \ddot{l}_0)$ 与采样终态 $(l_T, \dot{l}_T = 0, \ddot{l}_T = 0)$（变道结束时平行对齐目标车道），唯一确定五次多项式：

    $$
    l(t) = a_0 + a_1 t + a_2 t^2 + a_3 t^3 + a_4 t^4 + a_5 t^5
    $$

    其中前三个系数由初态直接读出：$a_0 = l_0,\ a_1 = \dot{l}_0,\ a_2 = \frac{1}{2}\ddot{l}_0$；后三个系数 $(a_3, a_4, a_5)$ 由 $3\times 3$ 线性方程组在微秒内解析闭合求出，单次采样数千条候选也仅需几毫秒。
- **纵向巡航速度保持 $s(t)$（终端位置自由、固定终端车速 $\to$ 四次多项式）**：
    巡航或跟车调速无需锁死 $T$ 秒后的绝对里程 $s_T$，只需给定初态 $(s_0, \dot{s}_0, \ddot{s}_0)$ 与目标巡航速度 $(\dot{s}_T = v_{\text{des}}, \ddot{s}_T = 0)$ 共 $5$ 个边界条件，故采用**四次多项式** $s(t) = b_0 + b_1 t + b_2 t^2 + b_3 t^3 + b_4 t^4$（若遇红灯定点停车或跟车定点保持，需锁死 $s_T$，则纵向同样切回五次多项式）。

### 2. Frenet 到笛卡尔的变换与高曲率奇异死区（$1 - \kappa_r(s) l \le 0$）
对 $\mathbf{p}(t) = \mathbf{r}(s(t)) + l(t)\mathbf{n}_r(s(t))$ 求时间导数，利用 Frenet-Serret 平面公式 $\frac{d\mathbf{t}_r}{ds} = \kappa_r \mathbf{n}_r$、$\frac{d\mathbf{n}_r}{ds} = -\kappa_r \mathbf{t}_r$，得到车体真实笛卡尔速度向量：

$$
\dot{\mathbf{p}}(t) = \dot{s}\big(1 - \kappa_r(s)\,l\big)\mathbf{t}_r(s) + \dot{l}\,\mathbf{n}_r(s)
$$

盯紧切向分量里的缩放因子 **$1 - \kappa_r(s)\,l$**！这就是 Frenet 规划最著名的物理失效边界：
- 设参考线在急弯处向左弯，曲率 $\kappa_r(s) > 0$，曲率圆半径为 $R_r = 1 / \kappa_r(s)$，圆心就在参考线左侧法向距离 $l = +R_r$ 处；
- 当车辆向弯心内侧偏移靠近甚至越过曲率圆心（即 **$l \ge \frac{1}{\kappa_r(s)} = R_r$**）时，$1 - \kappa_r(s) l \le 0$！此时法线束在圆心处相交翻转，**同一个笛卡尔坐标点会映射到多个不同的参考线弧长 $s$（最近点投影多值跳变）**，且弧长导数变换公式 $\dot{s} = \frac{v \cos(\theta - \theta_r)}{1 - \kappa_r(s) l}$ 分母归零爆出 `NaN / Inf` 或符号倒转！

## 三、手算算例：五次多项式变道闭合计算、高曲率奇异崩溃与 RRT* 重连

### 算例 1：五次多项式平顺变道的位移、峰值速度与峰值加速度手算
设车辆沿直道以 $v_x = 15\text{ m/s}$ 匀速居中行驶，初态 $(l_0, \dot{l}_0, \ddot{l}_0) = (0, 0, 0)$，计划用 $T = 4.0\text{ s}$ 平顺向左变道 $\Delta l = l_T = +3.50\text{ m}$，终态 $\dot{l}_T = 0, \ddot{l}_T = 0$。
1. 由初态得 $a_0 = a_1 = a_2 = 0$。令归一化时间 $\tau = t / T \in [0, 1]$，代入 $l(T)=\Delta l,\ \dot{l}(T)=0,\ \ddot{l}(T)=0$ 解出标准五次过渡曲线：

    $$
    l(t) = \Delta l \big(10\tau^3 - 15\tau^4 + 6\tau^5\big) = 3.50\left[10\left(\frac{t}{4}\right)^3 - 15\left(\frac{t}{4}\right)^4 + 6\left(\frac{t}{4}\right)^5\right]
    $$

2. **中点与峰值运动量核查**：
    - 中点 $t = 2.0\text{ s}$（$\tau = 0.5$）：$l(2.0) = 3.50 \times (1.25 - 0.9375 + 0.1875) = \mathbf{1.75\text{ m}}$（恰跨在车道分界线上），此时横向速度达全局峰值 $\dot{l}_{\max} = \frac{15}{8}\frac{\Delta l}{T} = 1.875 \times \frac{3.50}{4.0} = \mathbf{1.641\text{ m/s}}$，横向加速度 $\ddot{l}(2.0) = 0$；
    - 峰值横向加速度时刻：令 $\dddot{l}(t) = 0 \implies 60\tau - 360\tau^2 + 360\tau^3 = 0 \implies \tau^* = \frac{3 \mp \sqrt{3}}{6} \approx 0.2113$（即 $t \approx 0.845\text{ s}$ 与 $3.155\text{ s}$），代入得：

        $$
        |\ddot{l}|_{\max} = \frac{10}{\sqrt{3}}\frac{\Delta l}{T^2} \approx 5.7735 \times \frac{3.50}{16.0} \approx \mathbf{1.263\text{ m/s}^2}
        $$

        远低于 $2.0\text{ m/s}^2$ 舒适上限，且最大曲率 $\kappa_{\max} \approx |\ddot{l}|_{\max} / v_x^2 = 1.263 / 225 \approx 0.0056\text{ m}^{-1}$ 轻松满足转向限制。

### 算例 2：急弯掉头处 Frenet 奇异数值崩溃手算
设路口掉头参考线在弯顶曲率半径为 $R_r = 8.0\text{ m}$（$\kappa_r = +0.125\text{ m}^{-1}$）。若相邻内侧借道车辆或大横向采样点取到 $l = +8.5\text{ m}$：
- 缩放因子 $1 - \kappa_r l = 1 - 0.125 \times 8.5 = \mathbf{-0.0625 < 0}$！
- 假设该车在笛卡尔系以 $v = 4.0\text{ m/s}$ 平行于参考线切向前进（$\theta = \theta_r$），代入投影进度率公式竟算出 $\dot{s} = \frac{4.0 \times 1}{-0.0625} = \mathbf{-64.0\text{ m/s}}$——车明明在以 $4\text{ m/s}$ 往前开，Frenet 坐标却显示它在以 $64\text{ m/s}$ 高速倒退！因此工程代码必须在入口处强加管状有效域断言 $|l| \le (1 - \delta_{\text{margin}}) / |\kappa_r(s)|$（通常要求 $1 - \kappa_r l \ge 0.3$），并在大曲率掉头/泊车工况切回笛卡尔系规划。

### 算例 3：RRT* 邻域重连改善累计代价与窄通道采样次数账本
- **RRT* 重连算例**：树中已有节点 $A$（累计代价 $g(A)=8$）、$B$（$g(B)=3$）和 $C$（$g(C)=10$）。新节点 $N$ 落入邻域，局部无碰边长 $c(A, N)=1$、$c(B, N)=2$、$c(N, C)=2$。虽然 $A$ 离 $N$ 最近（距离 $1 < 2$），但 `ChooseParent` 比较 $8+1=9 > 3+2=5$，选 $B$ 为父节点得 $g(N)=5$；紧接着 `Rewire` 发现经 $N$ 到 $C$ 总代价为 $5 + 2 = \mathbf{7 < 10}$，遂剪断 $C$ 旧父边改挂到 $N$，局部路径瞬间拉直。
- **窄通道采样瓶颈**：若必经窄缝在 $(x, y, \theta)$ 三维空间仅占 $p = 1\%$ 的有效测度，独立均匀采样 $100$ 次至少命中该区域一次的概率仅为 $1 - 0.99^{100} \approx 63.4\%$（需 $299$ 次才达 $95\%$），且命中后还要能从已有树无碰连过去，解释了为何纯均匀 RRT 在窄车位中耗时波动剧烈。

## 四、一手论文与开源库证据锚点

1. **Werling 等（IEEE ICRA 2010）**：奠定了高速与城市动态场景下 Frenet $(s, l)$ 纵横向多项式采样晶格架构，证明了最小 Jerk 变分原理与五次/四次边界值多项式的等价性，以及跟车、超车、定点停车三类纵向模式的统一代价筛选流程。
2. **Karaman & Frazzoli（IJRR 2011，`arXiv:1105.1186v1`）**：严格证明了标准 RRT/PRM 的次优性极限，给出 RRT* / PRM* 渐近最优重连半径缩放律 $r_n \propto (\frac{\ln n}{n})^{1/d}$。
3. **OMPL（Open Motion Planning Library）运动校验规范**：在 `ompl::base::MotionValidator` 中强制将单点无碰（`StateValidityChecker`）与两点间整段连接弧无碰拆分为独立接口，防止大步长连接跨过薄墙障碍（例如从 $x=0$ 连到 $x=1$ 跳过占 $[0.45, 0.55]$ 的护栏）。

## 五、失效边界与工程代价

1. **离散采样栅格的“窄缝漏解（Resolution Gap）”**：Frenet 晶格若只在横向按 $\Delta l = 0.5\text{ m}$ 采样 $7$ 个终点（$[-1.5, -1.0, \dots, +1.5]\text{ m}$），当左右两台违停车之间恰好留出一条中心位于 $l = +0.25\text{ m}$、净余量仅 $\pm 0.15\text{ m}$ 的安全通道时，$l = 0.0\text{ m}$ 擦左车、$l = +0.5\text{ m}$ 擦右车，离散采样器直接宣布全部碰撞无解！要在连续走廊内挤出精确微调解，必须进入下一篇 [054 优化规划](054-optimization-planning.md)。
2. **纵横向强解耦在高速急弯下的动力学失配**：单独看横向 $l(t)$ 平滑、单独看纵向 $s(t)$ 也没超限，但两者在弯道合成回笛卡尔系后，总水平加速度 $\sqrt{a_{\text{lon}}^2 + a_{\text{lat}}^2}$ 可能突破轮胎附着摩擦圆 $\mu g$，必须在笛卡尔还原阶段做整车耦合复核。

---

- **对应导论章节**：[第六章 自己应该怎么走：规划是一场有约束的选择](../book/index.md#chapter-06) · [核心术语速查](../glossary.md)
- **上一篇**：[052 搜索规划：状态空间、启发式与代价](052-search-planning.md) · **下一篇**：[054 优化规划：目标、约束与局部最优](054-optimization-planning.md) · [返回百篇总目录](../catalog.md)
