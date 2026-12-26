# 自动驾驶 071：碰撞指标与开环陷阱——几何相交、归责分类、分母口径与盲驾幻觉

读自动驾驶评测表时，最容易让人误判安全性的有两个数字：**开环测试集上的“碰撞率 $0.14\%$ / L2 误差 $0.37\text{ m}$”**，以及**闭环仿真报告里的“无责任碰撞得分（No At-Fault Collisions）$= 1.0$”**。

前者可能是因为一个根本不看相机和激光雷达、只顺着当前车速直行外推的“瞎子多层感知机（AD-MLP）”，恰好在 $75\%$ 都是平直道路的数据集上刷出了极低误差；后者则可能是在仿真里实实在在发生了车体几何碰撞，只是按源码里的速度优先级与车道归责启发式被豁免了扣分。要把“碰撞”这两个字读成可靠证据，必须先拆穿开环指标陷阱，再顺着开源评测源码把几何相交、事件去重、归责筛选和分母口径逐层剥开。

---

## 1. 开环 L2 与开环碰撞率陷阱：为什么“直行摆烂策略”能刷出顶尖分数？

在 nuScenes 等感知导向数据集上流行的**开环规划评测（Open-loop Evaluation）**，每一帧都把车辆强行拽回人类司机的真实历史位置，让模型预测未来 $3\text{ s}$（$6$ 个时刻，$2\text{ Hz}$）的路点 $\hat{\tau}_{1:6}$，再计算两项指标：
1. **位移误差（L2 / ADE）**：预测路点与人类专家记录路点的欧氏距离；
2. **开环碰撞率（Open-loop Collision Rate）**：把预测路点套上自车矩形框，检查是否与当前日志记录的他车真值三维框（或真值占用栅格）发生几何重叠。

这套看似直观的协议藏着三个致命漏洞（Zhai et al., *AD-MLP*, 2023；Dauner et al., *NAVSIM*, NeurIPS 2024, §1–2；Jia et al., *Bench2Drive*, NeurIPS 2024, §1 & Table 3）：

### (1) 场景分布极度失衡与自车运动学捷径

nuScenes 验证集中**约 $75\%$ 的片段只需顺着当前车道继续直行**，且早期评测惯例还把人类真实轨迹终点离散化成左转/直行/右转指令喂给模型。
- **AD-MLP 盲驾反例**：完全丢掉全部 6 路相机图像和激光雷达点云，仅把自车过去的速度、加速度和运动历史喂进一个极简 MLP 做运动学惯性外推，就能在 nuScenes 开环评测中拿到与重型视觉端到端大模型平起平坐的顶尖 L2 误差与极低碰撞率；同样，在 [067 VAD](067-vad.md) 原文 Table 1 中，给 `VAD-Base` 接通自车运动状态直通（`ego status`），开环平均 L2 立刻从 $0.72\text{ m}$ 腰斩至 $0.37\text{ m}$，开环碰撞率从 $0.22\%$ 跌至 $0.14\%$。
- **一上闭环立刻归零**：一旦进入动作真正改变下一帧位置的闭环仿真（Bench2Drive Table 3，220 条交互路线），这个开环刷分的 `AD-MLP` 遇到弯道和障碍物寸步难行，**闭环全程成功率（Success Rate）直接跌至 $0.00\%$**（综合驾驶分仅 $18.05$）。

### (2) 惩罚安全避让轨迹、掩盖累积漂移

- **多峰惩罚错误**：人类司机在日志里选择从障碍车左侧绕行，若模型规划出一条完全无碰撞的右侧绕行或提前平稳减速轨迹，开环 L2 会判它误差高达 $2.3\text{ m}$（劣于贴着人类轨迹擦碰障碍物的 $0.5\text{ m}$ 危险轨迹，见 NAVSIM Figure 1）；
- **无误差累积**：开环每过 $0.5\text{ s}$ 就由真值替模型免费把车扶正，永远测不出偏离 $0.2\text{ m}$ 后会不会一路冲上马路牙子；
- **代码口径不统一**：不同论文的开环碰撞统计在“车体框栅格化分辨率”“是否用掩码剔除人类真值框本身就与噪点标注框重叠的时刻（如 UniAD `planning_metrics.py`）”以及“3 秒取逐时刻均值还是任一时刻触发算一次”上各自实现，跨论文直接对比小数点后两位的百分比极易产生误判。

---

## 2. 闭环碰撞指标五层拆解：锚定 `nuplan-devkit` 固定源码

即便进入闭环仿真，报告里的“碰撞分”也不是物理事实的直接拷贝，而是经过**几何检测 $\to$ 时间采样 $\to$ 对象去重 $\to$ 归责筛选 $\to$ 阈值映射**五道程序规则加工出来的产物。以下沿 `nuplan-devkit` 固定提交（`e924167`）的实际执行代码逐层核对：

```mermaid
flowchart LR
  S["同帧自车与目标二维有向框<br/>(x, y, ψ, L, W)"] --> G["1. 几何相交 (oriented_box.py)<br/>外接圆半径粗筛 → 矩形多边形相交"]
  G --> D["2. 场景级按对象 ID 去重<br/>同一 track_token 全程只记首次"]
  D --> T["3. 五级严格优先级分类<br/>自车静止 → 对方静止 → 后碰 → 前杠碰 → 侧碰"]
  T --> F["4. 结合车道连通性筛选<br/>at-fault 责任碰撞子集"]
  F --> M["5. 按对象类别阈值计分<br/>max(0, 1 - n / (k + 1))"]
```

### 第一层：有向包围盒（OrientedBox）几何判定与离散采样漏检

1. **外接圆粗筛 vs 多边形精筛（`oriented_box.py: in_collision`）**：
    程序先计算两车中心距离是否严格小于两者外接圆半径之和（粗筛），通过后再调用二维多边形 `intersects` 检查矩形边框是否真重叠。
    - **手算几何对比**：设自车与旁车均为长 $L = 4.0\text{ m}$、宽 $W = 2.0\text{ m}$ 的标准轿车，单车外接圆半径为 $r = \sqrt{(4/2)^2 + (2/2)^2} = \sqrt{5} \approx 2.236\text{ m}$，两车外接圆半径和为 **$4.472\text{ m}$**。当两车在相邻车道平行并排、横向中心相距 $3.0\text{ m}$ 时，两车侧面实际留有 $3.0 - (1.0 + 1.0) = \mathbf{1.0\text{ m}}$ 的安全净空，但外接圆早已深度重叠（$3.0 < 4.472$），必须靠第二步多边形精筛排除；反过来，若两车同向首尾纵列、中心相距 $4.0\text{ m}$，保险杠就已经发生接触。
2. **离散时间步穿越漏检（Tunneling）**：
    指标仅在仿真离散历史采样时刻逐帧检查框相交。设一维交汇中自车中心停在 $0\text{ m}$（车宽 $2\text{ m}$，占据 $[-1, +1]$），高速横穿目标（长 $2\text{ m}$）在相邻两次采样之间从 $-3\text{ m}$ 移动到 $+3\text{ m}$：两次采样时刻双方中心距均为 $3\text{ m} > 2\text{ m}$（均无重叠），但中间时刻目标必然完整穿过自车车体。采样步长越大、相对速度越高，擦角与高速横穿漏检风险越高。

### 第二层：场景级首次对象去重（十帧持续刮蹭算几次？）

在 `no_ego_at_fault_collisions.py` 的 `find_new_collisions` 中，场景外层维护一个“已碰撞目标 ID 集合”。**一旦某个 `track_token` 被记入集合，该场景后续任何帧与同一目标的接触（哪怕分开后第二次再撞上同一辆车）全部跳过，不再新增计数。**

- **三种计数口径算例**：设在 $10$ 帧片段内，目标 A 在第 `2, 3, 8` 帧与自车重叠，目标 B 在第 `8` 帧与自车重叠：
    - **按场景唯一碰撞对象数（nuPlan 本版口径）**：$\{\text{A}, \text{B}\} \implies \mathbf{2}$；
    - **按连续接触事件段数**：A(2–3 帧)、A(8 帧)、B(8 帧) $\implies \mathbf{3}$；
    - **按逐帧对象接触条数**：$\mathbf{4}$。
    同时，该逻辑完全信赖上游提供的 `track_token` 连续性：若上游跟踪器在刮蹭中途发生 ID Switch（把同一辆车换成了新 ID），碰撞对象计数就会凭空翻倍。

### 第三层：严格先后优先级的类型判定与 `at-fault` 豁免

为什么开头的例子里“自车被撞了，`no_ego_at_fault_collisions` 却依然给满分 $1.0$”？看 `_get_collision_type` 的五级 `if-elif` 顺序判定：

1. 自车速度 $v_{\text{ego}} \le 0.05\text{ m/s}$ $\implies$ 直接归入 **`stopped_ego`（自车静止碰撞）**，不再往下判断撞在车头还是车尾；
2. 否则，若对方目标静止 $\implies$ 归入 **`stopped_track`（撞静止物）**；
3. 否则，若对方位于自车后方 $\implies$ 归入 **`active_rear`（行进中被追尾）**；
4. 否则，若自车**前保险杠线段**与对方包围盒相交 $\implies$ 归入 **`active_front`（前部主动碰撞）**；
5. 其余所有情况 $\implies$ 归入 **`active_lateral`（侧面碰撞）**。

紧接着，`classify_at_fault_collisions` 只把以下三类划入“自车有责碰撞（at-fault）”：**① 撞静止物 `stopped_track`、② 行进中前杠碰撞 `active_front`、③ 自车处于多车道/变道过渡态等特定车道连通条件下的侧面碰撞 `active_lateral`**。而 `stopped_ego` 与 `active_rear` 被整体豁免！因此，“无 at-fault 碰撞”绝不等于“没有发生物理碰撞”——若要查全部几何接触，必须同时调阅日志中的 `all_collisions`；源码注释也明确声明这套启发式规则不能替代真实交规事故责任认定。

### 第四层：名为 `collision_energy` 的速度变化量代理与阈值评分

1. **看公式与单位，别信字段名**：`collision_utils.py` 中的 `ego_delta_v_collision` 输出统计键名虽带有 `collision_energy` 字样，但声明单位是 **`meters_per_second`（$\text{m/s}$）**，实际计算的是完全非弹性动量近似下的自车速度变化量代理（默认双方质量均为 $m_{\text{ego}} = m_{\text{other}} = 2000\text{ kg}$）：

    $$
    \Delta v_{\text{proxy}} = \frac{m_{\text{other}}}{m_{\text{ego}} + m_{\text{other}}} \sqrt{v_{\text{ego}}^2 + v_{\text{other}}^2 - 2 v_{\text{ego}} v_{\text{other}} \cos\Delta\theta}
    $$

    **手算核对**：等质量默认参数下质量系数为 $0.5$。自车以 $10\text{ m/s}$ 撞击静止车（$v_{\text{other}}=0$），$\Delta v_{\text{proxy}} = 5.0\text{ m/s}$；两车均以 $10\text{ m/s}$ 正面迎头相撞（航向差 $\Delta\theta = \pi, \cos\pi = -1$），$\Delta v_{\text{proxy}} = 0.5 \times \sqrt{100 + 100 + 200} = \mathbf{10.0\text{ m/s}}$；同向同速擦碰（$\Delta\theta = 0$）则为 $0\text{ m/s}$。它既不是焦耳（$\text{J}$）动能，也未计入行人/卡车真实质量差异与车体吸能溃缩。
2. **阈值映射函数**：`_compute_collision_score` 将某类别有责碰撞计数 $n$ 按容忍参数 $k$ 映射为 $\text{score} = \max\!\big(0,\; 1 - \frac{n}{k + 1}\big)$。对车辆/行人通常取 $k = 0$（撞 $1$ 次即得 $0$ 分）；对部分静态小物体若取 $k = 1$（或 NAVSIM 中撞静态物乘 $0.5$），撞 $1$ 次仍得 $0.5$ 分——这是基准为区分严重度设定的数学折算，绝不是实车允许撞一次锥桶。

---

## 3. 分母口径：三种“碰撞率”不可混排横比

阅读论文或安全报告中的“碰撞率”时，必须先写清分子与分母的量纲。设某策略运行 $100$ 个独立闭环场景片段（合计行驶总里程 $200\text{ km}$），其中有 $10$ 个片段发生了碰撞，累计碰撞了 $12$ 个去重目标：

| 指标名称 | 计算式与数值 | 物理含义与禁止越界推论 |
|---|---|---|
| **碰撞场景占比（Episode Collision Rate）** | $10 / 100 = \mathbf{10.0\%}$ | 无量纲概率（取值 $[0,1]$），强依赖单段场景切多长（切 $15\text{ s}$ 与切 $10\text{ km}$ 不可直比） |
| **场均碰撞目标数（Collisions per Episode）** | $12 / 100 = \mathbf{0.12\text{ 个/场}}$ | 期望计数（可大于 $1$），不能写成“$12\%$ 碰撞概率” |
| **单位里程碰撞率（Collisions per km / MPI）** | $12 / 200 = \mathbf{0.06\text{ 个/km}}$ | 暴露量归一化率；但若策略遇到复杂路口立刻原地刹停不动（进度为 $0$），碰撞数虽为 $0$，分母里程也停滞，必须与 [073 通行效率](073-progress-efficiency.md) 联合考核 |

---

## 参考文献与核验锚点

- **开环评测盲驾反例与基准对比**：Jiang-Tian Zhai et al., *Rethinking the Open-Loop Evaluation of End-to-End Autonomous Driving in nuScenes (AD-MLP)*, [arXiv:2305.10430](https://arxiv.org/abs/2305.10430)；Daniel Dauner et al., *NAVSIM: Data-Driven Non-Reactive Autonomous Vehicle Simulation and Benchmarking*, NeurIPS 2024, [arXiv:2406.15349](https://arxiv.org/abs/2406.15349)（§1–2 开环位移误差缺陷与 Figure 1）；Xiaosong Jia et al., *Bench2Drive*, NeurIPS 2024, [arXiv:2406.03877](https://arxiv.org/abs/2406.03877)（Table 3 AD-MLP 开环 vs 闭环 $0.00\%$ 成功率对照）。
- **`nuplan-devkit` 固定提交源码**（commit `e9241677997dd86bfc0bcd44817ab04fe631405b`）：
    - [`oriented_box.py`](https://github.com/motional/nuplan-devkit/blob/e9241677997dd86bfc0bcd44817ab04fe631405b/nuplan/common/actor_state/oriented_box.py)（外接圆粗筛与二维多边形 `intersects`）；
    - [`no_ego_at_fault_collisions.py`](https://github.com/motional/nuplan-devkit/blob/e9241677997dd86bfc0bcd44817ab04fe631405b/nuplan/planning/metrics/evaluation_metrics/common/no_ego_at_fault_collisions.py)（首次对象去重、五级优先级分类、`at_fault` 车道筛选与阈值评分）；
    - [`collision_utils.py`](https://github.com/motional/nuplan-devkit/blob/e9241677997dd86bfc0bcd44817ab04fe631405b/nuplan/planning/metrics/utils/collision_utils.py)（`ego_delta_v_collision` 公式与 `meters_per_second` 单位定义）。
- **关联章节**：[十二章导论 · 第十章](../book/index.md#chapter-10) · [003 回放与闭环](003-evaluation-loops.md) · [072 TTC 与 RSS 安全距离](072-ttc.md) · [077 nuPlan 与 NAVSIM](077-nuplan.md) · [返回百篇总目录](../catalog.md)。
