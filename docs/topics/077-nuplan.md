# 自动驾驶 077：nuPlan 与 NAVSIM 规划基准——闭环推进源码、Log-Replay 追尾假阳性与 CLS/PDM 计分公式

当一篇规划论文汇报“nuPlan 闭环分数提升 3 分”或“NAVSIM PDMS 达到 90.8”时，如果不追到状态更新循环与计分聚合公式，极易产生三类误读：

1. **把结构化框规划当成相机端到端验证**：nuPlan 标准规划赛道的观测接口默认交付结构化三维目标框与矢量高精地图，不测相机逆光漏检；
2. **忽视非反应式回放（Log-Replay）的“追尾假阳性”**：自车在黄灯或汇入路口选择稳妥减速，按原日志匀速狂奔的后车根本不会踩刹车，直接从后面穿进自车包围盒造成虚假碰撞；
3. **把相乘硬门槛与加权平均分混为一谈**：nuPlan 的闭环综合分（CLS）与 NAVSIM 的预测驾驶模型分（PDMS）均采用**“硬违规乘积项 $\times$ 软目标加权平均项”**结构，且逐场景相乘后再取全集平均，绝不能拿表格里跨场景平均后的子项去反推总分。

本篇锚定 `nuplan-devkit` 固定提交源码（`e924167`）与 **NAVSIM** 原论文（Dauner et al., NeurIPS 2024, `arXiv:2406.15349`），把工业界使用最广的这两套数据驱动规划基准一次性拆透。

---

## 1. `nuPlan` 闭环仿真推进循环与三种评测模式对比

### 规划器接口与单步五阶段状态推进（`abstract_planner.py` & `simulation.py`）

在 `AbstractPlanner` 接口中，规划器在场景初始化时接收高精地图接口 `map_api`、沿途道路块路由 `route_roadblock_ids` 与远端任务目标 `mission_goal`（源码注释明确提示：单个 $15\text{ s}$ 截取场景通常不足以抵达远端 `mission_goal`）；随后在每个离散控制步（通常 $10\text{ Hz}$，$\Delta t = 0.1\text{ s}$）接收滚动历史缓冲区 `history`（自车状态与周围结构化跟踪框 `DetectionsTracks`）及当前交通灯状态 `traffic_light_data`，输出一条未来参考轨迹 `AbstractTrajectory`。

追踪 `Simulation` 类的单步推进顺序，闭环反馈的物理落点非常清晰：

1. **规划推理与局部计时**：调用 `compute_planner_trajectory` 生成未来轨迹（外层包装器仅统计该函数调用的 CPU/GPU 耗时，**不含真实传感器采集、感知检测与底盘制动建压延迟**）；
2. **写入评测历史**：将当前步自车状态、周围目标观测、规划轨迹与灯态写入评测缓冲区；
3. **推进仿真时钟**：时间控制器步进到下一离散时刻 $t + \Delta t$；
4. **自车控制器跟踪执行与背景交通推进**：在闭环模式下，`two_stage_controller`（如 LQR 跟踪器 + 运动学单车模型）尝试跟踪规划轨迹并算出实际到达的下一步自车位姿；与此同时，观测模块基于本步推进前的历史状态缓冲区更新周围交通参与者位置；
5. **状态回灌**：将**控制器实际执行后的自车新状态**（而非日志真值位置）压入 `history` 喂给下一帧规划器。

**跟踪偏差反馈算例**：若规划器要求 $1.0\text{ s}$ 后向左横移 $0.50\text{ m}$，但受转向角速度与车速约束，控制器实际只横移了 $0.30\text{ m}$。在**开环模式（`log_play_back_controller`）**下，下一帧系统直接抹掉这 $0.20\text{ m}$ 欠调误差，把自车瞬移回原人类司机的日志坐标；而在**闭环模式**下，规划器下一帧拿到的起点就是实打实的 $0.30\text{ m}$，必须自己承担并继续修正剩余 $0.20\text{ m}$ 误差。

### 三套标准实验配置的核心差异（`experiments/simulation/*.yaml`）

| 实验配置名称 | 自车状态推进器 | 背景车辆推进方式 | 行人 / 锥桶 / 路障推进方式 | 核心测量边界 |
|---|---|---|---|---|
| **`open_loop_boxes`** | 日志回放控制器 | 原日志轨迹回放 | 原日志轨迹回放 | 仅测单帧模仿拟合，无自车误差累积、无交互反馈 |
| **`closed_loop_nonreactive_agents`** | 两阶段跟踪控制器 | **原日志轨迹回放**（`tracks_observation.py`） | 原日志轨迹回放 | 有自车动力学闭环，但**背景车对新自车视而不见** |
| **`closed_loop_reactive_agents`** | 两阶段跟踪控制器 | **智能驾驶员模型（IDM）**（`idm_agents.py`，作用半径 $100\text{ m}$） | **依然按原日志非反应式回放**（`idm_agents_observation.yaml`） | 背景车沿参考车道做一维跟车加减速响应，但不会主动变道绕行，且**行人绝不会避让自车** |

---

## 2. Log-Replay 追尾假阳性 vs 响应式 IDM 偏置：不跳步运动学推演

为什么同样一个自车闭环规划器，在“非响应式闭环（Log-Replay）”与“响应式闭环（IDM）”下会暴露出截然相反的失真？

### 非响应式回放（Log-Replay）的“追尾假阳性”手算还原

设某路口信号灯刚由绿变黄（或前方车道汇流）：
- **原人类采集日志**：人类老司机以 $v_0 = 12.0\text{ m/s}$ 未减速冲过黄灯；紧随其后净距 $d_0 = 15.0\text{ m}$ 的后车见前车没停，也保持 $v_{\text{follow}} = 12.0\text{ m/s}$ 匀速跟进。
- **受测规划器闭环运行**：受测策略在 $t = 0$ 选择了完全合法且更稳妥的保守决策——以舒适减速度 $a_{\text{ego}} = -3.0\text{ m/s}^2$ 平稳刹停（停稳需 $4.0\text{ s}$、滑行 $24.0\text{ m}$）。
- **非响应式回放碰撞发生时刻**：由于 `TracksObservation` 只是把日志里的后车框逐帧原样搬出来，后车面对正在减速的自车**一丁点刹车都不会踩**，继续以 $12.0\text{ m/s}$ 往前冲！两车净间距演化为：

    $$
    d(t) = d_0 + \left(v_0 t + \frac{1}{2}a_{\text{ego}} t^2\right) - v_{\text{follow}} t = 15.0 - 1.5 t^2
    $$

    令 $d(t) = 0$，解得 **$t = \sqrt{10} \approx \mathbf{3.16\text{ s}}$ 时后车直接撞穿自车车尾**！
- **更隐蔽的归责陷阱**：虽然 [071 碰撞指标](071-collision-metrics.md) 说明 `active_rear`（纯后追尾）与 `stopped_ego`（$v_{\text{ego}} \le 0.05\text{ m/s}$）在直道上常被豁免为非责任碰撞，但注意在 $t = 3.16\text{ s}$ 撞击瞬间，自车尚未停稳（残余车速 $v_{\text{ego}} = 12.0 - 3.0 \times 3.16 = \mathbf{2.52\text{ m/s}} \gg 0.05\text{ m/s}$）；若此刻自车恰好处于匝道汇入或路口转弯斜交姿态，撞击点落在侧后翼子板并触发多车道连通条件，就会被直接误判为**自车有责侧面碰撞（at-fault lateral collision）**，场景总分瞬间清零！

### 响应式 IDM 与 NAVSIM 的折中取舍

- **响应式 `IDM` 的另一端偏差**：在 `idm_agents.py` 中，背景车沿关联车道中心线按一维 IDM 跟车方程根据前车间距调整纵向加速度。这消除了上述无脑追尾假阳性，但也引入了人工规则偏置——IDM 背景车遵守固定期望时距参数，缺乏人类司机的抢行博弈、横向借道绕障与犹豫，且配置文件 `idm_agents_observation.yaml` 明确将 `PEDESTRIAN`、`TRAFFIC_CONE`、`BARRIER` 列入纯日志回放类别（因此响应式满分绝不代表验证了“行人对车辆逼近的真实交互”）。
- **NAVSIM（NeurIPS 2024）的短时非反应式传感器折中**：为了直接评测**吃真实相机/激光雷达图像的端到端策略**、同时避开三维神经渲染视角外推伪影，NAVSIM 只在每个挑战场景的**第 $0$ 帧喂一次真实传感器观测**，让模型一次性提交未来 $h = 4.0\text{ s}$ 的规划轨迹，随后不再给视觉反馈，直接用 LQR 控制器 + 运动学单车模型在 $10\text{ Hz}$ BEV 抽象空间推演这 $4\text{ s}$ 的安全与进度得分（原文 §4.1 对 $37$ 个规则规划器与 $114$ 个学习规划器的相关性实验表明，这套 $4\text{ s}$ 短时非反应式仿真分与完整 nuPlan 闭环分数的相关性远高于开环 ADE）。

---

## 3. `nuPlan` 闭环分数（CLS）与 `NAVSIM` PDMS 公式拆解与手算核验

两套基准都拒绝“拿进度分抵消撞车扣分”的纯加法公式，统一采用**硬门槛乘积惩罚 $\times$ 软指标加权均值**的两级聚合结构。

### (1) `nuPlan` 非响应式闭环单场景评分公式（`weighted_average_metric_aggregator.py`）

对照配置文件 `closed_loop_nonreactive_agents_weighted_average.yaml`，单场景综合分 $S_{\text{nuPlan}} \in [0, 1]$ 计算式为：

$$
S_{\text{nuPlan}} = \left(\prod_{m \in \mathcal{M}_{\text{mult}}} s_m\right) \times \frac{\sum_{w \in \mathcal{M}_{\text{weight}}} \alpha_w s_w}{\sum_{w \in \mathcal{M}_{\text{weight}}} \alpha_w}
$$

- **四个相乘惩罚项 $\mathcal{M}_{\text{mult}}$**：① 无责任碰撞 `no_ego_at_fault_collisions` $s_{\text{col}} \in \{0, 0.5, 1\}$；② 可行驶区域合规 `drivable_area_compliance` $s_{\text{dac}} \in \{0, 1\}$；③ 满足最低进度门槛 `making_progress` $s_{\text{mp}} \in \{0, 1\}$；④ 行驶方向合规（不逆行）`driving_direction_compliance` $s_{\text{dir}} \in \{0, 0.5, 1\}$。**任一硬门槛得 $0$，整个场景直接归 $0$**。
- **主加权平均项 $\mathcal{M}_{\text{weight}}$ 及固定权重**：沿专家路线进度 `ego_progress`（权重 **$\alpha_1 = 5$**）、TTC 界内安全 `ttc_within_bound`（权重 **$\alpha_2 = 5$**）、限速遵守 `speed_limit_compliance`（权重 **$\alpha_3 = 4$**）、乘坐舒适性 `ego_is_comfortable`（权重 **$\alpha_4 = 2$**），权重总和为 $5 + 5 + 4 + 2 = 16$（源码中若某项指标返回 `None` 则自动跳过该列重新归一化分母）。

**手算算例**：设某汇入场景自车仅推进了专家一半进度（$s_{\text{prog}} = 0.5$，仍跨过了最低进度门槛故 $s_{\text{mp}} = 1$），TTC、限速、舒适三项全过（均为 $1.0$）：
- 加权部分 $= \frac{5 \times 0.5 + 5 \times 1.0 + 4 \times 1.0 + 2 \times 1.0}{16} = \frac{13.5}{16} = \mathbf{0.84375}$；
- 若全程无碰撞无越界（四个乘数全为 $1$），单场景得分为 **$0.84375$**；
- 若中途轻微压入逆向缓冲区触发方向半罚（$s_{\text{dir}} = 0.5$），场景分立刻腰斩至 $0.5 \times 0.84375 = \mathbf{0.421875}$；若撞上主路正常行驶车辆（$s_{\text{col}} = 0$），场景分直接变 **$0.0$**。

### (2) `NAVSIM` 预测驾驶模型分（PDMS）公式（`arXiv:2406.15349`, §3 Eq. 1）

NAVSIM 精简提纯了上述结构，成为当前端到端大模型与驾驶 VLA（如 DiffusionDrive、ReCogDrive、DriveZero）最主流的统一评分尺（表内常乘 $100$ 按百分制展示）：

$$
\text{PDMS} = \underbrace{\big(\text{NC} \times \text{DAC}\big)}_{\text{硬安全乘积惩罚}} \times \underbrace{\frac{5 \cdot \text{EP} + 5 \cdot \text{TTC} + 2 \cdot \text{C}}{12}}_{\text{进度 / 时距 / 舒适加权平均}}
$$

- **乘积项**：`NC`（无责任碰撞：撞车辆/行人/骑行者得 $0$，撞静态障碍物软罚得 $0.5$，无碰撞得 $1$）、`DAC`（可行驶区域合规 $\in \{0, 1\}$）；
- **加权项（分母 $5 + 5 + 2 = 12$）**：`EP`（相对 `PDM-Closed` 安全上界的自车进度比 $\in [0, 1]$，权重 $5$）、`TTC`（$4\text{ s}$ 恒速外推全程高于阈值 $\in \{0, 1\}$，权重 $5$）、`C`（加速度与 Jerk 舒适度合规 $\in \{0, 1\}$，权重 $2$）。
- **核查论文表格的铁律**：与 [073 通行效率](073-progress-efficiency.md) 证明的协方差定律一致，$\text{PDMS}$ 是**先在每个场景内算完乘积与加权、最后再对几千个测试场景取算术平均**。因此论文总表里展示的全集平均列 $\overline{\text{NC}}, \overline{\text{DAC}}, \overline{\text{EP}}, \overline{\text{TTC}}, \overline{\text{C}}$ 代回上式通常**不等于**最后一列 $\overline{\text{PDMS}}$，阅读消融表时必须看清某个方法涨分到底是靠少撞了几次车（抬高 `NC/DAC` 零分场景），还是仅仅在安全直路上开得更猛（拉高了权重占 $5/12$ 的 `EP`）。

---

## 参考文献与核验锚点

- **`nuplan-devkit` 固定提交源码与配置**（commit `e9241677997dd86bfc0bcd44817ab04fe631405b`）：
    - [`abstract_planner.py`](https://github.com/motional/nuplan-devkit/blob/e9241677997dd86bfc0bcd44817ab04fe631405b/nuplan/planning/simulation/planner/abstract_planner.py) 与 [`simulation.py`](https://github.com/motional/nuplan-devkit/blob/e9241677997dd86bfc0bcd44817ab04fe631405b/nuplan/planning/simulation/simulation.py)（规划输入契约、局部计时范围与五步状态推进循环）；
    - [`tracks_observation.py`](https://github.com/motional/nuplan-devkit/blob/e9241677997dd86bfc0bcd44817ab04fe631405b/nuplan/planning/simulation/observation/tracks_observation.py) 与 [`idm_agents_observation.yaml`](https://github.com/motional/nuplan-devkit/blob/e9241677997dd86bfc0bcd44817ab04fe631405b/nuplan/planning/script/config/simulation/observation/idm_agents_observation.yaml)（日志回放 vs IDM 响应参数及行人/路障回放列表）；
    - [`closed_loop_nonreactive_agents_weighted_average.yaml`](https://github.com/motional/nuplan-devkit/blob/e9241677997dd86bfc0bcd44817ab04fe631405b/nuplan/planning/script/config/simulation/metric_aggregator/closed_loop_nonreactive_agents_weighted_average.yaml) 与 [`weighted_average_metric_aggregator.py`](https://github.com/motional/nuplan-devkit/blob/e9241677997dd86bfc0bcd44817ab04fe631405b/nuplan/planning/metrics/aggregator/weighted_average_metric_aggregator.py)（权重 `5/5/4/2` 与四项乘数聚合源码）。
- **NAVSIM 与 PDM 评分定义**：Daniel Dauner et al., *NAVSIM: Data-Driven Non-Reactive Autonomous Vehicle Simulation and Benchmarking*, NeurIPS 2024, [arXiv:2406.15349](https://arxiv.org/abs/2406.15349)（§3 Eq. 1 PDMS 聚合公式与 4s LQR 非反应式仿真协议）；Daniel Dauner et al., *Parting with Misconceptions about Learning-Based Vehicle Motion Planning (PDM)*, CoRL 2023, [arXiv:2306.07962](https://arxiv.org/abs/2306.07962)。
- **关联章节**：[十二章导论 · 第十章](../book/index.md#chapter-10) · [071 碰撞指标](071-collision-metrics.md) · [072 TTC 与 RSS](072-ttc.md) · [073 通行效率](073-progress-efficiency.md) · [074 舒适性评分](074-comfort-metrics.md) · [078 Bench2Drive](078-bench2drive.md) · [返回百篇总目录](../catalog.md)。
