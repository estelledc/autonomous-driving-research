# 自动驾驶 078：Bench2Drive——传感器闭环、长路线指数惩罚坍缩与多能力原子化评测

`nuPlan` 解决了规划器的闭环反馈，但不测原始环视相机图像；`CARLA Leaderboard v2` 虽然从多相机和激光雷达开始跑传感器到控制全闭环，却把几十个极端高难交互场景全塞进单条 **$7\text{–}10\text{ km}$ 的超长路线**里，再乘以指数衰减的违规惩罚——结果全球参赛队伍的综合驾驶分统统被压在 **$10$ 分以下（满分 $100$）**，方差极大，且各队自己造私有训练数据导致算法优劣根本没法公平对比。

**Bench2Drive（Jia et al., NeurIPS 2024）**用两刀切开了这个死结：第一，开源一套由强化学习特权专家 `Think2Drive` 统一采集的 **$200$ 万帧全标注标准训练集**（锁死训练数据变量）；第二，把超长混合路线拆成 **$220$ 条每条仅约 $150\text{ m}$ 的单技能短路线**，覆盖 $44$ 类交互场景与五大驾驶能力。本篇结合原论文实测表与评测仓库固定提交源码（`7ec25d1`），拆解这套端到端闭环基准的真实计分规则与代码边界。

---

## 1. 为什么 $10\text{ km}$ 长路线会让指数惩罚指标失去区分度？

在 CARLA 与 Bench2Drive（`statistics_manager.py`）中，单条路线 $i$ 的**驾驶综合分（Driving Score, $\text{DS}_i$）**定义为路线完成百分比 $R_i \in [0, 100]$ 乘以累计违规衰减因子 $P_i \in (0, 1]$：

$$
\text{DS}_i = R_i \times P_i, \qquad P_i = \prod_{c} p_c^{\,n_{i,c}}
$$

其中 $n_{i,c}$ 是该路线上第 $c$ 类违规的发生次数，源码设定的单次乘性衰减系数包括：**碰撞行人 $p_{\text{ped}} = 0.5$**、**碰撞车辆 $p_{\text{veh}} = 0.6$**、**闯红灯 $p_{\text{red}} = 0.7$**、**未在停车标志前停稳 $p_{\text{stop}} = 0.8$**。

### 长路线指数坍缩 vs 短路线原子化手算对比

- **在 $10\text{ km}$ 超长路线（含 $30+$ 个高难关口）上**：哪怕一套模型已经能完美通过 $85\%$ 的关口并跑完 $R = 100\%$ 全程，只要在长达半小时的行程里累计擦碰了 $4$ 次旁车（$0.6^4$）、漏看了 $3$ 个逆光小红灯（$0.7^3$），惩罚乘数就会按指数律坍缩至：

    $$
    P = 0.6^4 \times 0.7^3 = 0.1296 \times 0.343 \approx \mathbf{0.0445} \implies \text{DS} = \mathbf{4.45\text{ 分}}
    $$

    而另一个开局走了 $8\%$ 就卡死在第一个路口的摆烂模型，由于零违规（$P = 1.0$），竟拿到了 **$\text{DS} = 8.00\text{ 分}$**（反而比跑完 $10\text{ km}$ 的模型高出近一倍）！
- **在 Bench2Drive 的 $\sim 150\text{ m}$ 原子化短路线（每条路线只考 1 个特定交互场景）上**：每条路线只隔离检验一种技能（如施工借道 `ConstructionObstacle`、无保护左转汇入车流 `LeftTurnEnterFlow`、鬼探头紧急制动）。在单条短路线内，完成 $100\%$ 但撞 1 次车加闯 1 次红灯得 $100 \times 0.6 \times 0.7 = 42\text{ 分}$，无违规完美通过得 $100\text{ 分}$，中途卡死只走 $60\%$ 得 $60\text{ 分}$，同时配合严格的**无违规全程成功率（Success Rate, SR）**，彻底消除了长程指数连乘带来的分数归零与方差噪声。

---

## 2. 传感器到控制闭环接口与 `Bench2Drive` 源码计分细节

沿固定提交（`7ec25d1`）核查评测器执行链，从相机曝光到打出“五大能力分”共经过四个关键代码环节：

### (1) 帧同步传感器读取与物理步进顺序（`autonomous_agent.py` & `scenario_manager.py`）

- 受测策略继承基类声明所需传感器模态与外参（对齐 nuScenes 规格：6 路 $900 \times 1600$ 环视相机、1 颗 64 线激光雷达、5 颗毫米波雷达、IMU/GNSS）；
- 每帧由 `SensorInterface.get_data(frame)` 校验传感器数据包帧号（丢弃过期帧，超时抛异常），随后调用策略 `run_step(input_data, timestamp)` 返回底层控制指令 `carla.VehicleControl(steer, throttle, brake)`（模型内部可直出控制量，也可先预测轨迹再跟 PID/MPC 控制器）；
- `ScenarioManager` 每轮先执行 `world.tick()` 推进物理世界，再喂新观测给模型并调用 `ego.apply_control()`，若单条短路线总步数超过 $4,000\text{ ticks}$ 则直接抛出 `TickRuntimeError` 强制终止。

### (2) `Completed` 状态字符串 $\ne$ 成功通过（`statistics_manager.py` vs `ability_benchmark.py`）

阅读日志 JSON 时绝不能直接统计状态标为 `"Completed"` 的路线条数充当成功率：
- 在 `StatisticsManager` 中，只要车辆几何抵达路线终点触发框，哪怕一路撞飞三辆车，只要存在违规就会记为 `"Completed"`（完全无违规则记为 `"Perfect"`，未到终点记为 `"Failed"`）；
- 真正的**全程成功（Success）**在 `ability_benchmark.py` 中二次核定：必须满足 **`status` 为 `Completed` 或 `Perfect`，且除最低车速提示（`min_speed_infractions`）外没有任何碰撞、闯红灯、越界等违规记录**。

### (3) 五大能力分组的三个非直觉统计规则（`ability_benchmark.py` & `v004_update.md`）

论文将场景归纳为五项核心能力：**汇入（Merging）**、**超车（Overtaking）**、**紧急制动（Emergency Brake）**、**让行（Give Way）**与**交通标志（Traffic Sign）**。读这五列数字时必须清楚源码里的三条规则：

1. **五组非互斥重叠 + 组间宏平均**：同一个场景类型可同时归属多个能力组（例如路口行人横穿场景同时计入紧急制动与交通标志组），因此五组路线分母之和大于 $220$；最终 `Mean` 列是对**五个能力组的成功率取等权算术平均**（宏平均），不等于 $220$ 条路线的全局微平均成功率 `SR`。
2. **`Traffic_Signs` 的局部路口通过豁免分支**：若某条路线后半段因撞车整体失败（`Failed`），但该路线属于 `Traffic_Signs` 组，脚本会沿地图路径找到首个受控路口构造局部进度阈值 $\frac{\text{路口索引} + 8}{\text{总路径点数}}$——只要车辆失败前已成功越过该路口且无闯红灯/未停牌违规，`Traffic_Signs` 能力依然记为**通过（$+1$）**！这解释了为什么所有基线模型（甚至瞎子 `AD-MLP`）在 `Traffic Sign` 列都能拿到比全局成功率高得多的分数。
3. **崩溃缺失路线跳过分母的风险与静态 XML 校验**：若某次评测因 CARLA 崩溃导致 JSON 缺少了 $2$ 条最难路线的结果记录（例如 $10$ 条路线里 $6$ 成、$2$ 败、$2$ 缺失），`ability_benchmark.py` 会将缺失路线记入 `crashed` 列表并**直接跳过分母累加**，算出 $6/8 = 75.0\%$ 的虚高分（而按论文协议崩溃路线应计 $0$ 分，真实成功率为 $6/10 = 60.0\%$）。因此仓库 `README` 强制要求提交文件必须包含完整 $220$ 条路线记录（此外静态检查公开 `bench2drive_0.0.4_val.xml` 可见 $220$ 个 `route` 节点实际对应 $42$ 个唯一 `scenario type` 且各类型条数在 $1\text{–}12$ 条间非均匀分布，横比模型时必须锁定同一 XML 版本与评测脚本版本）。
4. **平滑舒适度 `20` 帧分段尾截断（`efficiency_smoothness_benchmark.py`）**：平滑度指标按每 $20$ 个采样点切分独立片段检查运动学阈值并统计合规段占比，整条记录末尾不足 $20$ 个样本的尾段跳过不计，与 [074 nuPlan 全时域一票否决](074-comfort-metrics.md) 口径完全不同。

---

## 3. 原论文基准实测对读：开闭环倒挂与多能力短板真相

对照 Bench2Drive 原论文（NeurIPS 2024, [arXiv:2406.03877](https://arxiv.org/abs/2406.03877), 物理第 9 页 Table 3 & Table 4，统一在 base 1000-clip 子集训练并在 220 条闭环路线实测），四组数字直接揭示了当前端到端自动驾驶的真实水位：

| 方法（`*` 含特权专家特征蒸馏） | 开环 Avg. L2 (m) $\downarrow$ | 闭环 Driving Score $\uparrow$ | 闭环 Success Rate (%) $\uparrow$ | 闭环 Comfortness $\uparrow$ | 五能力均值 Mean (%) $\uparrow$（汇入 / 超车 / 急刹 / 交通标志） |
|---|---:|---:|---:|---:|---|
| **AD-MLP**（纯自车状态盲驾） | $3.64$ | $18.05$ | **$0.00$** | $22.63$ | $0.87$（$0.00$ / $0.00$ / $0.00$ / $4.35$） |
| **UniAD-Base** | **$0.73$** | $45.81$ | $16.36$ | $43.58$ | $15.55$（$14.10$ / $17.78$ / $21.67$ / $14.21$） |
| **VAD** | $0.91$ | $42.35$ | $15.00$ | $46.01$ | **$18.07$**（$8.11$ / $24.44$ / $18.64$ / $19.15$） |
| **TCP-traj*** | $1.70$ | $59.90$ | $30.00$ | $18.08$ | $34.22$（$8.89$ / $24.29$ / $51.67$ / $46.28$） |
| **DriveAdapter*** | $1.01$ | **$64.22$** | **$33.08$** | **$16.01$** | **$42.08$**（$28.82$ / $26.38$ / $48.76$ / $56.43$） |

从这张受控变量同台竞技表可以提炼出三条硬结论：

1. **开环 L2 再次与闭环能力倒挂**：`TCP-traj*` 与 `DriveAdapter*` 的开环 L2 误差（$1.70\text{ m}$ 与 $1.01\text{ m}$）远差于 `UniAD-Base`（$0.73\text{ m}$），但闭环成功率（$30.00\%$ 与 $33.08\%$）却是 `UniAD-Base`（$16.36\%$）的**两倍**；同样 `VAD` 开环 L2 劣于 `UniAD-Base`，超车能力（$24.44\%$ vs $17.78\%$）与五能力均值反而更高。只要开环损失已经收敛到合理区间（排除 `AD-MLP` $3.64\text{ m}$ 那种根本没拟合住弯道的模型），**继续刷低开环小数点后一位的 L2 对闭环过关毫无保证**。
2. **特权专家特征蒸馏增益巨大，但实车难拿真值教师**：带 `*` 的方法通过蒸馏特权 RL 教师（拥有上帝视角真值框的神经网络）的中间特征，大幅缓解了高维多相机输入过拟合；但在真实物理世界采集中并没有现成的“上帝视角神经网络中间层特征”可供蒸馏。
3. **强博弈交互与高平顺舒适度仍是全行业短板**：即便是表内综合分最高的 `DriveAdapter*`（以及后续引入 VLM + DiffGRPO 把成功率推到 $45.45\%$ 的 [ReCogDrive](../papers/recogdrive.md)），在**汇入（Merging $28.82\%$）**与**借道超车（Overtaking $26.38\%$）**这两类需要动态时机博弈的场景上依然有超七成失败，且为了激进避障把舒适度压低到了 $16\text{–}18$ 分区间。此外，CARLA 交通流由预设行为树 `ActorFlow`（如 `left_turn_enter_flow.py`）触发，仍不等同于真实人类驾驶员的复杂路权博弈。

---

## 参考文献与核验锚点

- **Bench2Drive 原论文**：Xiaosong Jia et al., *Bench2Drive: Towards Multi-Ability Benchmarking of Closed-Loop End-To-End Autonomous Driving*, NeurIPS 2024 Datasets and Benchmarks Track, [arXiv:2406.03877](https://arxiv.org/abs/2406.03877)（§1–3 基准设计与传感器规格、Table 1 基准横比、Table 3–4 开闭环与五项能力受控对比）。
- **固定提交评测仓库源码**（Thinklab-SJTU/Bench2Drive commit `7ec25d1c9f7522d923ce5f3420986cef1cb2d956`）：
    - [`autonomous_agent.py`](https://github.com/Thinklab-SJTU/Bench2Drive/blob/7ec25d1c9f7522d923ce5f3420986cef1cb2d956/leaderboard/leaderboard/autoagents/autonomous_agent.py)、[`sensor_interface.py`](https://github.com/Thinklab-SJTU/Bench2Drive/blob/7ec25d1c9f7522d923ce5f3420986cef1cb2d956/leaderboard/leaderboard/envs/sensor_interface.py)、[`scenario_manager.py`](https://github.com/Thinklab-SJTU/Bench2Drive/blob/7ec25d1c9f7522d923ce5f3420986cef1cb2d956/leaderboard/leaderboard/scenarios/scenario_manager.py)（帧同步闭环与 4000-tick 上限）；
    - [`statistics_manager.py`](https://github.com/Thinklab-SJTU/Bench2Drive/blob/7ec25d1c9f7522d923ce5f3420986cef1cb2d956/leaderboard/leaderboard/utils/statistics_manager.py)（乘性惩罚系数 `0.5/0.6/0.7/0.8` 与完成状态）；
    - [`ability_benchmark.py`](https://github.com/Thinklab-SJTU/Bench2Drive/blob/7ec25d1c9f7522d923ce5f3420986cef1cb2d956/tools/ability_benchmark.py) 与 [`efficiency_smoothness_benchmark.py`](https://github.com/Thinklab-SJTU/Bench2Drive/blob/7ec25d1c9f7522d923ce5f3420986cef1cb2d956/tools/efficiency_smoothness_benchmark.py)（严格无违规成功定义、`Traffic_Signs` 局部路口豁免、缺失路线分母跳过与 20 帧分段平滑度）。
- **关联章节**：[十二章导论 · 第十章](../book/index.md#chapter-10) · [ReCogDrive 精读](../papers/recogdrive.md) · [075 场景覆盖](075-scenario-coverage.md) · [076 仿真保真](076-simulation-fidelity.md) · [077 nuPlan 与 NAVSIM](077-nuplan.md) · [返回百篇总目录](../catalog.md)。
