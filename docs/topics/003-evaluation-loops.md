# 003 回放与闭环：四种评测协议分别证明了什么？

某端到端驾驶模型在离线数据集上测得未来 $3\text{ s}$ 轨迹的平均位移误差（L2 / ADE）从 $0.55\text{ m}$ 降到了 $0.37\text{ m}$，放到 CARLA 闭环路线测试中，路线完成率却从 $73.0\%$ 暴跌到 $64.4\%$（FIVE-VLA Table 5 实测现象）。为什么“每一步预测离人类示范更近”的模型，真正自己握方向盘开车时反而更容易冲出车道或撞车？

根源在于**模型输出的动作是否改变了它下一帧看到的输入分布，以及周围交通参与者是否对自车的新动作产生反馈**。自动驾驶文献中统称的“评测”，按状态反馈回路其实严格分为四个不同层级。

---

## 一、四类评测协议的状态转移方程

记离散控制周期为 $t = 0, 1, \dots, T$，专家日志记录的自车状态序列为 $\{s_t^{\text{gt}}\}$、旁车状态序列为 $\{s_t^{\text{other, gt}}\}$、原始传感器观测为 $\{o_t^{\text{gt}}\}$。被测规划策略记为 $\pi_\theta$，自车底层跟踪控制器与车辆动力学记为 $f_{\text{ego}}$：

| 评测层级 | 自车下一时刻状态 $s_{t+1}^{\text{ego}}$ 来源 | 旁车下一时刻状态 $s_{t+1}^{\text{other}}$ 来源 | 规划器是否每步重看新观测 | 代表基准与配置锚点 |
|---|---|---|---|---|
| **1. 开环回放**<br/>(Open-loop) | 强制重置回日志真值 $s_{t+1}^{\text{gt}}$ | 日志真值回放 $s_{t+1}^{\text{other, gt}}$ | 每帧读原录像 $o_{t+1}^{\text{gt}}$，自身误差永不进入下一帧 | nuScenes 开环 L2；nuPlan `open_loop_boxes` |
| **2. 单次规划伪闭环**<br/>(Pseudo Closed-loop) | 起始帧 $t=0$ 规划一次 $4\text{ s}$ 轨迹 $\hat{\tau}_{1:H}$，LQR 控制器跟踪更新 $f_{\text{ego}}$ | 日志真值回放 $s_{t+1}^{\text{other, gt}}$ | **否**：$4\text{ s}$ 内规划器不再重看新画面，仅底层控制器闭环 | NAVSIM v1 (`PDMS`) [4] |
| **3. 非响应式闭环**<br/>(Non-reactive CLS) | 规划器每步重算轨迹，控制器执行一步 $f_{\text{ego}}(s_t^{\text{ego}}, \pi_\theta(o_t))$ | 日志真值回放 $s_{t+1}^{\text{other, gt}}$ | **是**：自车必须连续面对自身历史偏差累积后的新状态 | nuPlan `closed_loop_nonreactive_agents` [1] |
| **4. 响应式闭环**<br/>(Reactive CLS) | 规划器每步重算轨迹，控制器执行一步 $f_{\text{ego}}(s_t^{\text{ego}}, \pi_\theta(o_t))$ | 交互模型更新 $f_{\text{traffic}}(s_t^{\text{other}}, s_t^{\text{ego}})$（部分类别仍回放） | **是**：自车与受控旁车形成双向状态耦合 | nuPlan `closed_loop_reactive_agents` [1, 3]；Bench2Drive (CARLA) |

```mermaid
flowchart TB
  subgraph OL["开环回放 (Open-loop)"]
    O1["专家录像帧 o_t^gt"] --> P1["策略 π_θ 输出预测轨迹 τ_hat"]
    P1 --> M1["对比专家未来轨迹算 ADE / FDE"]
    O1 -. "下一帧仍取原录像 o_{t+1}^gt (切断自车后果)" .-> O2["专家录像帧 o_{t+1}^gt"]
  end
  subgraph CL["真闭环 (Closed-loop: Non-reactive / Reactive)"]
    S1["当前仿真状态 (s_t^ego, s_t^other)"] --> R1["生成当前视角观测 o_t"]
    R1 --> P2["策略 π_θ 规划轨迹 τ_t"]
    P2 --> C2["控制器 + 动力学推进 s_{t+1}^ego"]
    C2 --> T2["环境推进 s_{t+1}^other<br/>(日志回放 或 IDM/学习式响应)"]
    T2 --> S1
  end
```

---

## 二、开环高分、闭环崩盘的定量机制算例

考虑直道车道保持任务：车道中心横向坐标 $y = 0$，车道半宽边界为 $|y| = 1.5\text{ m}$，控制步长 $\Delta t = 0.5\text{ s}$。假设简化的横向位置演化为 $y_{t+1} = y_t + \Delta y_t$，专家日志全程居中（$y_t^{\text{gt}} \equiv 0,\; \Delta y_t^{\text{gt}} \equiv 0$）。

现有两个策略在离线训练集（几乎全是专家居中样本 $y \approx 0$）上训练后，存在微小单步偏差：

- **策略甲（惯性外推捷径策略）**：直接把上一帧横向位移照抄并带 $+0.15\text{ m}$ 系统微偏，完全忽略车道线视觉纠偏，输出 $\Delta y_t = +0.15\text{ m}$（无论当前 $y_t$ 偏到哪里都不往回拉）。
- **策略乙（带状态反馈纠偏策略）**：在居中处有略大的单步随机抖动（第一步偏 $+0.25\text{ m}$），但一旦视觉看到车身偏离中心 $y_t$，输出纠偏量 $\Delta y_t = -0.6 y_t + 0.05\text{ m}$。

对比两者在 **1 帧开环（外推 1 步）** 与 **连续 10 步（$5.0\text{ s}$）闭环** 下的横向轨迹 $y_t$：

| 步数 $t$（时刻） | 开环回放输入 $y_t^{\text{in}}$ | 策略甲开环单步误差 | 策略乙开环单步误差 | 策略甲**闭环**真实位置 $y_t$ | 策略乙**闭环**真实位置 $y_t$ |
|---:|---:|---:|---:|---:|---:|
| $t=0\;(0.0\text{ s})$ | $0.00\text{ m}$ | — | — | $0.00\text{ m}$ | $0.00\text{ m}$ |
| $t=1\;(0.5\text{ s})$ | $0.00\text{ m}$ | $0.15\text{ m}$ | $0.25\text{ m}$ | $0.15\text{ m}$ | $0.25\text{ m}$ |
| $t=2\;(1.0\text{ s})$ | $0.00\text{ m}$ | $0.15\text{ m}$ | $0.25\text{ m}$ | $0.30\text{ m}$ | $0.15\text{ m}$ |
| $t=4\;(2.0\text{ s})$ | $0.00\text{ m}$ | $0.15\text{ m}$ | $0.25\text{ m}$ | $0.60\text{ m}$ | $0.09\text{ m}$ |
| $t=10\;(5.0\text{ s})$ | $0.00\text{ m}$ | **$0.15\text{ m}$（胜）** | **$0.25\text{ m}$（负）** | **$1.50\text{ m}$（越界撞线！）** | **$0.083\text{ m}$（稳定收敛）** |

算例把开闭环倒挂的数学本质摊得一清二楚：

1. **开环只测专家分布 $d_{\pi^*}$ 上的拟合误差，测不到偏离后的恢复导数 $\frac{\partial \pi_\theta}{\partial y}$**：开环每一步都把策略甲拉回 $y_t^{\text{in}} = 0$ 重考，策略甲靠历史速度/位置惯性外推拿到 $0.15\text{ m}$ 的漂亮分数；闭环中误差不断累加 $y_T = T \cdot \epsilon$（若航向角 $\psi$ 偏置，横向位移更会按 $\frac{1}{2} v \Delta\psi \cdot t^2 \sim \mathcal{O}(T^2 \epsilon)$ 二次方发散），$5\text{ s}$ 即冲出车道。
2. **伪闭环（NAVSIM v1）与真闭环的分界线**：NAVSIM v1 在 $t=0$ 让模型吐出一条 $4\text{ s}$ 轨迹并用 LQR 控制器走完去算碰撞和可行驶区域合规（PDMS）[4]。它比纯 L2 误差多检验了“这条轨迹在几何与运动学上撞不撞障碍”，但由于 $4\text{ s}$ 内规划网络没有重新接收偏离后的新相机画面，它**依然没有检验规划网络自身的视觉纠偏恢复能力**。

---

## 三、非响应式回放与指标口径的隐藏陷阱

即便上了真闭环，阅读论文表格时还必须核对源码级的两处边界：

1. **非响应式闭环（Log-replay）并非“总是更严苛”或“总是更宽松”**：
   - **假阳性追尾（过严）**：若自车因前方风险合理提前减速，而日志中的后车按原录像车速盲目往前冲，后车会从后面撞穿自车（俗称幽灵追尾）。因此 nuPlan 的 `no_ego_at_fault_collisions.py` 专门通过几何方位与运动状态过滤掉“自车正常行驶被后车追尾”的非自车责任碰撞（`at-fault` 归类）[3]。
   - **幽灵礼让间隙（过宽）**：若原日志中人类自车准备变道，迫使旁车 B 在日志里踩了刹车；换成一套根本没打算变道的新策略，非响应式回放里的 B 依然会在原地莫名其妙踩刹车，凭空送给自车一个现实中不存在的大空隙。
2. **“响应式闭环”并非全员响应**：核查 `nuplan-devkit`（commit `e924167`）的 `idm_agents_observation.yaml` 可见，`open_loop_detections_types` 明确将**行人（`PEDESTRIAN`）、交通锥、栅栏与通用静态物全部保留为开环原日志回放** [3]，只有机动车辆由 IDM 驱动。因此“通过了 nuPlan 响应式闭环”绝不能外推为“验证了行人对自车动作的避让交互”。

---

## 四、评测结果核查五步清单

拿到任何一张“闭环 SOTA”实验表，按以下五项逐一对齐后才能下结论：

1. **输入模态**：喂给策略的是多路原始相机图像（传感器闭环，需经三维渲染或 CARLA 合成，存在渲染伪影边界），还是完美无噪的 3D 真值框与高精地图（规划单模块闭环，如标准 nuPlan）？
2. **反馈层级**：规划模型每步重算（真闭环），还是仅起始帧算一次由控制器跟踪（NAVSIM v1 伪闭环）？
3. **背景交通协议**：日志回放、IDM 一维跟车规则，还是学习式多车响应（如 SMART [2]）？行人与非机动车是否响应？
4. **指标聚合结构**：碰撞指标是统计全部接触，还是仅扣 `at-fault` 子集？总分是加权平均还是含零容忍乘数？
5. **场景分母**：崩溃、超时或偏离原轨迹超过阈值（如神经渲染仿真中偏离 $>4\text{ m}$）的片段是被判为失败计入分母，还是被静默剔除？

---

## 参考来源

- **[1]** Motional, `nuplan-devkit` (`e924167`), `nuplan/planning/script/experiments/simulation/{closed_loop_nonreactive_agents,closed_loop_reactive_agents}.yaml`：非响应式与响应式闭环仿真配置。
- **[2]** *When Planners Meet Reality*, arXiv:2510.14677v1, §III-B/C & Table I：背景交通模型切换对闭环规划评测分数与排名的影响。
- **[3]** Motional, `nuplan-devkit` (`e924167`), `idm_agents_observation.yaml` & `no_ego_at_fault_collisions.py`：回放对象类别白名单与有责碰撞分类实现。
- **[4]** Dauner et al., *NAVSIM: Data-Driven Non-Reactive Autonomous Vehicle Simulation and Benchmarking*, NeurIPS 2024 (arXiv:2406.15349), §3：起始帧 $4\text{ s}$ 轨迹查询、LQR 跟踪与 PDMS 伪闭环计分定义。

关联阅读：[主书第 10 章](../book/index.md#chapter-10) · [062 分布偏移](062-policy-distribution-shift.md) · [077 nuPlan 源码拆解](077-nuplan.md) · [FIVE-VLA 精读](../papers/five-vla.md) · [返回专题总目录](../catalog.md)
