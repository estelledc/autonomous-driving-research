# 087 端到端全链路时延——曝光到制动的结果年龄、排队积压与时钟对齐

车端监控大盘上，相机驱动、BEV 感知、运动规划和 MPC 控制四个模块全都绿灯显示“稳定运行在 $20\text{ Hz}$（每 $50\text{ ms}$ 输出一帧）”。然而在 $90\text{ km/h}$（$25\text{ m/s}$）的高速实测中，面对前车急刹，车辆却足足盲开了 $7.0\text{ m}$ 才建立起有效减速度。

根源在于混淆了两个完全不同的物理量：**帧率吞吐量（Throughput / FPS，每秒吐出多少份结果）**与**结果年龄（Age of Information, AoI，轮端真正产生制动力那一刻距离该决策所依据光子打在感光元件上的总时间差）**。流水线可以把吞吐量维持在每秒 $20$ 次，同时让每一次到达执行器的指令都稳定建立在 $280\text{ ms}$ 之前的陈旧世界上。

---

## 一、从光子曝光到底盘建压：全链路七段时延拆解

追踪公交站行人探头那一刻的一束光，从进入相机镜头到轮胎产生纵向制动力，在统一硬件同步单调时钟（如 gPTP / IEEE 802.1AS 对齐时钟，见 [016](016-time-sync.md)）下至少跨越七个串行物理阶段：

```text
[t_exp_s ── t_0 ── t_exp_e] ──► t_1 (ISP/DMA) ──► t_2 (出队开算) ──► t_3 (感知/端到端输出)
      曝光窗口中点 t_0             传输入队          排队等待           ──► t_4 (规划轨迹就绪)
                                                                            ──► t_5 (控制周期采样) ──► t_6 (液压/线控建压生效)
```

全链路总结果年龄 $\Delta t_{\text{age}}$ 的精确组成为：

$$\Delta t_{\text{age}} = t_{\text{act}} - t_{\text{capture}} = \frac{\Delta t_{\text{exp}}}{2} + \Delta t_{\text{ISP/DMA}} + \Delta t_{\text{queue}} + \Delta t_{\text{infer}} + \Delta t_{\text{plan}} + \Delta t_{\text{phase}} + \Delta t_{\text{chassis}}$$

式中每一项都有明确的物理下界，绝非只看模型推理 $\Delta t_{\text{infer}}$：

| 阶段 | 符号 | 物理与计算过程 | 典型车端量级 | 常见漏算盲点 |
|---|---|---|---:|---|
| 1. 传感器曝光与卷帘读出 | $\frac{\Delta t_{\text{exp}}}{2} + \Delta t_{\text{ro}}$ | 曝光积分中点到末行像素读出（夜间长曝光更慢） | $5\sim 15\text{ ms}$ | 误把驱动打软件时间戳当真实曝光时刻 |
| 2. 解串、ISP 与内存 DMA | $\Delta t_{\text{ISP/DMA}}$ | GMSL 传输、去马赛克、写入主存缓冲区 | $8\sim 15\text{ ms}$ | 零算力消耗但实打实占用墙钟时间 |
| 3. 中间件与执行器排队 | $\Delta t_{\text{queue}}$ | 消息在订阅队列等待空闲线程或 GPU 流 | $0\sim 150+\text{ ms}$ | 负载突增或固定积压时成倍放大 |
| 4. 模型前向与后处理 | $\Delta t_{\text{infer}}$ | 预处理 + NPU/GPU 计算 + 框/轨迹解码 | $20\sim 60\text{ ms}$ | 离线论文唯一汇报的数字 |
| 5. 预测与运动规划求解 | $\Delta t_{\text{plan}}$ | 碰撞校验与带约束轨迹优化（端到端可合并 4–5） | $15\sim 40\text{ ms}$ | 密集交互路口迭代步数飙升导致长尾抖动 |
| 6. 异步控制周期相位差 | $\Delta t_{\text{phase}}$ | 规划刚算完若错过 $100\text{ Hz}$（$10\text{ ms}$）控制采样点，需等下一拍 | $0\sim 10\text{ ms}$ | 模块异步无锁衔接引入均匀分布相位抖动 |
| 7. 总线网关与底盘执行建压 | $\Delta t_{\text{chassis}}$ | CAN-FD/以太网下发 + 线控制动（EHB/EMB）推杆建压死区与一阶惯性上升 | $60\sim 120\text{ ms}$ | **纯软件日志完全看不见的机械/液压大头** |

### 算例：吞吐量 $20\text{ Hz}$ 满分，结果年龄却高达 $280\text{ ms}$

设一套四级异步流水线（采集/ISP $\to$ 感知 $\to$ 规划 $\to$ 控制），相机每 $T_s = 50\text{ ms}$（$20\text{ Hz}$）送出一帧：曝光中点到 ISP 落盘 $10\text{ ms}$，感知模块因保留了 $2$ 帧历史积压队列耗时 $2 \times 50 + 45 = 145\text{ ms}$，规划耗时 $35\text{ ms}$，控制周期相位等待 $10\text{ ms}$，线控制动液压建压至目标减速度耗时 $80\text{ ms}$。

- **监控大盘看到的输出吞吐率**：每隔 $50\text{ ms}$ 准时吐出一条新轨迹，稳定 **$20.0\text{ Hz}$**，无一掉帧；
- **轮端实际生效时的结果年龄**：

    $$\Delta t_{\text{age}} = 10 + 145 + 35 + 10 + 80 = 280\text{ ms} = 0.28\text{ s}$$

- **高速盲开距离代价**：在 $v = 25\text{ m/s}$（$90\text{ km/h}$）下，这 $280\text{ ms}$ 期间车辆毫无减速地向前冲出 $d_{\text{blind}} = 25 \times 0.28 = \mathbf{7.0\text{ m}}$！

即便规划器用自车里程计与目标恒速模型把 $280\text{ ms}$ 前的行人位置外推（Motion Compensation）到了当前时刻并打上最新时间戳，**运动外推也只能补偿已知的惯性运动，补不出这 $280\text{ ms}$ 内行人在视觉里刚刚发生的突然加速或折返**。因此系统消息头必须同时携带两个独立时间戳：`t_source_capture`（原始观测采样时刻，用于监控真实信息年龄）与 `t_state_valid`（外推状态对应的目标时刻，用于控制器对齐轨迹），严禁在转发时用当前系统时间覆盖 `t_source_capture`。

---

## 二、排队发散、常驻积压与“丢旧保新”的适用边界

### 1. 吞吐失配下的线性年龄发散与常驻积压算例

考察单工作线程顺序处理相机帧的 FIFO 队列（不丢帧，即 ROS 2 `KEEP_ALL` 语义 [1]）。设相机每 $T_a = 50\text{ ms}$ 到达一帧（第 $n$ 帧到达时刻 $t_{\text{arr}}(n) = 50n\text{ ms},\; n = 0, 1, 2, \dots$），而感知线程处理每帧需 $T_p = 60\text{ ms}$：

- 第 $n$ 帧开始处理时刻：$t_{\text{start}}(n) = 60n\text{ ms}$（排队等待 $\Delta t_{\text{queue}}(n) = 60n - 50n = 10n\text{ ms}$）；
- 第 $n$ 帧计算完成时刻：$t_{\text{done}}(n) = 60(n + 1)\text{ ms}$；
- 计算完成瞬间的观测年龄：

    $$\Delta t_{\text{age}}(n) = t_{\text{done}}(n) - t_{\text{arr}}(n) = 60(n + 1) - 50n = (60 + 10n)\text{ ms}$$

第 $0$ 帧完成时年龄 $60\text{ ms}$；到第 $10$ 帧（仅开机半秒钟！）单帧计算依然只要 $60\text{ ms}$，结果年龄却已恶化到 **$160\text{ ms}$**，并随时间无限发散直至撑爆内存队列。

更隐蔽的是**瞬态尖峰留下的常驻积压（Standing Backlog）**：假设平时处理耗时 $T_p = 50\text{ ms}$ 恰好等于采样周期 $T_a = 50\text{ ms}$，只因经过复杂路口时连续 $3$ 帧超时造成队列里积压了 $3$ 帧旧图像。此后即便每帧耗时恢复到 $50\text{ ms}$，只要队列不主动丢弃旧帧，消费者每 $50\text{ ms}$ 取走的永远是队列头那张 **$150\text{ ms}$ 前的旧图**——输入 $20\text{ Hz}$、输出 $20\text{ Hz}$、CPU/GPU 耗时正常，但整车永久背着 $150\text{ ms}$ 的幽灵延迟跑完全程！

### 2. `KEEP_LAST(1)` 不是万能药：哪些消息能丢、哪些绝不能丢？

把订阅队列改成深度为 $1$ 的“丢旧保新”（ROS 2 `SensorDataQoS` / `KEEP_LAST(1)` [1]）能消除上述常驻积压，但必须按消息的数学语义分类施策，并防范三处底层陷阱：

| 消息类别 | 代表信号 | 能否直接 `KEEP_LAST(1)` 丢旧帧？ | 工程处置规范 |
|---|---|---|---|
| **无状态瞬时观测** | 单帧相机图像、单圈激光点云 | **可以**（旧画面控制价值迅速衰减） | 必须在驱动、DMA 与推理入口全链路限制缓冲深度（仅改订阅端 `depth=1` 挡不住底层驱动环形缓冲继续囤积 $4$ 帧） |
| **增量积分测量** | $200\text{ Hz}$ IMU 角速度与比力、轮速脉冲计数 | **严禁随意丢弃** | 预积分（见 [032](032-inertial-measurement.md)）丢掉中间样本会直接算错姿态旋转与速度增量，须用批量打包高可靠队列 |
| **带历史缓存的时序网络** | 递归 BEV（如 BEVFormer 历史特征）与多目标跟踪器 | **允许跳帧，但必须按真实 $\Delta t$ 对齐** | 若跳过了 $1$ 帧，自车运动补偿矩阵必须按实际的 $100\text{ ms}$ 位移而非写死的 $50\text{ ms}$ 步长外推 |
| **离散状态机转换事件** | 故障告警、降级模式切换、驾驶员接管脉冲 | **严禁丢弃** | 必须用 `RELIABLE` + 状态持续广播（Latch / `TRANSIENT_LOCAL`），漏掉一次边沿触发即导致状态机失步 |

此外，若为提速启用多线程并行处理相邻帧，一旦较晚拍摄的 $B$ 帧（路况简单，耗时 $35\text{ ms}$）比更早拍摄的 $A$ 帧（耗时 $65\text{ ms}$）先算完回调，下游若无条件按“谁最后回调就覆盖当前状态”，就会出现**时间倒流（Out-of-Order Overwrite）**——收到结果时必须执行单调门禁校验：`if msg.t_capture <= latest_accepted_t_capture: drop()`。

---

## 三、中间件调度反转、跨时钟相减错觉与长尾分位数

1. **执行器优先级反转与中间件 QoS 边界**：ROS 2 的 `Deadline`（监测发布间隔是否超期）和 `Lifespan`（丢弃传输途中已超龄的消息）只能发现异常，本身不提供算力抢占能力 [1]。在默认单线程或传统等待集（Wait-set）执行器中，若一个耗时 $80\text{ ms}$ 的日志落盘回调与 $2\text{ ms}$ 的紧急控制回调绑在同一个执行器上，非实时任务会把高优控制回调硬生生堵在后面（优先级反转）[2]。车端关键控制与看门狗链路必须绑定独立实时线程（如 `SCHED_FIFO` 优先级隔离）与受控内存池（避免运行期动态 `malloc` 触发页错误抖动）。
2. **跨时钟域直接相减的假年龄**：ROS 2 时间设计严格区分受网络校时（NTP）影响会突跳甚至回退的系统墙钟 `SYSTEM_TIME`、单调递增不受校时干扰的 `STEADY_TIME` 以及仿真回放倍速时钟 `ROS_TIME` [3]。若相机单片机本地晶振比主控 SoC 快了 $\delta = +80\text{ ms}$（相机自报采样时间 $1.000\text{ s}$ 时，主控真实时钟其实是 $0.920\text{ s}$），主控在 $1.050\text{ s}$ 拿两个未对齐时间戳直接相减，会算出 $1.050 - 1.000 = 50\text{ ms}$ 的“健康延迟”，而真实物理年龄其实是 $1.050 - 0.920 = \mathbf{130\text{ ms}}$！在未完成硬件 PTP 同步或软件时钟偏移滤波前，跨设备时间戳直接相减毫无物理意义。
3. **全链路 `p99` 统计口径**：各子模块独立测得的 `p99` 耗时简单相加既不是全链路 `p99`（独立变量之和的 `p99` 小于各 `p99` 之和，但共享 SoC 内存带宽争用会导致各模块出现正相关共模卡顿），更不能用均值掩盖尾部。实时安全验收必须直接在端到端真实负载下统计使用时刻年龄 $\Delta t_{\text{age}}$ 的 `p99`、`p99.9` 以及**最长连续无新鲜观测时间窗口**——一旦该窗口越过安全预算，即刻移交下一篇的确定性降级状态机（[088](088-degradation.md)）。

---

## 参考来源

- **[1]** Open Robotics. *About Quality of Service Settings (`KEEP_LAST`, `Deadline`, `Lifespan`, `SensorDataQoS`)*, ROS 2 Official Documentation (`ros2_documentation` commit `8281194`). https://github.com/ros2/ros2_documentation/blob/82811942ac9577dea68689ffc505de7940677553/source/ROS-Framework/interfaces/topics/About-Quality-of-Service-Settings.rst
- **[2]** Open Robotics. *About Executors (Wait-set scheduling semantics & priority inversion limits)*, ROS 2 Official Documentation (`ros2_documentation` commit `8281194`). https://github.com/ros2/ros2_documentation/blob/82811942ac9577dea68689ffc505de7940677553/source/ROS-Framework/client-libraries/About-Executors/About-Executors.rst
- **[3]** Tully Foote et al. *Clock and Time in ROS 2 (`SYSTEM_TIME`, `STEADY_TIME`, `ROS_TIME`)*, ROS 2 Design Articles. https://design.ros2.org/articles/clock_and_time.html

关联阅读：[016 时间同步](016-time-sync.md) · [058 轨迹跟踪](058-trajectory-tracking.md) · [086 车端推理](086-onboard-inference.md) · [088 最小风险策略与降级](088-degradation.md) · [返回百篇总目录](../catalog.md)
