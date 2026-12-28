# 088 最小风险策略（MRC）与故障降级——确定性状态机、能力矩阵与看门狗机制

自车正以 $72\text{ km/h}$（$20\text{ m/s}$）准备向右变道，前轮刚压上右侧虚线，负责监控右后盲区的相机驱动突然卡死——糟糕的是，相机进程并没有崩溃退出，而是以 $30\text{ Hz}$ 持续重发卡死前最后一帧静态画面，并照常打上最新系统时间戳；或者端到端大模型因极端输入陷入内存抖动，单帧推理卡了 $300\text{ ms}$ 没吐出轨迹。此时如果系统只有一条粗暴规则“遇到任何故障一律向右靠边停车（Pull Over）”，车辆就会在完全看不见右后方来车的情况下盲目向右打方向，把一次单传感器故障直接演变成高速侧面碰撞。

**故障降级（Degradation）与最小风险机动（MRM, Minimum Risk Maneuver）的本质，是用不依赖复杂黑盒模型的确定性监控器（看门狗）揪出静默失效，盘点此刻还剩哪些可靠物理能力，通过确定性状态机接管控制权，把车辆带入可验证的最小风险状态（MRC, Minimal Risk Condition）。**

---

## 一、看门狗（Watchdog）与静默故障检测：活着不等于有效

车端异常远不止“进程崩溃（Crash）”或“网线断开”这类显性断流。最危险的是**有消息、有频率、数值看似合法但内容已失效的静默故障（Silent Data Corruption / Stale Stream）**。按 ISO 26262 运行期监控原则与车载安全架构实践，故障检测层必须在独立于主推理进程的监控单元（或高安全等级安全岛 MCU）上并行运行四类检查：

| 故障模式 | 仅查进程心跳 / FPS 为何漏检？ | 确定性看门狗与一致性检测机制 |
|---|---|---|
| **图像冻结但时间戳刷新** | 驱动线程照常按 $30\text{ Hz}$ 发包，消息间隔 `Deadline` 正常 | 计算相邻帧像素块硬件校验和 $\text{CRC32}(I_t) == \text{CRC32}(I_{t-1})$；或比对轮速/IMU 非零运动时全图光流是否为零 |
| **模型推理超时 / 队列死锁** | 进程未崩，甚至仍在重发上一拍旧轨迹缓存 | **窗口看门狗（Windowed Watchdog）**：主链路必须在严格时间窗 $[T_{\min}, T_{\max}]$ 内提交绑定了递增 `t_capture` 的活性令牌（Alive Token），过慢或过快死循环均触发超时中断 |
| **传感器外参松动 / 定位慢漂** | 各传感器帧率与图像清晰度全部满分 | 跨模态几何残差检验：激光车道线反射率与相机投影重投影误差超限，或定位保护界 $\text{HPL} > \text{HAL}$（见 [040](040-localization-integrity.md)） |
| **规划输出非物理跳变（NaN / 越界）** | 神经网络按时返回了张量，无异常退出码 | 确定性安全包络校验器（Safety Envelope Checker）：逐点检查曲率 $\kappa$、横向加速度 $v^2\kappa$、纵向加减速 $a_x$ 是否越过轮胎附着与执行器物理硬限 |

---

## 二、基于剩余能力矩阵的确定性降级状态机

发现故障后“该选哪种处置动作”，不能靠拍脑袋写统一口号，而要对**候选机动动作所需的最小能力集合**做布尔可满足性匹配。

### 1. 剩余能力—机动动作映射表

参考 Autoware Fail-safe 架构中的 `autoware_mrm_handler` 与车辆指令门控 `VehicleCmdGate` 设计 [1][2]，以及多通道互验仲裁架构 *The Safety Shell* [3]，不同失效组合能够支撑的最高安全机动截然不同：

| 失效场景 | 仍存活的可靠能力 | 允许的最高安全动作 | 严禁执行的危险动作 |
|---|---|---|---|
| 右后盲区相机失效（未跨线） | 前视感知 + 高精定位 + 横纵向线控 | **功能受限运行（Degraded）**：锁死当前车道跟车、立即禁止向右变道并限速 | 继续执行右变道，或盲目向右路肩靠边停车 |
| 右侧相机在变道跨线中途失效 | 前视/左视感知 + 原车道短时占用记忆 + 线控 | 若原车道后方经左后观测确认仍空闲则平滑回正；否则在当前位置微调居中后开启双闪受控减速 | 大曲率猛打方向急切回原车道（易失稳或撞原车道快车） |
| 主感知/主规划 SoC 超时挂死 | 独立备份控制器 + 原始毫米波/超声波/前视基础AEB + 当前车道参考线最后有效缓存 + 线控制动/转向 | **车道内最小风险停车（MRM In-Lane Stop）**：沿已验证的短时当前车道中心线以平顺减速度（如 $-2.5\sim -3.5\text{ m/s}^2$）刹停、拉起电子驻车（EPB）、点亮双闪 | 依赖复杂语义规划的跨多车道靠边停车 |
| 全环境条件持续恶化（暴雨越过 ODD 阈值，但全传感器仍在线） | 全周基础避障感知 + 定位 + 路肩地图 + 线控 | **路肩靠边最小风险停车（MRM Pull-Over）**（L4）或提前充足时间窗口发出接管请求 TOR（L3，见 [091](091-product-roles.md)） | 不降速继续按干地高速上限巡航 |
| 主线控制动通道无响应 | 冗余备份制动执行器（如 RBU / 副液压回路） + 转向控制 | 门控瞬时切断主通道，由备份制动通路闭环减速至静止 | 只发软件请求而不核验实际轮速减速度 $\dot{v}$ 反馈 |

### 2. 确定性 MRM / MRC 状态转移与防抖动滞回（Hysteresis）

```mermaid
stateDiagram-v2
    [*] --> NOMINAL : "全传感器 + 定位 + 规划 + 线控健康"
    NOMINAL --> DEGRADED : "非关键冗余退化 (限速/禁变道)"
    DEGRADED --> NOMINAL : "连续 N_rec 帧健康 ∧ 状态缓存重建完成"
    NOMINAL --> MRM_PULL_OVER : "超 ODD / 关键故障 ∧ 侧向感知与路肩可用"
    DEGRADED --> MRM_PULL_OVER : "退化升级 ∧ 侧向感知与路肩可用"
    NOMINAL --> MRM_IN_LANE_STOP : "主感知或主规划超时 / 侧向盲区失明"
    DEGRADED --> MRM_IN_LANE_STOP : "核心链路失明 / 定位保护界超限"
    MRM_PULL_OVER --> MRM_IN_LANE_STOP : "靠边途中侧向观测丢失或响应偏差超限"
    MRM_IN_LANE_STOP --> EMERGENCY_STOP : "车距紧急冲突或常规 MRM 减速度反馈不足"
    MRM_PULL_OVER --> MRC_REACHED : "车速 v = 0 ∧ 驻车 EPB 锁止 ∧ 双闪开启"
    MRM_IN_LANE_STOP --> MRC_REACHED : "车速 v = 0 ∧ 驻车 EPB 锁止 ∧ 双闪开启"
    EMERGENCY_STOP --> MRC_REACHED : "车速 v = 0 ∧ 驻车锁止"
    MRC_REACHED --> NOMINAL : "仅限致命故障清除 + 人工/运维显式复位确认"
```

状态机实现中有两条铁律不可违背：
1. **指令门控唯一仲裁权（Command Gate Arbitration）**：主规划器仍在半死不活地偶发吐出“加速指令”时，`VehicleCmdGate` 一旦切入 `MRM_*` 状态，必须从硬件/底层多路选择器上物理屏蔽主规划通道，严禁主通道与 MRM 发生控制权拉锯或出现几十毫秒的零指令空档 [1]。
2. **闭环响应核验与非对称恢复滞回（Anti-Flapping）**：发出 MRM 请求绝不等于达到 MRC——状态机必须实时比对底盘轮速计反馈的实际减速度 $a_{\text{meas}}$ 是否跟踪目标 $a_{\text{MRM}}$；若主制动器失效导致 $0.2\text{ s}$ 内未建压，须立刻升级触发冗余制动通道。反之，当松动的相机线束偶发恢复 $1$ 帧画面时，严禁立刻从 `DEGRADED` 或 `MRM` 跳回 `NOMINAL`（否则下一帧再断会导致车辆在高速上反复急刹又加速抽搐）：恢复必须满足连续 $N_{\text{rec}}$ 帧（如持续 $3\sim 5\text{ s}$）校验通过且时序特征缓存完成冷启动对齐；一旦已进入严苛的 `MRM` 或 `MRC_REACHED`，通常锁定直至停车并经显式安全自检复位。

---

## 三、看门狗去抖时间预算 vs 盲开停车距离算例

看门狗超时阈值面临尖锐的工程折中：阈值设得太短（如 $1$ 帧超时就急刹），偶发一帧电磁干扰丢包就会引发高速幽灵急刹；去抖（Debounce）确认帧数设得太长，故障发生期间车辆就在失明状态下高速狂奔。

把从故障物理发生到车辆完全刹停的总纵向距离 $d_{\text{MRM}}$ 写成初速度 $v_0$、采样周期 $T_s$、连续丢失确认帧数 $N_{\text{miss}}$、状态仲裁与门控切换耗时 $\Delta t_{\text{arb}}$、底盘建压延迟 $\Delta t_{\text{act}}$ 以及 MRM 受控减速度 $a_{\text{MRM}}$ 的函数：

$$d_{\text{MRM}} = v_0 \cdot \big(\underbrace{N_{\text{miss}} T_s}_{\text{看门狗确认}} + \Delta t_{\text{arb}} + \Delta t_{\text{act}}\big) + \frac{v_0^2}{2\, a_{\text{MRM}}}$$

代入城市快速路工况数值手算：$v_0 = 20.0\text{ m/s}$（$72\text{ km/h}$），主感知周期 $T_s = 50\text{ ms}$（$20\text{ Hz}$），门控切换 $\Delta t_{\text{arb}} = 30\text{ ms}$，制动建压 $\Delta t_{\text{act}} = 120\text{ ms}$，为防后车追尾采用受控平顺减速度 $a_{\text{MRM}} = 3.5\text{ m/s}^2$（纯减速段距离为 $\frac{20.0^2}{2 \times 3.5} = \frac{400}{7} \approx 57.14\text{ m}$）：

- **方案 A（紧凑看门狗，$N_{\text{miss}} = 3$ 帧 $= 150\text{ ms}$）**：
  - 建压前总空走时间 $\tau_A = 0.15 + 0.03 + 0.12 = 0.30\text{ s}$，盲开距离 $20.0 \times 0.30 = 6.00\text{ m}$；
  - 总停车距离：$d_A = 6.00 + 57.14 = \mathbf{63.14\text{ m}}$。
- **方案 B（宽松去抖，$N_{\text{miss}} = 15$ 帧 $= 750\text{ ms}$）**：
  - 建压前总空走时间 $\tau_B = 0.75 + 0.03 + 0.12 = 0.90\text{ s}$，盲开距离 $20.0 \times 0.90 = 18.00\text{ m}$；
  - 总停车距离：$d_B = 18.00 + 57.14 = \mathbf{75.14\text{ m}}$（在完全失明状态下多冲出去 **$12.00\text{ m}$**，约 $2.5$ 个车身长度！）。

算例表明：**看门狗容忍的最大确认时间上限，严格受当前车速下最后一份有效已验证空闲走廊长度（Verified Free-Space Horizon）反推约束**——如果上一帧感知只确认了前方 $70\text{ m}$ 车道内无静态障碍，那么方案 B 的 $75.14\text{ m}$ 停车距离已经冲出了已知安全区，此时要么压低允许的最高巡航车速 $v_0$，要么收紧看门狗窗口并在紧急段提高减速度。

---

## 四、冗余架构的共因失效（CCF）边界

Waymo 等 L4 无人驾驶架构公开配备了主备双计算平台、冗余转向电机、冗余制动回路与独立备用电源（主系统掉电或死机时由备用计算单元接管受控停车）[4]。然而在审查任何“双冗余”方案时，绝不能把独立失效率简单平方（$10^{-4} \times 10^{-4} = 10^{-8}$），必须逐项排查**共因失效（Common-Cause Failure, CCF）**：

1. **物理与供电共因**：两块 SoC 若共用同一路未隔离的 $12\text{ V}$ DC-DC 电源轨、同一根高速以太网交换机背板或迎风面同一块易被泥浆一次性糊死的传感器护罩，一次石击或电压跌落就会令主备同时失明。
2. **同构软件与输入共因**：若主通道和备份通道跑的是同一份端到端神经网络代码、读取同一份损坏的高精地图文件，遇到触发除零异常或对抗样本的极端输入时，主备两套硬件会在同一毫秒双双崩溃。因此高可靠备份通道必须遵循**异构精简原则（Simplex / Safety Shell）**：备份链路放弃复杂的全局导航与博弈变道，只用经过严格边界验证的轻量传统几何/毫米波感知与车道保持减速控制器，专门服务于“几秒内稳稳停住”这一单一目标；而在车内无安全员的 L4 系统中，更严禁把“播放接管提示音”当成有效故障后备。

---

## 参考来源

- **[1]** The Autoware Foundation. *Autoware Architecture v1 — Fail-safe Interfaces (`VehicleCmdGate`, MRM State & Behavior)*, Official Documentation. https://docs.autoware.org/main/design/autoware-architecture-v1/interfaces/ad-api/features/fail-safe/
- **[2]** The Autoware Foundation. *`autoware_mrm_handler` System Design*, Autoware Universe Documentation. https://autowarefoundation.github.io/autoware_universe/pr-10077/system/autoware_mrm_handler/ （核对依据行为可用性、车辆模式与运动状态仲裁 `comfortable_stop` / `emergency_stop` / `pull_over` 的状态机机制。）
- **[3]** Jonasadeo et al. *The Safety Shell: An Architecture to Handle Functional Insufficiencies in Automated Driving*, arXiv:2311.08413, 2023. （核对多异构驾驶通道互验世界模型与轨迹安全包络的运行期仲裁架构。）
- **[4]** Waymo LLC. *Waymo Driver — Redundant Backups (Compute, Braking, Steering, Power)*. https://community.waymo.com/waymo-driver/

关联阅读：[040 定位完整性](040-localization-integrity.md) · [079 安全案例](079-safety-case.md) · [080 功能安全与 SOTIF](080-functional-safety-sotif.md) · [087 实时链路](087-realtime-latency.md) · [返回百篇总目录](../catalog.md)
