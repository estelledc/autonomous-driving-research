# 058 轨迹跟踪：横向和纵向控制

运动规划器以 $10\text{ Hz}$ 下发了一条带时间戳的理想参考轨迹 $\{(x_{\text{ref},k}, y_{\text{ref},k}, \theta_{\text{ref},k}, \kappa_{\text{ref},k}, v_{\text{ref},k}, a_{\text{ref},k}, t_k)\}$。如果实车死死贴在道路中心线上（横向偏差为零），却因为上坡阻力比计划时刻晚到了 $2.0\text{ s}$，算不算跟上了轨迹？

答案取决于控制器采用哪种**参考匹配模式**：只按空间最近点匹配（Spatial Path Tracking）时几何满分，但若路口规划算好的是“趁横向车到达前提前 $2\text{ s}$ 穿过去”的时空窗口（见 [055 时空规划](055-spatiotemporal-planning.md)），晚到 $2.0\text{ s}$ 恰恰一头撞进冲突区！轨迹跟踪控制（Trajectory Tracking Control）以 $50\text{–}100\text{ Hz}$ 运行在规控栈最底端，通过**前馈（Feedforward）预置已知物理需求 + 反馈（Feedback）实时纠偏**，分横、纵两路驱动转向机与动力/制动系统。

## 一、误差定义与横纵向控制闭环信号流

```mermaid
flowchart LR
  A["参考轨迹 (x_ref, y_ref, θ_ref, κ_ref, v_ref, a_ref, t)"] --> C["空间投影 s* (横向) + 时间/进度匹配 (纵向)"]
  B["高频底盘状态 (位置, 航向 ψ, 车速 v, 俯仰坡度 θ_pitch)"] --> C
  C --> D1["横向: 曲率前馈 atan(Lκ_ref) + Pure Pursuit / Stanley 反馈 → δ_cmd"]
  C --> D2["纵向: a_ref + 坡度补偿前馈 + 抗饱和 PID + 停车状态机 → a_cmd"]
  D1 --> E["限幅 / 限速率 / 底盘线控接口"]
  D2 --> E
```

在常规中小侧滑巡航工况下，工程上普遍将跟踪拆解为横向转向与纵向加减速两路（符号约定左转为正）：
- **横向误差 $e_y$**：车辆参考点（Pure Pursuit 取**后轴中心**，Stanley 取**前轴中心**！）到参考路径最近切线的有符号法向偏移（本篇统一规定：参考路径在车辆左侧、需向左打方向纠偏时记 $e_y > 0$，车偏在路径左侧需向右纠偏时记 $e_y < 0$）；
- **航向误差 $\psi_e$**：参考路径最近点切线角减去车身当前航向角 $\psi_e = \text{wrapToPi}(\theta_{\text{ref}} - \psi)$；
- **纵向速度与位置误差**：$e_v = v_{\text{ref}} - v$，时序纵向进度误差 $e_s = s_{\text{ref}}(t) - s(t)$。

**为什么不能只靠误差反馈（PID），必须加曲率前馈？** 假设自车在直道末端以零误差（$e_y = 0, \psi_e = 0$）驶入曲率 $\kappa_{\text{ref}} = 0.05\text{ m}^{-1}$（半径 $20\text{ m}$）的弯道。纯反馈控制器在入弯瞬间看到误差为零，输出转角 $\delta = 0$，非得等车身被甩出弯外产生几分米的横向误差后才开始慢吞吞追赶；而直接读取参考曲率叠加**阿克曼几何前馈** $\delta_{\text{ff}} = \arctan(L \kappa_{\text{ref}}) = \arctan(2.8 \times 0.05) \approx \mathbf{7.97^\circ}$，入弯瞬间方向盘就能主动打到位，反馈环只需轻松修补轮胎侧偏与路面小扰动。

## 二、几何横向控制双雄：Pure Pursuit 与 Stanley 控制律推导

### 1. Pure Pursuit（纯追踪控制：后轴参考点 + 前视距离 $l_d$）
Coulter（CMU-RI-TR-92-01）提出的 Pure Pursuit 以**后轴中心**为原点建立车体局部坐标系（$x$ 轴朝车头正前，$y$ 轴朝左）：在参考路径前方截取距离后轴恰好等于**前视预瞄距离 $l_d$** 的预瞄点 $(x_L, y_L)$（满足 $x_L^2 + y_L^2 = l_d^2$，预瞄方位角 $\alpha = \text{atan2}(y_L, x_L)$）。

求一条从后轴原点出发、与当前车头方向（$x$ 轴）相切并恰好穿过 $(x_L, y_L)$ 的圆弧半径 $R$。圆心位于左法向 $(0, R)$，由圆方程 $x_L^2 + (R - y_L)^2 = R^2$ 展开消去 $R^2$：

$$
x_L^2 + y_L^2 - 2 R y_L = 0 \implies \kappa_{\text{PP}} = \frac{1}{R} = \frac{2 y_L}{l_d^2} = \frac{2 \sin\alpha}{l_d}
$$

代入运动学自行车关系 $\tan\delta = L \kappa$，得到 **Pure Pursuit 控制律**：

$$
\delta_{\text{PP}} = \arctan\left(\frac{2 L \sin\alpha}{l_d}\right) = \arctan\left(\frac{2 L y_L}{l_d^2}\right)
$$

在小航向差与小横向偏差下（$y_L \approx e_y + l_d \psi_e$），线性化观察其物理实质：$\delta_{\text{PP}} \approx \frac{2L}{l_d^2} e_y + \frac{2L}{l_d} \psi_e$！可见**前视距离 $l_d$ 直接主宰了等效比例增益（与 $l_d^2$ 成反比）**：
- $l_d$ 太短 $\implies$ 增益 $\frac{2L}{l_d^2}$ 极大，高速下轻微定位噪声就引发剧烈画龙超调振荡；
- $l_d$ 太长 $\implies$ 急弯处直接拉一条长弦瞄向弯道出口，严重**切内弯（Corner Cutting）**压上内侧路肩。因此工程上必须令预瞄距离随车速线性自适应调度：$l_d(v) = \text{clip}(l_0 + k_v v,\ l_{\min},\ l_{\max})$。

### 2. Stanley 控制律（前轴参考点 + 与车速解耦的指数收敛）
Hoffmann、Tomlin、Montemerlo 与 Thrun 为 DARPA 挑战赛冠军车 Stanley 设计的横向控制器（*Journal of Field Robotics* 2006 第 9 节式 (7)–(9) 及 ACC 2007）抛弃了远端预瞄弦，改以**前轴中心**到最近路径点的法向偏差 $e_f(t)$ 与路径切线相对航向差 $\psi_e(t)$ 直接构造非线性控制律（工程加入低速软化常数 $v_s \approx 0.5\text{ m/s}$ 防停车除零）：

$$
\delta_{\text{Stanley}}(t) = \text{clip}\left(\psi_e(t) + \arctan\left(\frac{k\, e_f(t)}{v(t) + v_s}\right),\ -\delta_{\max},\ +\delta_{\max}\right)
$$

它的几何精妙之处在于闭环收敛率**天然与车速 $v(t)$ 解耦**：当前轮打出 $\delta = \psi_e + \arctan\left(\frac{k e_f}{v}\right)$ 时，前轮指向相对参考路径切线的夹角正好是 $\delta - \psi_e = \arctan\left(\frac{k e_f}{v}\right)$。在无侧滑运动学下，前轴中心靠近路径的法向速度为（设路径在左 $e_f > 0$ 时纠偏减小距离，写为距离衰减微分方程）：

$$
\dot{e}_f(t) = -v(t) \sin\left(\arctan\frac{k\, e_f(t)}{v(t)}\right) = \frac{-k\, e_f(t)}{\sqrt{1 + \left(\dfrac{k\, e_f(t)}{v(t)}\right)^2}}
$$

- 当横向偏差较大（$|k e_f| \gg v$）时，$\arctan \to \pm \frac{\pi}{2}$，前轮直接垂直指向参考路径以最快物理速率 $v(t)$ 归位；
- 当进入小偏差邻域（$|k e_f| \ll v$）时，分母 $\approx 1$，车速 $v(t)$ 分子分母完美约消，退化为一阶线性指数收敛 $\dot{e}_f(t) \approx -k\, e_f(t) \implies \mathbf{e_f(t) \approx e_f(0)\, e^{-k t}}$，时间常数 $1/k$ 不随车速飙升而失稳（高速越野实车上进一步叠加转向柱阻尼、横摆阻尼与稳态轮胎侧偏角前馈补偿）。

## 三、纵向控制：前馈 + 抗积分饱和 PID + 停车状态机

纵向期望加速度指令结构（以 Autoware `autoware_pid_longitudinal_controller` 为准）由参考加速度前馈、俯仰坡度重力补偿前馈及速度误差 PID 组成：

$$
a_{\text{cmd}} = \underbrace{a_{\text{ref}} + g \sin\theta_{\text{pitch}}}_{\text{纵向与坡度前馈}} + K_p e_v + K_i \int e_v\, dt + K_d \frac{d e_v}{dt}
$$

两处最易撞车的纵向工程细节：
1. **执行器饱和与抗积分饱和（Anti-Windup）**：当大坡起步或发动机/电机扭矩已顶到物理上限 $a_{\max} = 1.5\text{ m/s}^2$ 时，实际车速一时追不上 $v_{\text{ref}}$，$e_v > 0$ 持续存在。若不冻结或限幅积分器 $I = \int e_v dt$，积分项会在几秒内蓄满巨大正值；等车速终于追平 $v = v_{\text{ref}}$（$e_v = 0$）那一刻，庞大的历史积分残余仍会推着油门继续猛冲造成严重超速过冲。必须在输出触发饱和（$a_{\text{raw}} > a_{\max}$ 且 $e_v > 0$）时立即执行**条件积分冻结（Clamping）**或反算泄放；
2. **禁止上下层重复做坡度补偿**：若上层纵向控制器已经加了 $+g\sin\theta_{\text{pitch}}$，而底层线控底盘又拿包含重力分量的 IMU 比力加速度计做闭环，或者两层各加了一遍坡度补偿，车辆在坡道上就会产生双倍推力过冲；且定点刹停（`STOPPING → STOPPED` 状态机）必须在车速趋零瞬间平顺切换至驻车保持制动力（Hold Brake），防止坡道溜车。

## 四、手算算例：Pure Pursuit 前视距离画龙/切弯悖论 vs Stanley 全速域对比

设轿车轴距 $L = 2.80\text{ m}$。当前车辆平行于直线参考路径（$\psi_e = 0$），但偏在参考路径右侧 $1.00\text{ m}$ 处（即路径在车辆左侧 $e_y = e_f = +1.00\text{ m}$，在车体系下前方距离 $l_d$ 处的路径预瞄点横向坐标约为 $y_L = +1.00\text{ m}$）。对比低速 $v = 5.0\text{ m/s}$ 与高速 $v = 20.0\text{ m/s}$ 下两种控制器的输出（Stanley 取增益 $k = 1.5\text{ s}^{-1}, v_s = 0.5\text{ m/s}$）：

| 工况与参数设置 | Pure Pursuit 曲率 $\kappa = \frac{2 y_L}{l_d^2}$ | Pure Pursuit 转角 $\delta_{\text{PP}}$ | Pure Pursuit 瞬时横加 $v^2\kappa$ | Stanley 转角 $\delta_{\text{Stanley}}$ |
|---|---:|---:|---:|---:|
| 低速 $5\text{ m/s}$，短预瞄 $l_d = 5.0\text{ m}$ | $0.0800\text{ m}^{-1}$ | **$+12.63^\circ$** | $2.00\text{ m/s}^2$（平顺） | **$+15.26^\circ$**（快速归中） |
| **高速 $20\text{ m/s}$，仍用短预瞄 $l_d = 5.0\text{ m}$** | $0.0800\text{ m}^{-1}$ | **$+12.63^\circ$（不随速度减小！）** | **$32.00\text{ m/s}^2$（$3.26g$ 瞬间失控画龙！）** | — |
| 高速 $20\text{ m/s}$，自适应长预瞄 $l_d = 20.0\text{ m}$ | $0.0050\text{ m}^{-1}$ | **$+0.80^\circ$** | $2.00\text{ m/s}^2$（恢复平顺） | **$+4.18^\circ$**（自动随 $1/v$ 衰减） |

再算一笔**长预瞄切内弯账本**：当采用 $l_d = 20.0\text{ m}$ 驶入半径 $R = 20.0\text{ m}$ 的城市右转弯道时，弦长 $l_d$ 对应的圆弧弓高（弦中点到外弧的内切缩进量）为：

$$
\Delta e_{\text{cut}} = R - \sqrt{R^2 - \left(\frac{l_d}{2}\right)^2} = 20.0 - \sqrt{400 - 100} = 20.0 - 17.32 = \mathbf{2.68\text{ m}}
$$

这揭示了单点预瞄 Pure Pursuit 的固有几何两难：拉长 $l_d$ 保住直道高速稳定性，就会在弯道切出数米的内弯偏差。

## 五、一手文献证据锚点与失效边界

- **Hoffmann 等（JFR 2006 / ACC 2007）**：在 $212\text{ km}$ 莫哈韦沙漠越野赛道（车速最高超 $60\text{ km/h}$）实车验证了 Stanley 控制律的全局相平面收敛性，稳态跟踪偏差控制在定位噪声量级。
- **单步几何控制律的共同失效边界**：无论是 Pure Pursuit 还是 Stanley，都**不具备多步未来优化视野，也无法显式处理方向盘最大转速约束 $|\dot{\delta}| \le \dot{\delta}_{\max}$ 与未来可变宽度的障碍物边界**——当参考轨迹在 $1.0\text{ s}$ 后有一个急S弯、或者规划重算导致参考线横向跳变 $0.3\text{ m}$ 时，无约束几何控制律会瞬间打满转向速率上限引发执行器滞后超调。要将未来多步参考轨迹、车辆动力学与执行器硬约束统一求解，必须引入下一篇 [059 模型预测控制（MPC）](059-model-predictive-control.md)。

---

- **对应导论章节**：[第七章 让计划真正发生：控制与实时反馈](../book/index.md#chapter-07) · [核心术语速查](../glossary.md)
- **上一篇**：[057 车辆模型：运动学与动力学的边界](057-vehicle-models.md) · **下一篇**：[059 模型预测控制：滚动优化的机制](059-model-predictive-control.md) · [返回百篇总目录](../catalog.md)
