# 工程场景 1：AEB 制动时延预算与梯形建压边界

城市快速路上前车因故障静止在车道内。自车以 $72\text{ km/h}$ 匀速驶近，前视相机曝光瞬间自车前保险杠距前车后保险杠的净距为 $d_0 = 45.0\text{ m}$。如果把制动距离简单算成教科书质点公式 $\frac{v_0^2}{2 a_{\max}}$，很容易得出“余量充裕”的乐观错觉；但在真实车端（参考 [Autoware 自动紧急制动模块 AEB](https://autowarefoundation.github.io/autoware_universe/main/control/autoware_autonomous_emergency_braking/)），从光子打到 CMOS 传感器到底盘轮缸建满液压，中间横亘着**链路死区延迟**与**加加速度受限的建压斜坡**，雨天路面还会直接腰斩最大附着减速度。

本课通过三段式纵向运动微积分，把端到端时延账本、梯形减速度建压积分、路面摩擦边界以及纵向速度闭环反馈逐一算清。

```mermaid
flowchart LR
    A["t = 0: 相机曝光 (净距 d0 = 45 m)"] --> B["死区段 τ_d: 传输+推理+通信, a = 0"]
    B --> C["建压斜坡段 τ_r: 液压线性爬升至 -a_max"]
    C --> D["稳态满刹段: 维持 -a_max 直至 v = 0"]
    D --> E["纵向控制器: 前馈加速度 + 速度误差反馈"]
```

## 一、量纲统一与端到端死区延迟（Dead-time）

首先把常用车速单位千米/小时换算为国际单位制米/秒（$\text{m/s}$）：

$$v_0 = 72\text{ km/h} = \frac{72 \times 1000\text{ m}}{3600\text{ s}} = 20.0\text{ m/s}$$

拆解从相机曝光完成到制动卡钳刚刚接触刹车盘开始产生减速度之前的**纯死区时间 $\tau_d$**：

- 图像曝光读出与 GMSL/以太网传输：$\tau_{\text{cam}} = 35\text{ ms}$；
- 多任务感知检测 + 跟踪关联 + AEB 碰撞时间（TTC）判定：$\tau_{\text{perc+plan}} = 85\text{ ms}$；
- CAN-FD / 车载以太网底盘报文下发与线控制动阀体响应死区：$\tau_{\text{act}} = 60\text{ ms}$；
- 合计纯死区延迟：$\tau_d = 35 + 85 + 60 = 180\text{ ms} = 0.18\text{ s}$。

在 $t \in [0, \tau_d]$ 内，自车加速度 $a(t) = 0$，车速维持 $20.0\text{ m/s}$，白白消耗掉的第一段空走距离为：

$$d_1 = v_0 \tau_d = 20.0 \times 0.18 = 3.60\text{ m}$$

## 二、梯形建压斜坡：用导数与定积分算清建压损失

物理制动器无法在 $t = 0.18\text{ s}$ 瞬间从 $0$ 阶跃到最大减速度 $-a_{\max}$（那意味着无穷大的冲击度/加加速度 $j = \frac{\mathrm{d}a}{\mathrm{d}t}$）。线控制动系统（如 Bosch iBooster / ESP）全建压通常需要 $\tau_r = 0.30\text{ s}$ 的线性爬坡期。

设干燥沥青路面紧急制动最大稳态减速度幅值为 $a_{\max} = 8.0\text{ m/s}^2$（即纵向加速度达 $-8.0\text{ m/s}^2$），建压期 $\tau \in [0, \tau_r]$（令局部时间 $\tau = t - \tau_d$）内减速度线性建立：

$$a(\tau) = -\frac{a_{\max}}{\tau_r}\,\tau = -\frac{8.0}{0.30}\,\tau \approx -26.67\,\tau \quad (\text{m/s}^2)$$

此处斜率 $-26.67\text{ m/s}^3$ 即为纵向加加速度（Jerk）。对加速度关于时间 $\tau$ 做一次定积分得到建压期车速函数 $v(\tau)$，再对速度做一次定积分得到第二段建压期行驶距离 $d_2$：

$$v(\tau) = v_0 + \int_0^\tau a(u)\,\mathrm{d}u = v_0 - \frac{a_{\max}}{2\tau_r}\,\tau^2$$

在建压结束时刻 $\tau = \tau_r = 0.30\text{ s}$，车速降至：

$$v_r = v(\tau_r) = v_0 - \frac{1}{2} a_{\max} \tau_r = 20.0 - \frac{1}{2} \times 8.0 \times 0.30 = 20.0 - 1.20 = 18.80\text{ m/s}$$

再对 $v(\tau)$ 在 $[0, \tau_r]$ 上积分求建压段位移 $d_2$：

$$d_2 = \int_0^{\tau_r} \left(v_0 - \frac{a_{\max}}{2\tau_r}\tau^2\right)\mathrm{d}\tau = v_0 \tau_r - \frac{1}{6} a_{\max} \tau_r^2 = 20.0 \times 0.30 - \frac{1}{6} \times 8.0 \times 0.30^2 = 6.00 - 0.12 = 5.88\text{ m}$$

## 三、稳态满刹段与三段式总停车距离公式

从 $t = \tau_d + \tau_r = 0.48\text{ s}$ 起，车辆以恒定最大减速度 $-a_{\max} = -8.0\text{ m/s}^2$ 从 $v_r = 18.80\text{ m/s}$ 匀减速至静止 $v = 0$。所需时间 $\tau_s = \frac{v_r}{a_{\max}} = \frac{18.80}{8.0} = 2.35\text{ s}$，第三段满刹位移 $d_3$ 为：

$$d_3 = \frac{v_r^2}{2 a_{\max}} = \frac{18.80^2}{2 \times 8.0} = \frac{353.44}{16.0} = 22.09\text{ m}$$

将三段合并，即得工程常用的**带死区与线性建压的完整紧急制动距离公式**：

$$d_{\text{stop}} = \underbrace{v_0 \tau_d}_{d_1\text{ 死区段}} + \underbrace{\left(v_0 \tau_r - \frac{1}{6} a_{\max} \tau_r^2\right)}_{d_2\text{ 建压斜坡段}} + \underbrace{\frac{\left(v_0 - \frac{1}{2} a_{\max} \tau_r\right)^2}{2 a_{\max}}}_{d_3\text{ 稳态满刹段}} = v_0 \left(\tau_d + \frac{\tau_r}{2}\right) + \frac{v_0^2}{2 a_{\max}} - \frac{a_{\max} \tau_r^2}{24}$$

验证数值：$d_{\text{stop}} = 3.60 + 5.88 + 22.09 = 31.57\text{ m}$（用化简右式算：$20\times(0.18 + 0.15) + \frac{400}{16} - \frac{8\times 0.09}{24} = 6.60 + 25.00 - 0.03 = 31.57\text{ m}$，分毫不差）。

看清化简式第一项 $v_0(\tau_d + \frac{\tau_r}{2})$ 的物理直觉：**持续 $\tau_r = 0.30\text{ s}$ 的线性建压斜坡，在距离损失上几乎等价于给系统额外增加了 $\frac{\tau_r}{2} = 0.15\text{ s}$（即 $3.0\text{ m}$）的纯死区延迟！** 若按理想瞬时满刹 $\frac{v_0^2}{2a_{\max}} = 25.00\text{ m}$ 估算，会严重低估 $6.57\text{ m}$ 的停车距离。

## 四、边界对照：雨天湿滑路面的附着极限崩溃

轮胎能提供的最大纵向减速度受路面附着系数 $\mu$ 硬性封顶：$a_{\max} \le \mu g$（取重力加速度 $g = 9.8\text{ m/s}^2$）。即使算法请求 $-8.0\text{ m/s}^2$，一旦超过 $\mu g$，车轮即进入滑移率失稳区触发 ABS 点刹，实际减速度被锁死在路面物理上限。

对比同一初速 $v_0 = 20.0\text{ m/s}$、初始净距 $d_0 = 45.0\text{ m}$、$\tau_d = 0.18\text{ s}$、$\tau_r = 0.30\text{ s}$ 在三种工况下的结果：

| 路面与链路工况 | 最大可达减速度 $a_{\max}$ | 死区 + 建压段 ($d_1 + d_2$) | 满刹段 $d_3$ | 总停车距离 $d_{\text{stop}}$ | 相对 $45.0\text{ m}$ 障碍的结果 |
|---|---:|---:|---:|---:|---|
| 干燥沥青（$\mu \approx 0.85$） | $8.0\text{ m/s}^2$ | $9.48\text{ m}$ | $22.09\text{ m}$ | $31.57\text{ m}$ | 安全停住，余量 $+13.43\text{ m}$ |
| 大雨湿滑路面（$\mu = 0.40$） | $3.92\text{ m/s}^2$ | $9.54\text{ m}$ | $48.03\text{ m}$ | $57.57\text{ m}$ | **碰撞**（超调 $12.57\text{ m}$，撞击残余车速 $9.93\text{ m/s}$） |
| 雨天且主动限速至 $54\text{ km/h}$ ($15\text{ m/s}$) | $3.92\text{ m/s}^2$ | $7.14\text{ m}$ | $26.47\text{ m}$ | $33.61\text{ m}$ | 安全停住，余量 $+11.39\text{ m}$ |

（注：第 2 行撞击残余车速由 $45.0 - 9.54 = 35.46\text{ m}$ 剩余距离代入 $v_{\text{impact}} = \sqrt{v_r^2 - 2 a_{\max} \cdot 35.46} = \sqrt{19.412^2 - 2\times 3.92\times 35.46} \approx 9.93\text{ m/s}$ 算出。）这正是第一章运行设计域（ODD）必须在感知到雨量或路面湿滑时**提前下调巡航目标车速**的硬物理依据——等到 $45\text{ m}$ 外看见静止障碍再全力踩死刹车，任何算法都改写不了牛顿力学与摩擦极限。

## 五、从规划曲线到底盘指令：前馈加比例-积分速度反馈

常规平顺跟车减速阶段（非抱死 AEB），公开的 [Autoware 纵向 PID 控制器](https://autowarefoundation.github.io/autoware_universe/main/control/autoware_pid_longitudinal_controller/)并非只靠速度误差做滞后修正，而是采用**轨迹前馈加速度 + 速度误差 PID 反馈 + 坡度重力补偿**的复合控制律：

$$a_{\text{cmd}}(t) = a_{\text{ref}}(t) + k_p \left(v_{\text{ref}}(t) - v_{\text{meas}}(t)\right) + k_i \int_0^t \left(v_{\text{ref}}(u) - v_{\text{meas}}(u)\right)\mathrm{d}u + g \sin\theta_{\text{pitch}}$$

- **前馈项 $a_{\text{ref}}(t)$**：直接取自规划器轨迹在该时刻的期望减速度（例如 $-2.5\text{ m/s}^2$），无需等速度出现偏差就主动发力，消除相位滞后；
- **比例反馈项 $k_p e_v$**：设某时刻参考速度 $v_{\text{ref}} = 12.0\text{ m/s}$，实测车速偏快 $v_{\text{meas}} = 13.2\text{ m/s}$，误差 $e_v = -1.2\text{ m/s}$；取 $k_p = 1.0\text{ s}^{-1}$，反馈项立即追加 $-1.2\text{ m/s}^2$ 的减速修正；
- **坡度补偿与抗积分饱和**：在 $\theta_{\text{pitch}} = -3^\circ$ 的下坡路段，重力沿坡面向前的分力使车辆天然产生约 $9.8 \times \sin 3^\circ \approx 0.51\text{ m/s}^2$ 的加速趋势；若执行器已达上限饱和，控制器必须冻结积分项累积（Anti-windup），防止退出饱和后出现严重制动超调。

---

**继续阅读：** [场景 2：路口左转的 $SE(3)$ 刚体变换与速度解算](02-coordinates.md) · [场景课总览](index.md) · [主书第七章](../../book/index.md#chapter-07) · [观测到控制完整算例](../../examples/observation-to-control.md)
