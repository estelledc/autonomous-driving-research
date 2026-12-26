# 013 毫米波雷达：单帧就能直接测速，为什么却看不见正前方横穿的车速？

十字路口自车静止等待，一辆轿车以 $54\text{ km/h}$（$15\text{ m/s}$）从左向右横穿路口。当它经过车头 $77\text{ GHz}$ 毫米波雷达正前方光轴（方位角 $\theta = 0^\circ$）的那一瞬间，雷达报出的多普勒速度读数恰好为 **$0.0\text{ m/s}$**！相反，当自车以 $15\text{ m/s}$ 在空无一人的直路上正常行驶时，路边一排静止金属护栏在雷达原始点云里却全部带着 $-15\text{ m/s}$ 左右的剧烈接近速度。如果感知模块简单用“多普勒速度 $|v_r| < 0.2\text{ m/s}$ 滤除静态背景杂波”，横穿路口的移动车辆在正前方瞬间就会被当成静止井盖直接删掉。

要用好车载毫米波雷达（4D 成像雷达与传统 3D 雷达），必须从信号处理底层把 **FMCW 差频测距、跨 Chirp 多普勒相位测速及其混叠模糊上限、径向投影几何，以及金属护栏多径鬼影** 彻底算清楚。

---

## 一、FMCW 调频连续波测距与多普勒测速公式推演

车载 $77\text{ GHz}$ 雷达（载频 $f_c \approx 77\times 10^9\text{ Hz}$，电磁波波长 $\lambda = \frac{c}{f_c} \approx 3.896\text{ mm} \approx 3.9\text{ mm}$）普遍采用**线性调频连续波（FMCW）**体制 [1, 2]。一个发射帧（Frame）由 $N_c$ 个等间隔脉冲扫频信号（Chirp）组成，单个 Chirp 在持续时间 $T_c$ 内频率以斜率 $S = \frac{B}{T_c}$ 线性扫过带宽 $B$：

```mermaid
flowchart LR
  T["发射 N_c 个线性扫频 Chirp<br/>载频 77GHz, 带宽 B, 斜率 S=B/T_c"] --> M["混频器 (Mixer) + 低通滤波<br/>提取中频拍频信号 IF(t)"]
  M --> F1["1D Range-FFT (单个 Chirp 内快时间维)<br/>拍频 f_b = 2SR/c → 解算距离 R"]
  F1 --> F2["2D Doppler-FFT (跨 N_c 个 Chirp 慢时间维)<br/>相位差 Δφ = 4π v_r T_c / λ → 解算径向速度 v_r"]
  F2 --> F3["3D Angle-FFT / MUSIC (MIMO 虚拟天线阵列维)<br/>阵元相位差 Δψ = 2π d sinθ / λ → 方位/俯仰角"]
```

### 1. 快时间维差频（Beat Frequency）测距与距离分辨率

距离为 $R$ 的目标反射回波滞后 $\tau = \frac{2R}{c}$ 到达接收机，与当前正在发射的本地 Chirp 混频后，二者瞬时频率差（拍频 $f_b$，忽略微小多普勒频移耦合项时）恒为 $f_b = S \tau$ [1]：

$$f_b = S \cdot \frac{2R}{c} \implies R = \frac{c \cdot f_b}{2 S}$$

在时长 $T_c$ 的单个 Chirp 上做傅里叶变换（Range-FFT），能够区分开两个相邻目标峰的最小频率间隔为 $\Delta f_b = \frac{1}{T_c}$。代入上式且注意 $S T_c = B$，即推导出**距离分辨率仅由扫频带宽 $B$ 决定**：

$$\Delta R = \frac{c}{2 S T_c} = \frac{c}{2 B}$$

### 2. 慢时间维跨 Chirp 相位测速与最大不模糊速度上限

两个间隔 $T_c$（或脉冲重复间隔 $T_{\text{PRI}}$）的相邻 Chirp 之间，若目标以径向相对速度 $v_r$（远离为正、接近为负，或按设备符号约定）移动了微小距离 $\Delta R = v_r T_c$，双程光程变化 $2 v_r T_c$ 虽不足以跨过一个距离分辨单元，却会在 $3.9\text{ mm}$ 短波长上引起显著的回波相位旋转 [1, 2]：

$$\Delta\phi = \frac{2\pi}{\lambda} (2 v_r T_c) = \frac{4\pi v_r T_c}{\lambda} \implies v_r = \frac{\lambda \Delta\phi}{4\pi T_c}$$

- **最大不模糊速度 $v_{r,\max}$（相位混叠边界）**：由于复数相位主值被限制在 $|\Delta\phi| < \pi$ 内（超过 $\pm\pi$ 会绕回 $-\pi$，把高速接近误判为高速远离！），令 $|\Delta\phi| = \pi$ 得单周期不模糊测速上限：

    $$v_{r,\max} = \frac{\lambda}{4 T_c}$$

- **速度分辨率 $\Delta v_r$**：对整帧 $N_c$ 个 Chirp 做 Doppler-FFT（总相干观测时长 $T_f = N_c T_c$，最小可分相位步进 $\frac{2\pi}{N_c}$），速度分辨率为：

    $$\Delta v_r = \frac{\lambda}{2 N_c T_c} = \frac{\lambda}{2 T_f}$$

### 数值算例：一套典型 $77\text{ GHz}$ 车载 Chirp 参数的全部物理指标

设某前向中距雷达配置：载频 $77\text{ GHz}$（$\lambda = 3.9\text{ mm}$），扫频带宽 $B = 750\text{ MHz} = 7.5\times 10^8\text{ Hz}$，单 Chirp 周期 $T_c = 40\;\mu\text{s} = 4.0\times 10^{-5}\text{ s}$（斜率 $S = B/T_c = 18.75\text{ MHz}/\mu\text{s}$），每帧发射 $N_c = 128$ 个 Chirp（帧有效观测时长 $T_f = 5.12\text{ ms}$）：

1. **$R = 40\text{ m}$ 处的回波中频拍频**：$f_b = \frac{2 \times 1.875\times 10^{13} \times 40}{3\times 10^8} = 5.0\text{ MHz}$（仅需数兆赫兹 ADC 采样即可解算，无需像激光雷达那样用皮秒级 TDC 直接计时 $267\text{ ns}$！）；
2. **距离分辨率**：$\Delta R = \frac{3\times 10^8}{2 \times 7.5\times 10^8} = \mathbf{0.20\text{ m}}$（若近距角雷达把带宽扩到 $B = 3\text{ GHz}$，距离分辨率即提升至 $0.05\text{ m}$）；
3. **最大不模糊径向速度**：$v_{r,\max} = \frac{3.9\times 10^{-3}}{4 \times 4.0\times 10^{-5}} \approx \mathbf{24.38\text{ m/s}}\;(\approx 87.8\text{ km/h})$——高速公路上对向来车或高速追近相对速度一旦达到 $+30\text{ m/s}$，原始相位 $\Delta\phi = 1.23\pi$ 会混叠回 $-0.77\pi$，必须通过交错双间隔 $T_{c1}/T_{c2}$ 中国剩余定理解模糊才能恢复真实高速！
4. **速度分辨率**：$\Delta v_r = \frac{3.9\times 10^{-3}}{2 \times 128 \times 4.0\times 10^{-5}} \approx \mathbf{0.38\text{ m/s}}$（若拉长帧观测至 $T_f = 25\text{ ms}$，可精细到 $0.078\text{ m/s} \approx 0.28\text{ km/h}$）。

---

## 二、径向速度几何投影与自车运动补偿

理解了 $\Delta\phi$ 只测量雷达与散射点连线方向的距离变化率，开头两个反常现象就有了严格的向量方程。设散射点相对于雷达位置单位视线向量为 $\hat{\mathbf{u}}(\theta) = [\cos\theta, \sin\theta]^T$，目标在固定地面系下的二维真实速度向量为 $\mathbf{v}_{\text{obj}}$，雷达随自车在地面系下的瞬时速度（含车身角速度 $\omega_{\text{ego}}$ 在安装杆臂处的线速度）为 $\mathbf{v}_{\text{sensor}}$，则雷达测得的标量径向速度为 [3]：

$$v_r = (\mathbf{v}_{\text{obj}} - \mathbf{v}_{\text{sensor}}) \cdot \hat{\mathbf{u}}(\theta)$$

1. **静态环境补偿判据**：若路边护栏在地面系静止（$\mathbf{v}_{\text{obj}} = \mathbf{0}$），自车以 $v_{\text{ego}} = 15\text{ m/s}$ 直行，方位角 $\theta$ 处静止护栏的理论径向速度严格满足余弦曲线 $v_r^{\text{static}}(\theta) = -v_{\text{ego}} \cos\theta$（正前方 $\theta = 0^\circ$ 为 $-15\text{ m/s}$，斜前方 $\theta = 30^\circ$ 为 $-12.99\text{ m/s}$）。工程上把实测 $v_r$ 扣除 $-v_{\text{ego}}\cos\theta$ 后的**补偿径向速度** $v_r^{\text{comp}} = v_r + v_{\text{ego}}\cos\theta = \mathbf{v}_{\text{obj}} \cdot \hat{\mathbf{u}}(\theta)$ 才用来检验目标相对于地面是否运动。
2. **切向速度盲区（不可单点恢复二维速度）**：当路口横穿轿车位于正前方 $\theta = 0^\circ$（$\hat{\mathbf{u}} = [1, 0]^T$）且横向速度 $\mathbf{v}_{\text{obj}} = [0, -15\text{ m/s}]^T$ 时，内积 $\mathbf{v}_{\text{obj}} \cdot \hat{\mathbf{u}} = 0$！单个雷达点完全丢失了垂直于视线的切向速度分量 $v_t$。只有：① 同一刚体车身宽大、车头与车尾不同散射点张开不同方位角 $\theta_1 \neq \theta_2$ 联立方程，或 ② 跨帧位置跟踪（如 RadarNet 结合点云几何框朝向约束与多普勒注意力的后期速度融合 [3]），才能还原完整二维速度向量。

---

## 三、角度分辨率短板与多径/井盖误检边界

1. **角分辨率与高程盲区（为什么传统 3D 雷达怕静止横跨大车与龙门架）**：天线阵列方位角分辨率 $\Delta\theta \approx \frac{\lambda}{N_{\text{virtual}} d \cos\theta}$。传统 $3\text{TX}\times 4\text{RX} = 12$ 虚拟通道雷达水平角分辨率仅 $10^\circ\text{–}15^\circ$（$80\text{ m}$ 处横向混叠宽度达 $14\text{–}20\text{ m}$，分不开相邻两条车道并排同速行驶的车），且几乎没有垂直俯仰角（Elevation）分辨力——无法区分前方 $60\text{ m}$ 处头顶 $5\text{ m}$ 高的金属交通龙门架/天桥与路面上停死的事故白色货车！这也是传统 L2 ACC 为了不在每个过街天桥下幽灵急刹而被迫忽略纯静态雷达回波、进而撞上横向侧翻静止货车的经典工程死穴。新一代 **4D 成像毫米波雷达**通过级联芯片扩充至数十至上百个虚拟 MIMO 通道，将水平/俯仰角分辨率推进到 $1^\circ\text{–}2^\circ$ 量级，才开始具备区分龙门架与路障的三维点云能力。
2. **金属护栏镜面多径鬼影（Multipath Ghost）**：$3.9\text{ mm}$ 电磁波在隧道壁、波形钢护栏和底盘与地面之间极易发生镜面反射（“雷达 $\to$ 左侧铁护栏 $\to$ 前车侧面 $\to$ 护栏 $\to$ 雷达”）。由于折线总路程更长且最后一段从护栏方向射入天线，算法按“直线往返”解算时，会在**护栏外侧空地上凭空造出一个与前车同速移动的镜像鬼影车**，必须在多帧跟踪与视觉/激光自由空间交叉核验中剔除。

---

## 参考来源

- **[1]** Texas Instruments, *The Fundamentals of Millimeter Wave Radar Sensors* (`spyy005a`, Rev. A, 2020), pp. 3–6：FMCW 混频拍频测距、跨 Chirp 多普勒相位测速与多目标 FFT 处理链。
- **[2]** Texas Instruments, *Programming Chirp Parameters in TI Radar Devices* (`swra553a`, Rev. A, 2020), §2.1–2.3：距离分辨率 $\frac{c}{2B}$、最大不模糊速度 $\frac{\lambda}{4T_c}$、速度分辨率与 MIMO 角度分辨率耦合设计。
- **[3]** Yang, B., Guo, R., Liang, M., Casas, S., & Urtasun, R., *RadarNet: Exploiting Radar for Robust Perception of Dynamic Objects*, ECCV 2020：径向速度视线投影几何约束与激光-毫米波早/晚期动态速度融合。

关联阅读：[012 激光雷达](012-lidar.md) · [014 多传感器融合](014-sensor-fusion.md) · [023 多目标跟踪](023-tracking.md) · [返回专题总目录](../catalog.md)
