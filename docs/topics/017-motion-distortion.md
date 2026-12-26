# 017 点云运动畸变：路边笔直的围墙，为什么扫出来弯了半米？

自车在十字路口以 $36\text{ km/h}$（$10\text{ m/s}$）车速、每秒 $30^\circ$ 的偏航角速度左转，车顶 $10\text{ Hz}$ 旋转激光雷达（每转一圈耗时 $\Delta T = 100\text{ ms}$）正在扫描周围建筑物。虽然整帧点云在发送给感知模块时只打了一个帧头时间戳，但帧内第一个点与最后一个点的物理采样时刻足足相差了 $100\text{ ms}$——在这 $0.1\text{ s}$ 里，自车已经向前开了 $1.0\text{ m}$ 并向左转过了 $3.0^\circ$！如果不做逐点补偿就把这几万个点直接堆在同一个局部坐标系里，路边原本笔直的正交墙壁会被拧成弯曲的弧面，甚至同一根电线杆在 $360^\circ$ 首尾交接处会分裂成相距 $1\text{ m}$ 的两根双影杆。

这种因**传感器在一帧扫描周期内自身发生平移和旋转**而引起的几何失真，称为**点云运动畸变（Motion Distortion）**。消除它的过程称为**运动补偿或去畸变（Deskewing / Undistortion）**。

---

## 一、连续时间刚体插值去畸变方程

设一帧点云包含 $N$ 个点，第 $i$ 个点记录了其在采样时刻 $t_i \in [t_0, t_e]$ 相对于**当时传感器瞬时坐标系 $S(t_i)$** 的局部三维坐标 $\mathbf{p}_{S(t_i)}$。选定该帧的公共参考时刻 $t_{\text{ref}}$（工程上常选帧结束时刻 $t_e$ 以减小结果年龄，或选与前视相机曝光对齐的时刻）。

记 $T_{WS}(t) \in SE(3)$ 为时刻 $t$ 传感器坐标系到局部连续里程计/世界系 $W$（通常使用平滑无跳变的 `odom` 系，严禁使用会跳变的 `map` 系！）的刚体位姿矩阵。对于**在地面上静止不动**的物理表面点，其世界坐标恒为 $\mathbf{p}_W = T_{WS}(t_i)\tilde{\mathbf{p}}_{S(t_i)}$（波浪号表齐次坐标 $[\mathbf{p}^T, 1]^T$）；将其重新投回参考时刻 $t_{\text{ref}}$ 的传感器坐标系 $S(t_{\text{ref}})$，即得到标准去畸变变换式：

$$\tilde{\mathbf{p}}_{S(t_{\text{ref}})} = T_{WS}^{-1}(t_{\text{ref}}) \, T_{WS}(t_i) \, \tilde{\mathbf{p}}_{S(t_i)} = T_{S(t_{\text{ref}}) \leftarrow S(t_i)} \, \tilde{\mathbf{p}}_{S(t_i)}$$

注意两点关键数学性质：

1. **只依赖区间内的相对运动，无需全局绝对定位**：$T_{S(t_{\text{ref}}) \leftarrow S(t_i)} = T_{WS}^{-1}(t_{\text{ref}}) T_{WS}(t_i)$ 只取决于 $[t_0, t_e]$ 这 $50\text{–}100\text{ ms}$ 内的高频自车相对平移与相对旋转！工程上（如 Autoware `distortion_corrector` [1]）直接使用高频轮速计线速度 $\mathbf{v}(t)$ 与 IMU 三轴角速度 $\boldsymbol{\omega}(t)$（通常 $100\text{–}1000\text{ Hz}$）在帧内做高频积分或球面线性插值（SLERP / $SO(3)$ 指数映射 $\Delta R = \exp([\boldsymbol{\omega}\delta t]_\times)$），在几毫秒内即可完成数万点的逐点矩阵变换。
2. **矩阵乘法顺序不可颠倒，更不能给全帧统一加常数位移**：因为存在旋转 $\Delta R(t_i)$，距离车体 $50\text{ m}$ 的点由 $3^\circ$ 偏航角速度引起的横向位移远大于 $5\text{ m}$ 处的点。

```mermaid
flowchart LR
  P["原始点云 [x_i, y_i, z_i, Δt_i]<br/>各点处于不同瞬时系 S(t_i)"] --> I["按 t_i 对齐高频 IMU 角速度 ω(t)<br/>与车辆里程计线速度 v(t)"]
  I --> T["积分求解相对位姿 T_{S(t_ref) ← S(t_i)}<br/>(2D 平面 x,yaw 或 3D 全六自由度)"]
  T --> U["逐点刚体变换还原至 S(t_ref)<br/>同步选择是否重算球坐标 (range, azimuth)"]
```

---

## 二、手算算例：转弯扫描时静态墙点的平移+旋转复合失真

考虑二维平面（$x$ 向前、$y$ 向左），设激光雷达与车体参考中心重合，单圈扫描耗时 $\Delta T = 0.10\text{ s}$（$t_0 = 0.00\text{ s}$ 为帧起始，$t_e = 0.10\text{ s}$ 为帧结束）。自车在扫描期间以线速度 $v = 10.0\text{ m/s}$、逆时针（左转）偏航角速度 $\omega = 0.50\text{ rad/s}$（约 $28.65^\circ/\text{s}$）运动。

为看清畸变幅度，取小时间近似下 $t_0 \to t_e$ 期间自车相对 $t_0$ 系的位移与转角：$\Delta\psi = \omega \Delta T = 0.05\text{ rad}$（$\approx 2.865^\circ$，$\cos\Delta\psi \approx 0.99875,\; \sin\Delta\psi \approx 0.04998$），圆弧位移 $\Delta x = \frac{v}{\omega}\sin\Delta\psi \approx 0.9996\text{ m}$，$\Delta y = \frac{v}{\omega}(1 - \cos\Delta\psi) \approx 0.0250\text{ m}$。即 $t_e$ 时刻车体在 $t_0$ 系下的位姿为 $(\Delta x, \Delta y, \Delta\psi) \approx (1.000\text{ m},\; 0.025\text{ m},\; 0.05\text{ rad})$。

假设车头正前方在 $t_0$ 时刻距离 $30.0\text{ m}$ 处立着一根静止细柱（其在 $t_0$ 系下的真实坐标为 $\mathbf{p}_{S(t_0)}^{\text{true}} = [30.000,\; 0.000]^T\text{ m}$）。由于 $360^\circ$ 旋转雷达在 $t_0$ 刚扫过正前方采到该柱左缘，转完一整圈在 $t_e = 0.10\text{ s}$ 又扫回正前方附近采到该柱右缘：

1. **$t_e$ 时刻雷达实际测到的局部坐标 $\mathbf{p}_{S(t_e)}$**：将静止点 $[30.000, 0.000]^T$ 变换到 $t_e$ 车体系 $\mathbf{p}_{S(t_e)} = R^T(\Delta\psi)(\mathbf{p}_{S(t_0)}^{\text{true}} - [\Delta x, \Delta y]^T)$：

    $$\mathbf{p}_{S(t_0)}^{\text{true}} - \Delta\mathbf{t} = \begin{bmatrix} 29.000 \\ -0.025 \end{bmatrix}, \quad \mathbf{p}_{S(t_e)} = \begin{bmatrix} 0.99875 & 0.04998 \\ -0.04998 & 0.99875 \end{bmatrix} \begin{bmatrix} 29.000 \\ -0.025 \end{bmatrix} \approx \begin{bmatrix} \mathbf{28.963\text{ m}} \\ \mathbf{-1.474\text{ m}} \end{bmatrix}$$

2. **不做去畸变直接拼帧的灾难后果**：如果直接把 $t_0$ 测到的 $[30.000, 0.000]^T$ 和 $t_e$ 测到的 $[28.963, -1.474]^T$ 当成同一坐标系下的点叠在一起，**同一根静止立柱在单帧点云里分裂成了纵向相差 $1.04\text{ m}$、横向错开高达 $1.47\text{ m}$ 的两个假目标**（两点欧氏错位 $\sqrt{1.037^2 + 1.474^2} \approx \mathbf{1.80\text{ m}}$）！
3. **统一到哪一参考时刻都是自洽的**：
    - 若选 $t_{\text{ref}} = t_0$，去畸变将 $\mathbf{p}_{S(t_e)}$ 左乘 $T_{S(t_0)\leftarrow S(t_e)}$ 精准还原回 $[30.000, 0.000]^T\text{ m}$；
    - 若选 $t_{\text{ref}} = t_e$（推荐：无需下游规划再从 $t_0$ 额外多外推 $100\text{ ms}$ 自车位移），去畸变将早期点 $\mathbf{p}_{S(t_0)}$ 左乘 $T_{S(t_e)\leftarrow S(t_0)}$ 统一移到 $[28.963, -1.474]^T\text{ m}$。两种选择下首尾两点完全重合，墙面恢复笔直，关键是输出点云的消息头 `header.stamp` **必须严格写为所选的 $t_{\text{ref}}$**！

---

## 三、三大真实失效边界与工程细节

1. **自车去畸变消除不了动态他车的运动形变（切勿误判为去畸变故障）**：去畸变公式依赖的核心前提是“被测点在地面世界系静止（$\dot{\mathbf{p}}_W = \mathbf{0}$）”。假设路边墙修得笔直，但迎面以 $20\text{ m/s}$ 驶来的旁车在激光束扫过其车身的 $15\text{ ms}$ 窗口内自己向前移动了 $0.30\text{ m}$——扣除自车运动后，迎面来车的点云框在纵向上会被**物理压缩 $0.30\text{ m}$**（同向超越自车的车则会被拉长，横穿行人的腿部点云仍会有迈步拖影）。消除动态目标畸变必须等目标检测/场景流估计出目标自身速度 $\mathbf{v}_{\text{obj}}$ 后做二次目标级补偿。
2. **过减速带与急刹点头时 2D 平面补偿失效**：Autoware `distortion_corrector` 提供 2D 模式（仅用纵向速度 $v_x$ 与偏航角速度 $\omega_z$，算力极省）和 3D 模式（使用完整三轴线速度与三轴 IMU 角速度）[1]。当车辆紧急制动前倾（俯仰角速度 $\omega_y$ 达 $10^\circ/\text{s}$）或压过减速带颠簸时，仅 $1^\circ$ 的帧内俯仰变化就会让 $60\text{ m}$ 处的路面激光线在高度 $z$ 方向上下翘曲 $60 \times \tan 1^\circ \approx \mathbf{1.05\text{ m}}$，使远处平整路面被地面分割算法误检为一堵 $1\text{ m}$ 高的横墙！此时必须开启 3D IMU 全姿态去畸变。
3. **修改 `(x, y, z)` 后附属球坐标字段的语义撕裂**：很多底层激光点云格式同时存有笛卡尔坐标 `(x, y, z)` 和原始硬件球坐标 `(distance, azimuth)`。一旦去畸变移动了 `(x, y, z)` 却未同步重算球坐标（或重算了方位角导致原本单调递增的扫描线束角序错乱，Autoware `update_azimuth_and_distance` 文档专门警示了高分辨率雷达光束顺序翻转风险 [1]），下游依赖极坐标柱状投影（Range Image）的网络就会读到自相矛盾的几何输入。

---

## 参考来源

- **[1]** Autoware Universe Documentation, *Pointcloud Preprocessor — Distortion Corrector* (`autoware_pointcloud_preprocessor/docs/distortion-corrector/`)：2D/3D 线速度与 IMU 角速度逐点去畸变算法、传感器系/车体系输入约束、`update_azimuth_and_distance` 字段语义一致性及 Known Limits。

关联阅读：[012 激光雷达采样](012-lidar.md) · [016 时间同步](016-time-sync.md) · [018 车体与里程计坐标系](018-coordinate-frames.md) · [029 点云场景流](029-scene-flow.md) · [返回专题总目录](../catalog.md)
