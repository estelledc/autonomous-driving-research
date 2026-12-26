# 018 车体、里程计与地图坐标系：定位修正跳了半米，为什么车没有倒退？

车辆在红灯停止线前已经完全刹停（四轮轮速均为 $0.00\text{ m/s}$）。此时被大货车挡住的路牌露了出来，激光定位/视觉重定位模块突然把自车在全局高精地图中的纵向坐标从 $x_{\text{map}} = 12.00\text{ m}$ 修正到了 $11.50\text{ m}$。如果纵向控制器或目标跟踪器直接拿全局 `map` 坐标在 $\Delta t = 0.10\text{ s}$ 周期上做位置差分算车速，会瞬间得出 $v = \frac{11.50 - 12.00}{0.10} = -5.0\text{ m/s}$ 的“高速倒车”假象，进而刺激纵向 PID 猛踩油门往前冲！

要避免“定位修正跳变撕裂高频反馈控制”，自动驾驶与机器人系统不能只维护一套全局坐标，而必须按 **ROS REP 103 / REP 105** 标准构建各司其职的**树形坐标系链：`map → odom → base_link → sensor`** [1, 2]。

---

## 一、两项根本冲突的需求催生 `map` 与 `odom` 双参考系

为什么不存在一个既**全局绝对无漂移**、又**永远连续无跳变**的单一坐标系？

- **局部运动递推（轮速 + IMU + 视觉/激光里程计）**：在毫秒级时间尺度上连续平滑，没有阶跃跳变，非常适合算瞬时速度、点云帧内运动去畸变（[017](017-motion-distortion.md)）和底层 MPC/PID 轨迹跟踪；但对速度/角速度做时间积分必然累积无界漂移（开出 $2\text{ km}$ 后可能偏出真实道路 $5\text{ m}$）。
- **全局地图对齐（RTK-GNSS、高精地图点云配准、视觉回环）**：没有随里程无界增长的累积误差，能回答“我现在在哪条车道、距前方停止线还有几米”；但卫星信号遮挡恢复或新地标匹配成功的那一瞬间，位姿估计必然发生离散阶跃修正（Jump）。

ROS REP 105 通过将全局参考系拆成 `map` 与 `odom` 两层，把“连续平滑”和“全局无漂移”解耦到两段不同的坐标边上 [1]：

| 坐标系名称 | 原点与轴向约定（REP 103 右手系 [2]） | 核心数学性质 | 谁该消费这个系下的数据？ |
|---|---|---|---|
| **`sensor`** | 各相机（光学系 $Z$ 前 $X$ 右 $Y$ 下）或雷达局部中心 | 原始测量物理发生处，随车身刚性运动 | 传感器底层驱动、标定重投影核验 |
| **`base_link`** | 固连车身（乘用车常取**后轴中心**在地面的投影或后轴中心：$x$ 向前、$y$ 向左、$z$ 向上 FLU） | 自车局部中心；静止障碍物随自车前进而相对坐标不断变化 | 紧急避障（AEB）、近场车体包络碰撞检测、转向几何（单轨模型天然以它为原点） |
| **`odom`** | 车辆上电初始化处固定，局部世界系 | **位姿连续可微、绝不跳变**，但长期存在慢速累积漂移 | 点云去畸变、短时多目标速度跟踪、高频轨迹跟踪控制器（PID / MPC） |
| **`map`** | 地图锚点（如 ENU 站心东-北-天局部切平面原点） | **全局长期无累积漂移**，但在定位重对齐瞬间允许发生不连续跳变 | 全局路由规划、高精地图车道线/红绿灯停止线几何查询 |

---

## 二、变换树矩阵链路与定位跳变解耦算例

```mermaid
flowchart LR
  M["map (全局地图系)"] -- "T_map_odom (定位模块低频更新, 吸收全部修正跳变)" --> O["odom (局部连续里程计系)"]
  O -- "T_odom_base (里程计/IMU 高频平滑积分, 连续无跳变)" --> B["base_link (后轴中心 FLU)"]
  B -- "T_base_sensor (静态标定外参)" --> S["sensor (相机/雷达)"]
```

在标准无环变换树（TF Tree）中，每个子系有且仅有一个父系（如果让里程计和全局定位同时直接发布 `map → base_link`，同一节点有两个父边会发生剧烈振荡冲突）。因此 REP 105 规定 [1]：

1. 里程计模块高频连续发布 $T_{\text{odom}\leftarrow\text{base}}(t) \in SE(3)$；
2. 全局定位模块算出当前车体在地图中的真实估计 $T_{\text{map}\leftarrow\text{base}}(t)$ 后，**不直接覆盖 `odom → base_link`**，而是右乘里程计位姿的逆矩阵，间接发布两参考系原点之间的补偿变换 $T_{\text{map}\leftarrow\text{odom}}(t)$：

    $$T_{\text{map}\leftarrow\text{base}}(t) = T_{\text{map}\leftarrow\text{odom}}(t) \, T_{\text{odom}\leftarrow\text{base}}(t) \implies T_{\text{map}\leftarrow\text{odom}}(t) = T_{\text{map}\leftarrow\text{base}}(t) \, T_{\text{odom}\leftarrow\text{base}}^{-1}(t)$$

3. 任意传感器观测点 $\tilde{\mathbf{p}}_{\text{sensor}}$ 在**同一采样时刻 $t$** 转换到全局地图的完整链式左乘方程为：

    $$\tilde{\mathbf{p}}_{\text{map}}(t) = T_{\text{map}\leftarrow\text{odom}}(t) \, T_{\text{odom}\leftarrow\text{base}}(t) \, T_{\text{base}\leftarrow\text{sensor}} \, \tilde{\mathbf{p}}_{\text{sensor}}(t)$$

### 二维旋转+平移手算算例：重定位同时修正位置与航向

设二维平面位姿记为 $(x, y, \psi)$，齐次矩阵 $T(x,y,\psi) = \begin{bmatrix} \cos\psi & -\sin\psi & x \\ \sin\psi & \cos\psi & y \\ 0 & 0 & 1 \end{bmatrix}$。车辆在停止线前静止不动，里程计累计走过了很长一段弯路后稳定停在 $T_{\text{odom}\leftarrow\text{base}} = (100.0\text{ m},\; 50.0\text{ m},\; 90^\circ)$（即在 `odom` 系朝 $+y$ 轴停稳，矩阵 $R_{\text{ob}} = \begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix}$）：

- **修正前（$t = 10.0\text{ s}$）**：旧的 $T_{\text{map}\leftarrow\text{odom}}$ 为单位阵 $(0, 0, 0^\circ)$，因此系统以为车在 `map` 系中也位于 $(100.0,\; 50.0,\; 90^\circ)$；
- **修正后（$t = 10.1\text{ s}$）**：点云配准高精地图发现里程计此前累积了 $+0.5\text{ m}$ 东向偏差与 $-0.4\text{ m}$ 北向偏差，真实地图位姿应为 $T_{\text{map}\leftarrow\text{base}} = (99.5\text{ m},\; 49.6\text{ m},\; 90^\circ)$。
- **系统如何无冲击吸收这次修正**：
    - `odom` 系下的车体位姿 $T_{\text{odom}\leftarrow\text{base}}$ 保持 $(100.0,\; 50.0,\; 90^\circ)$ **纹丝不动**，底层控制器读取 `odom` 位姿微分得到的自车速度恒为 $\mathbf{0.00\text{ m/s}}$，绝不产生 $-5\text{ m/s}$ 的虚假倒车冲击；
    - 定位模块更新补偿边 $T_{\text{map}\leftarrow\text{odom}} = T_{\text{map}\leftarrow\text{base}} T_{\text{odom}\leftarrow\text{base}}^{-1} = (-0.5\text{ m},\; -0.4\text{ m},\; 0^\circ)$；两者相乘后，全局查询得到的 `map` 位姿立即精确变为 $(99.5,\; 49.6,\; 90^\circ)$。

---

## 三、常见工程踩坑与失效边界

1. **地图目标投回局部系时的二次跳变处理**：虽然 `odom` 里自车自身的速度没有跳变，但高精地图里固定的停止线坐标 $\mathbf{p}_{\text{line}}^{\text{map}}$ 通过更新后的 $T_{\text{map}\leftarrow\text{odom}}^{-1}(t)$ 转换到 `odom`（或 `base_link`）系时，停止线离车头的相对距离确实突然从 $2.0\text{ m}$ 跳到了 $1.6\text{ m}$！因此规划器在重规划新轨迹时，必须以**当前自车实际连续状态为轨迹起点**平滑重新拟合到新目标点的过渡曲线，而不能让控制器瞬间去吃 $0.4\text{ m}$ 的横向/纵向位置阶跃误差。
2. **跨时刻混乘 TF 树矩阵（Timestamp Mismatch in TF Lookup）**：用 $t = 10.00\text{ s}$ 采集的点云 $\mathbf{p}_{\text{sensor}}(10.00)$ 去查 TF 缓冲区时，若错误调用了 `Time(0)`（取最新时刻 $10.15\text{ s}$ 的 $T_{\text{odom}\leftarrow\text{base}}(10.15)$），在自车 $20\text{ m/s}$ 直行或 $30^\circ/\text{s}$ 转弯下，矩阵尺寸完全合法、代码零报错，投到地图上的所有障碍物却全部带着 $3.0\text{ m}$ 拖影偏移。所有动态坐标边查询必须严格绑定传感器原始采样戳 $t_{\text{sample}}$ 做树上内插。
3. **仅改消息头 `frame_id` 字符串不改坐标数值**：把相机光学系输出的目标点 $(X_c, Y_c, Z_c) = (0, 0, 15\text{ m})$ 只把 `header.frame_id` 从 `"camera_optical"` 改成 `"base_link"` 而不左乘外参旋转矩阵，下游规划器会把“正前方 $15\text{ m}$ 的车”读成“车顶正上方 $15\text{ m}$ 高空的悬浮物”（因为 `base_link` 的第 3 维 $z$ 是高度！），从而完全忽略碰撞风险。

---

## 参考来源

- **[1]** Meeussen, W., *ROS REP 105: Coordinate Frames for Mobile Platforms* (`github.com/ros-infrastructure/rep/blob/master/rep-0105.rst`)：`base_link`、`odom`、`map` 坐标系连续性/漂移性质定义、`map → odom → base_link` 树结构与 Frame Authorities 分工。
- **[2]** Foote, T. & Purvis, M., *ROS REP 103: Standard Units of Measure and Coordinate Conventions* (`github.com/ros-infrastructure/rep/blob/master/rep-0103.rst`)：SI 国际单位制、右手 FLU 车体系与 `_optical` 相机光学坐标系轴向规范。

关联阅读：[主书第 3 章](../book/index.md#chapter-03) · [现场 2 路口左转坐标变换](../foundations/business/02-coordinates.md) · [015 内外参标定](015-calibration.md) · [017 点云运动畸变](017-motion-distortion.md) · [返回专题总目录](../catalog.md)
