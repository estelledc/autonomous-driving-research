# 019 不确定性与协方差：只传位置坐标 `(x, y)`，下游规划丢掉了什么？

自车在宽 $3.5\text{ m}$ 的施工窄道内行驶，车宽 $1.9\text{ m}$，感知模块报告右侧车道线外 $0.25\text{ m}$ 处立着一排水泥墩中心点。单看中心坐标，车身右侧离水泥墩还有净空，似乎可以原速贴边冲过去。但此时存在两种完全不同的定位状态：状态甲（开阔路段 RTK 固定解）的定位误差云是一颗半径几厘米的圆点；状态乙（长隧道内仅靠车道线与里程计推算）的纵向误差高达 $2.0\text{ m}$，横向误差只有 $0.15\text{ m}$；状态丙（大雨车道线模糊）的横向标准差涨到了 $0.60\text{ m}$。如果接口只传均值点 $(x, y)$ 而不传**误差散多开、往哪个方向散**，规划器在状态乙会因为纵向大方差被笼统报成“总定位误差大”而冤枉停死，在状态丙则会迎着 $0.60\text{ m}$ 的横向不确定性直接撞上水泥墩。

刻画多维估计不确定性的标准数学工具，就是**协方差矩阵（Covariance Matrix）**及其在坐标变换下的传播方程 [1, 2]。

---

## 一、协方差矩阵各元素的物理量纲与相关性几何

设待估状态向量为 $\mathbf{x} \in \mathbb{R}^n$，真实状态均值为 $\boldsymbol{\mu} = \mathbb{E}[\mathbf{x}]$，误差向量 $\mathbf{e} = \mathbf{x} - \boldsymbol{\mu}$，则协方差矩阵定义为 [1]：

$$P = \mathbb{E}\!\left[(\mathbf{x} - \boldsymbol{\mu})(\mathbf{x} - \boldsymbol{\mu})^T\right] \in \mathbb{R}^{n \times n}$$

$P$ 是对称半正定矩阵（$P = P^T,\; \mathbf{v}^T P \mathbf{v} \ge 0$）。以二维平面位置 $\mathbf{x} = [x, y]^T$（单位：$\text{m}$）为例：

$$P = \begin{bmatrix} \sigma_x^2 & \sigma_{xy} \\ \sigma_{xy} & \sigma_y^2 \end{bmatrix} = \begin{bmatrix} \sigma_x^2 & \rho \sigma_x \sigma_y \\ \rho \sigma_x \sigma_y & \sigma_y^2 \end{bmatrix}\quad (\text{所有元素单位均为 } \mathbf{m^2}\text{，绝非 }\text{m}！)$$

- **对角线元素（方差 $\sigma_x^2, \sigma_y^2$）**：各轴标准差的**平方**。若状态向量同时包含位置与速度 $[x, v_x]^T$，则对角线单位分别为 $\text{m}^2$ 和 $\text{m}^2/\text{s}^2$，非对角交叉项单位为 $\text{m}^2/\text{s}$。在 ROS 2 标准消息 `geometry_msgs/PoseWithCovariance` 中，位姿协方差定义为按行展平的 $6\times 6$ 数组（共 $36$ 个 `float64`，依次对应 $(x, y, z, \text{roll}, \text{pitch}, \text{yaw})$，角度方差单位为 $\text{rad}^2$）[3]。
- **非对角交叉项（协方差 $\sigma_{xy} = \rho\sigma_x\sigma_y$，$\rho \in [-1, 1]$）**：决定了误差椭圆是否发生**斜向倾斜**。例如比较两张对角线完全相同的协方差矩阵：

    $$P_A = \begin{bmatrix} 4.0 & 0.0 \\ 0.0 & 1.0 \end{bmatrix}\text{ m}^2, \qquad P_B = \begin{bmatrix} 4.0 & 1.5 \\ 1.5 & 1.0 \end{bmatrix}\text{ m}^2$$

    两者的 $x$ 标准差都是 $2.0\text{ m}$、$y$ 标准差都是 $1.0\text{ m}$；但如果车道恰好沿右前 $45^\circ$ 斜向延伸（法向单位向量 $\mathbf{n} = \frac{1}{\sqrt{2}}[1, 1]^T$），沿该方向投影的方差 $\sigma_{\mathbf{n}}^2 = \mathbf{n}^T P \mathbf{n}$ 分别为：

    $$\sigma_{\mathbf{n}, A}^2 = \frac{4.0 + 1.0 + 0}{2} = \mathbf{2.50\text{ m}^2}, \qquad \sigma_{\mathbf{n}, B}^2 = \frac{4.0 + 1.0 + 2 \times 1.5}{2} = \mathbf{4.00\text{ m}^2}$$

    只读对角线方差而丢掉非对角项 $1.5$，会把斜向车道边界上的真实误差方差低估近 $40\%$！

### 极易踩坑的统计事实：二维高斯 $1\sigma$ 椭圆只包住 $39.3\%$，不是 $68.3\%$！

在一维正态分布中，$[\mu - \sigma, \mu + \sigma]$ 覆盖约 $68.27\%$ 的概率。但在二维联合正态分布中，马氏距离平方 $d_M^2 = (\mathbf{x}-\boldsymbol{\mu})^T P^{-1}(\mathbf{x}-\boldsymbol{\mu})$ 服从**自由度为 2 的卡方分布 $\chi^2_2$**（累积分布函数为 $F(c) = 1 - e^{-c/2}$）！因此等概率误差椭圆 $(\mathbf{x}-\boldsymbol{\mu})^T P^{-1}(\mathbf{x}-\boldsymbol{\mu}) \le c$ 的半轴长是特征值开方 $\sqrt{\lambda_i}$ 的 $\sqrt{c}$ 倍：

| 马氏阈值 $c$（放大倍数 $\sqrt{c}$） | 二维位置覆盖概率 $1 - e^{-c/2}$ | 规划安全包络外扩意义 |
|---|---|---|
| $c = 1.00$（即 **$1\sigma$ 椭圆**，$\sqrt{c} = 1.00$） | $1 - e^{-0.5} \approx \mathbf{39.35\%}$ | **超六成概率落在 $1\sigma$ 椭圆外**！绝不能拿 $1\sigma$ 当安全边界 |
| $c = 5.991$（$\sqrt{c} \approx \mathbf{2.448\,\sigma}$） | **$95.0\%$** | 常规跟踪关联门控阈值 |
| $c = 9.210$（$\sqrt{c} \approx \mathbf{3.035\,\sigma}$） | **$99.0\%$** | 风险受限避障缓冲区常用低阶近似界 |

---

## 二、坐标旋转与非线性观测的雅可比协方差传播

```mermaid
flowchart LR
  S["传感器极坐标测量 (r, θ)<br/>对角协方差 P_{r,θ} = diag(σ_r², σ_θ²)"] --> J["非线性变换 g(r,θ) = [r cosθ, r sinθ]^T<br/>求局部雅可比矩阵 J = ∂g / ∂(r,θ)"]
  J --> C["传感器笛卡尔协方差<br/>P_S ≈ J P_{r,θ} J^T (远处退化为横向扁椭圆)"]
  C --> R["车体/地图刚体旋转 R_WS<br/>P_W = R_WS P_S R_WS^T (叠加自车航向误差 J_ego P_ego J_ego^T)"]
```

1. **刚体变换下的旋转共轭公式**：若将点从车体系（沿车头纵向 $x$ 方差 $4.0\text{ m}^2$、横向 $y$ 方差 $0.04\text{ m}^2$，即 $P_{\text{body}} = \text{diag}(4.0, 0.04)$）经确定性旋转 $R$ 与平移 $\mathbf{t}$ 转到地图系 $\mathbf{p}_{\text{map}} = R \mathbf{p}_{\text{body}} + \mathbf{t}$，常数平移 $\mathbf{t}$ 不产生随机波动，协方差严格按二次型变换 [2]：

    $$P_{\text{map}} = R \, P_{\text{body}} \, R^T$$

    当车辆左转 $90^\circ$（$R = \begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix}$）朝向地图正北时，代入即得 $P_{\text{map}} = \text{diag}(0.04, 4.0)$——原本车体纵向的大不确定性准确旋转成了地图南北向的大不确定性！若代码只把位置点乘了 $R$ 却忘了对 $P$ 做 $R P R^T$，地图规划器就会把东西向车道宽度的不确定性误读成 $2.0\text{ m}$，把南北向误读成 $0.2\text{ m}$，刚好全搞反。
2. **非线性极坐标转直角坐标的雅可比手算算例**：雷达在极坐标下测得距离 $r$ 与方位角 $\theta$，误差独立：$P_{r,\theta} = \begin{bmatrix} \sigma_r^2 & 0 \\ 0 & \sigma_\theta^2 \end{bmatrix}$。转换到直角坐标 $\mathbf{p} = [r\cos\theta,\; r\sin\theta]^T$，其一阶雅可比矩阵为：

    $$J = \frac{\partial (x, y)}{\partial (r, \theta)} = \begin{bmatrix} \cos\theta & -r\sin\theta \\ \sin\theta & r\cos\theta \end{bmatrix} \implies P_{xy} \approx J P_{r,\theta} J^T$$

    令目标位于斜前方 $r = 80\text{ m}$、$\theta = 30^\circ$，毫米波雷达测距极准 $\sigma_r = 0.20\text{ m}$（$\sigma_r^2 = 0.04\text{ m}^2$），但测角较粗 $\sigma_\theta = 2.0^\circ \approx 0.0349\text{ rad}$（$\sigma_\theta^2 \approx 1.218\times 10^{-3}\text{ rad}^2$，故横向弧长标准差 $r\sigma_\theta \approx 2.793\text{ m}$，$r^2\sigma_\theta^2 \approx 7.80\text{ m}^2$）：

    $$J = \begin{bmatrix} 0.866 & -40.0 \\ 0.500 & 69.28 \end{bmatrix} \implies P_{xy} \approx \begin{bmatrix} 0.866^2(0.04) + 40^2(0.001218) & 0.866(0.5)(0.04) - 40(69.28)(0.001218) \\ \text{sym} & 0.5^2(0.04) + 69.28^2(0.001218) \end{bmatrix} \approx \begin{bmatrix} \mathbf{1.98} & \mathbf{-3.36} \\ \mathbf{-3.36} & \mathbf{5.86} \end{bmatrix}\text{ m}^2$$

    原本在极坐标里对角独立的测量，转到直角坐标后立即产生了高达 **$-3.36\text{ m}^2$ 的强负相关非对角项**，精准刻画出垂直于 $30^\circ$ 视线方向的扁平误差带！

---

## 三、协方差矩阵盖不住的两大失效边界

1. **小方差 $\neq$ 小误差（系统偏差 Bias 与均方误差分解）**：设真实误差 $\mathbf{e} = \mathbf{b} + \tilde{\mathbf{e}}$，其中 $\mathbf{b} = \mathbb{E}[\mathbf{e}]$ 为非零系统偏差（如 GNSS 城市峡谷非视距单侧反射偏置 $+3.0\text{ m}$，或外参标定偏了 $1^\circ$），$\tilde{\mathbf{e}}$ 为零均值随机噪声。总均方误差矩阵严格分解为：

    $$\mathbb{E}[\mathbf{e}\mathbf{e}^T] = P + \mathbf{b}\mathbf{b}^T$$

    滤波器内部递推的协方差 $P$ 只度量随机抖动 $\tilde{\mathbf{e}}$，甚至可能收敛到 $\sigma = 0.05\text{ m}$ 显得极其“自信”，却对 $3.0\text{ m}$ 的系统偏置 $\mathbf{b}$ 毫无察觉（详见 [040 定位完整性](040-localization-integrity.md)）。
2. **多峰离散分叉不能用单个高斯椭圆强行拟合**：当观测证据无法区分自车（或前车）究竟在左转车道（$y = +1.75\text{ m}$）还是直行车道（$y = -1.75\text{ m}$）时，真实后验是双峰分布。若强行捏合成一个均值在车道线正中央 $y = 0$、横向方差很大的单高斯分布，下游规划器按均值点行驶就会正好骑在实线分道护栏上。离散拓扑或意图不确定性必须用多假设混合分布（GMM / 粒子簇 / 多模态轨迹）显式保留。

---

## 参考来源

- **[1]** NIST/SEMATECH *e-Handbook of Statistical Methods*, §6.5.4.1 *Mean Vector and Covariance Matrix* (`itl.nist.gov/div898/handbook/pmc/section5/pmc541.htm`)：多维均值向量与协方差矩阵统计定义。
- **[2]** NIST/SEMATECH *e-Handbook of Statistical Methods*, §2.5.5 *Propagation of Error Considerations* (`itl.nist.gov/div898/handbook/mpc/section5/mpc55.htm`)：多变量雅可比误差传播与相关项修正。
- **[3]** ROS 2 `common_interfaces`, `geometry_msgs/msg/PoseWithCovariance.msg` (`github.com/ros2/common_interfaces`)：六自由度刚体位姿 $6\times 6$ 协方差矩阵存储布局约定。

关联阅读：[现场 3 行人跟踪估计](../foundations/business/03-estimation.md) · [014 多传感器融合](014-sensor-fusion.md) · [034 卡尔曼滤波](034-kalman-filter.md) · [040 定位完整性](040-localization-integrity.md) · [返回专题总目录](../catalog.md)
