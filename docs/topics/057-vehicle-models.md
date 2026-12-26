# 057 车辆模型：运动学与动力学的边界

低速在停车场以 $2\text{ m/s}$ 泊车时，把等效前轮转角打到 $10^\circ$，轴距 $2.8\text{ m}$ 的轿车就会乖乖沿着半径 $15.88\text{ m}$ 的几何圆弧走；但如果保持同样的 $10^\circ$ 前轮转角，把车速提到 $20\text{ m/s}$（$72\text{ km/h}$），维持该圆弧所需的向心加速度高达 $v^2 / R = 400 / 15.88 \approx \mathbf{25.2\text{ m/s}^2 \approx 2.57g}$——而普通干燥沥青路面橡胶轮胎所能提供的极限侧向附着力最多只有 $0.8\text{–}1.0g$（雨雪路面甚至跌至 $0.2\text{–}0.4g$），车辆早已严重推头侧滑冲出弯外。

运动学模型（Kinematic Model）只算“假定轮胎零侧滑时的刚体几何滚动关系”；动力学模型（Dynamic Model）则从牛顿—欧拉方程出发，引入整车质量、偏航转动惯量与**轮胎侧偏角—侧向力本构关系**。写清两套单轨自行车模型的精确状态方程、参考点差异、高速大横向加速度（$>0.4g$）轮胎线性区失效边界与低速 $1/v_x$ 奇异，是设计一切规划约束与横向控制器的物理地基。

## 一、参考点与符号契约：后轴中心 vs 整车质心（CG）

所谓“单轨自行车模型（Single-Track Bicycle Model）”，是将前轴左右两轮合并为一个等效前轮、后轴左右两轮合并为一个等效后轮（忽略左右轮载荷转移与车身侧倾）。**读任何控制代码前必须先核对两点契约**：
1. **状态参考点究竟绑定在后轴中心 $(x_r, y_r)$ 还是整车质心 $(x_c, y_c)$**？设质心到前轴距离为 $l_f$、到后轴距离为 $l_r$，总轴距 $L = l_f + l_r$。车辆转弯存在横摆角速度 $r = \dot{\psi}$ 时，质心比后轴中心多一项侧向牵连速度 $l_r r$，直接混用坐标与速度会引入系统性几何偏差；
2. **输入转角 $\delta$ 是轮端等效转角（单位 $\text{rad}$，左转为正），绝不是方向盘转角 $\delta_{\text{sw}}$**！两者隔着转向传动比 $i_s \approx 14\text{–}17$（$\delta \approx \delta_{\text{sw}} / i_s$）。

```mermaid
flowchart LR
  A["方向盘指令 δ_cmd"] --> B["转向执行器一阶滞后: δ̇ = (δ_cmd - δ)/τ_s + 速率限幅"]
  B --> C{"车速 v_x 与横向加速度 a_y 工况分区"}
  C -->|"低速 v_x < 3 m/s 且 a_y < 0.2g"| D["运动学自行车模型 (零侧滑几何圆弧, 无 1/v_x 奇异)"]
  C -->|"中高车速且 a_y ≤ 0.4g"| E["线性轮胎二自由度动力学模型 (F_y = 2 C_α α)"]
  C -->|"极限工况 a_y > 0.4g 或急刹转弯"| F["非线性饱和轮胎模型 (Pacejka + 纵横摩擦圆耦合)"]
```

## 二、运动学单轨自行车模型（后轴系 vs 质心系）

假设平面行驶且前后轮胎**侧偏角严格为零**（即车轮中心速度方向完全贴合车轮指向，适用低速微横向加速度工况）：

1. **后轴中心参考点形式**（Autoware 横向 MPC 与 MathWorks `bicycleKinematics` 默认形式）：
    状态 $\mathbf{x}_{\text{kin},r} = [x_r, y_r, \psi]^\top$，后轴纵向速率 $v_r$：

    $$
    \dot{x}_r = v_r \cos\psi, \qquad \dot{y}_r = v_r \sin\psi, \qquad \dot{\psi} = \frac{v_r}{L}\tan\delta
    $$

    后轴轨迹瞬时曲率为 $\kappa_r = \frac{\tan\delta}{L}$，转弯半径 $R_r = \frac{L}{|\tan\delta|}$。
2. **整车质心（CG）参考点形式**（Kong 等，IEEE IV 2015 标准形式）：
    即使车轮零侧滑，因前轮转了 $\delta$ 而后轮没转，**质心处的合成速度向量方向相对车身纵轴仍有一个非零几何质心侧偏角 $\beta$**：

    $$
    \beta = \arctan\left(\frac{l_r}{l_f + l_r}\tan\delta\right), \quad \dot{x}_c = v_c \cos(\psi + \beta), \quad \dot{y}_c = v_c \sin(\psi + \beta), \quad \dot{\psi} = \frac{v_c \cos\beta}{l_f + l_r}\tan\delta
    $$

3. **转向执行器一阶滞后动力学**（Autoware `MPC Algorithm` 式 (11)）：
    电机推动转向拉杆无法瞬时阶跃，记实际轮端转角为 $\delta$、控制器请求为 $\delta_{\text{cmd}}$、转向时间常数为 $\tau_s$（乘用车典型 $\tau_s \approx 0.15\text{–}0.30\text{ s}$），满足 $\dot{\delta} = \frac{\delta_{\text{cmd}} - \delta}{\tau_s}$ 及机械转速上限 $|\dot{\delta}| \le \dot{\delta}_{\max}$。阶跃指令下 $\delta(t) = \delta_{\text{cmd}}(1 - e^{-t/\tau_s})$，经过 $1\tau_s$ 仅到位 $63.2\%$，经过 $3\tau_s$ 才到位 $95.0\%$。

## 三、动力学单轨自行车模型：轮胎侧偏角、侧偏刚度与线性区失效

当车速升高、过弯横向加速度 $a_y$ 增大时，橡胶轮胎胎面必须发生侧向弹性变形，使**车轮实际运动速度方向与车轮平面朝向之间张开一个夹角——轮胎侧偏角（Tire Slip Angle，$\alpha_f, \alpha_r$）**，才能产生拉住车身过弯的地面侧向反力 $F_{yf}, F_{yr}$。

### 1. 二自由度横向—横摆动力学方程与线性轮胎模型
在车体固连坐标系下，设整车质量为 $m$（$\text{kg}$），绕竖直轴偏航转动惯量为 $I_z$（$\text{kg}\cdot\text{m}^2$），纵向车速 $v_x > 0$ 视为准稳态已知量，横向速度为 $v_y$（向左为正），横摆角速度为 $r = \dot{\psi}$。在小转角近似（$\cos\delta \approx 1, \sin\delta \approx 0$）下，由牛顿第二定律（计入旋转参考系向心牵连加速度 $v_x r$）与绕质心力矩平衡得（Rajamani *Vehicle Dynamics and Control* 第 2 章）：

$$
m(\dot{v}_y + v_x r) = F_{yf} + F_{yr}, \qquad I_z \dot{r} = l_f F_{yf} - l_r F_{yr}
$$

前轴中心横向速度为 $v_y + l_f r$，后轴中心横向速度为 $v_y - l_r r$。在小侧偏角（$|\alpha| \lesssim 4^\circ\text{–}5^\circ$）范围内，前、后轮胎侧偏角与线性侧向力为：

$$
\alpha_f \approx \delta - \frac{v_y + l_f r}{v_x}, \qquad \alpha_r \approx -\frac{v_y - l_r r}{v_x}
$$

$$
F_{yf} = 2 C_{\alpha f} \alpha_f = C_{f,\text{axle}} \alpha_f, \qquad F_{yr} = 2 C_{\alpha r} \alpha_r = C_{r,\text{axle}} \alpha_r
$$

**工程核查铁律**：文献中 $C_{\alpha f}$ 有时指**单条轮胎**的侧偏刚度（单位 $\text{N/rad}$，乘以 $2$ 才是前轴总刚度 $C_{f,\text{axle}}$），有时直接定义为整轴刚度；抄公式漏乘或重乘系数 $2$ 会让模型侧向刚度直接错一倍！

### 2. 稳态转向不足梯度（Understeer Gradient）与 $>0.4g$ 非线性饱和失效
令稳态过弯 $\dot{v}_y = 0, \dot{r} = 0$，侧向总力 $F_{yf} + F_{yr} = m a_y$（其中 $a_y = v_x r = v_x^2 / R$）且力矩平衡 $l_f F_{yf} = l_r F_{yr}$，解得前后轴分担侧向力 $F_{yf} = \frac{l_r}{L} m a_y$、$F_{yr} = \frac{l_f}{L} m a_y$。代入 $\delta = \frac{L}{R} + \alpha_f - \alpha_r$ 得到著名的**稳态转向角需求公式**：

$$
\delta_{\text{ss}} = \underbrace{\frac{L}{R}}_{\text{运动学阿克曼角}} + \underbrace{\left(\frac{m l_r}{L C_{f,\text{axle}}} - \frac{m l_f}{L C_{r,\text{axle}}}\right)}_{K_{us}\text{（转向不足梯度）}} a_y
$$

量产乘用车为保证高速稳定性，普遍调校为 $K_{us} > 0$（轻度转向不足）：**跑同一个半径 $R$ 的弯道，车速越高（$a_y$ 越大），方向盘必须比低速运动学阿克曼角多打 $K_{us} a_y$ 的补偿角**！

但线性公式 $F_y = C_{\text{axle}}\alpha$ 绝不是无限延伸的直线：
- **$>0.4g$ 线性区崩溃边界**：在干沥青路面上（附着系数 $\mu \approx 0.9$），当横向加速度 **$a_y \lesssim 0.35g\text{–}0.40g$（约 $3.5\text{–}3.9\text{ m/s}^2$，对应轮胎侧偏角 $|\alpha| \lesssim 3^\circ\text{–}4^\circ$）** 时，轮胎接地面以弹性附着变形为主，$F_y$ 与 $\alpha$ 高度线性；一旦 **$a_y > 0.4g$**（或在积水/冰雪低附路面上 $a_y > 0.4 \mu g$），接地面后半部开始发生局部滑动，侧向力增速急剧变缓并趋于饱和峰值 $\mu F_z$（需改用 Pacejka 魔术公式或 Dugoff 非线性轮胎模型）；
- **纵横向摩擦圆耦合**：若在弯中同时大力踩刹车产生纵向制动力 $F_x$，轮胎可用最大侧向力将被压缩至 $|F_y|_{\max} = \sqrt{(\mu F_z)^2 - F_x^2}$，高速弯中重刹极易瞬间耗尽侧向抓地力引发失稳。

## 四、手算算例：低速 $5\text{ m/s}$ vs 高速 $20\text{ m/s}$ 过同一 $R=50\text{ m}$ 弯道的定量对决

取标准中型轿车参数：质量 $m = 1600\text{ kg}$，轴距 $L = 2.80\text{ m}$（$l_f = 1.20\text{ m},\ l_r = 1.60\text{ m}$），前轴总侧偏刚度 $C_{f,\text{axle}} = 110{,}000\text{ N/rad}$，后轴总侧偏刚度 $C_{r,\text{axle}} = 130{,}000\text{ N/rad}$。考察通过半径 $R = 50.0\text{ m}$ 圆弧弯道：

1. **计算整车转向不足梯度 $K_{us}$ 与纯运动学转角 $\delta_{\text{kin}}$**：
    - 运动学转角（与车速无关）：$\delta_{\text{kin}} \approx \frac{L}{R} = \frac{2.80}{50.0} = 0.0560\text{ rad} \approx \mathbf{3.21^\circ}$；
    - 转向不足梯度：

        $$
        K_{us} = \frac{1600 \times 1.60}{2.80 \times 110{,}000} - \frac{1600 \times 1.20}{2.80 \times 130{,}000} = 0.008312 - 0.005275 = \mathbf{0.003037\text{ rad/(m/s}^2)}
        $$

2. **工况对比表（低速园区 $5\text{ m/s}$ vs 高速大横加 $20\text{ m/s}$）**：

| 物理量 | 低速工况 $v_x = 5.0\text{ m/s}$ | 高速极限工况 $v_x = 20.0\text{ m/s}$ | 工程结论 |
|---|---:|---:|---|
| 横向加速度 $a_y = v_x^2 / R$ | **$0.50\text{ m/s}^2$（$0.05g$）** | **$8.00\text{ m/s}^2$（$0.82g$）** | 速度增 $4$ 倍，横加增 **$16$ 倍** |
| 前轴轮胎侧偏角 $\alpha_f$ | $0.24^\circ$ | $3.81^\circ$（线性假设下估值） | 高速已冲破 $0.4g$ 线性区上限 |
| 后轴轮胎侧偏角 $\alpha_r$ | $0.15^\circ$ | $2.42^\circ$（车尾向外侧漂） | 车头指向与实际轨迹明显分离 |
| 运动学预测转角 $\delta_{\text{kin}}$ | $3.21^\circ$ | $3.21^\circ$ | 运动学对车速完全失明 |
| 动力学所需转角 $\delta_{\text{ss}}$ | **$3.30^\circ$**（仅差 $0.09^\circ$） | **$4.60^\circ$**（线性估值，实车因轮胎饱和需 $>6^\circ$） | 高速用运动学前馈至少欠打 $30\%+$ |

同时提醒一处**数值积分陷阱**：即便在低速无侧滑圆弧上（如 $L=2.8\text{ m}, \delta=10^\circ \implies R=15.88\text{ m}, v=5\text{ m/s}, \dot{\psi}=0.315\text{ rad/s}$），$2.0\text{ s}$ 真实圆弧终点为 $(R\sin 0.63,\ R(1-\cos 0.63)) = (9.35,\ 3.05)\text{ m}$；若仿真代码偷懒用 $\Delta t = 2.0\text{ s}$ 一步前向欧拉更新 $x_1 = x_0 + v\cos(0)\Delta t$，算出来竟是 $(10.00,\ 0.00)\text{ m}$——高达 $3\text{ m}$ 的横向偏差纯粹是欧拉大步长截断误差（应使用二阶中点法/RK4 或精确圆弧积分），切勿误诊为轮胎打滑。

## 五、一手文献证据锚点与失效边界

- **Kong, Pfeiffer, Schildbach, Borrelli（*Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design*, IEEE IV 2015）**：在实车测试与 MPC 对比中系统标定了运动学与动力学单轨模型的切换边界：指出在中低速、横向加速度 $|a_y| \lesssim 0.3g\text{–}0.4g$ 的常规城市巡航下，带质心侧偏角 $\beta$ 的运动学模型既无需标定易随胎压/载重漂移的侧偏刚度 $C_\alpha$，又能天然避开低速奇异；而在高速紧急避障（$|a_y| > 0.4g$）工况下则必须切换至动力学模型。
- **动力学模型的低速除零奇异（$v_x \to 0$ Breakdown）**：侧偏角公式 $\alpha_f = \delta - \frac{v_y + l_f r}{v_x}$ 分母直接除以纵向车速 $v_x$！当红灯刹停或起步泊车（$v_x < 1.5\text{ m/s}$）时，$1/v_x \to \infty$ 会令动力学状态矩阵特征值发散到无穷大导致求解器崩溃。因此任何车端全速域控制器都必须在低速区间（如 $v_x < 2\text{–}3\text{ m/s}$）平滑混合或硬切换回运动学自行车模型。

---

- **对应导论章节**：[第六章 自己应该怎么走：规划是一场有约束的选择](../book/index.md#chapter-06) · [第七章 让计划真正发生：控制与实时反馈](../book/index.md#chapter-07)
- **上一篇**：[056 风险规划：概率、后果与最坏情况](056-risk-planning.md) · **下一篇**：[058 轨迹跟踪：横向和纵向控制](058-trajectory-tracking.md) · [返回百篇总目录](../catalog.md)
