# 008 停车入位：车速不到 5 km/h，为什么运动规划反而更难？

侧方位或垂直车位就在自车右后方 $4\text{ m}$ 处，车位宽 $2.5\text{ m}$，两侧紧贴停放着轿车，前方通道宽仅 $5.2\text{ m}$。如果把自车看成一个可以向任意方向平移的圆点，从当前位置连一条直线到车位中心既最短又无碰撞；但真实前轮转向汽车受到车轮无侧滑滚动约束，根本无法像鼠标光标一样横向平移。更棘手的是，当倒车打满方向盘拐进车位时，后轴中心明明沿着规划曲线居中行驶，车头外侧前保险杠角点却向外大幅甩出，直接刮蹭对面通道边缘或隔壁车尾。

泊车规划的核心难点不在于车速，而在于**非完整运动学微分约束（Nonholonomic Constraints）、最小转弯半径下车体四角扫掠外摆几何、狭窄空间内前进/倒车多段尖点换向（Cusp）搜索，以及换挡零速驻车的分段控制交接**。

---

## 一、非完整运动学约束与车体四角外摆包络

在低速泊车（通常 $v \le 1.5\text{ m/s}$，轮胎侧偏角极小）工况下，车辆运动由以**后轴中心** $(x, y)$ 为参考点、航向角为 $\theta$ 的单轨（自行车）运动学模型刻画：

$$\dot{x} = v \cos\theta, \quad \dot{y} = v \sin\theta, \quad \dot{\psi} \equiv \dot{\theta} = \frac{v}{L}\tan\delta$$

前两式消去车速 $v$ 即得到**非完整无侧滑约束** $\dot{x}\sin\theta - \dot{y}\cos\theta = 0$：车体后轴瞬时速度方向永远只能沿着车身纵轴方向，不能产生横向速度分量；要改变横向位置与车头朝向 $\theta$，必须靠纵向进退与前轮转角 $\delta$（受机械止点 $|\delta| \le \delta_{\max}$ 限制）耦合积累。

### 数值算例：最小后轴转弯半径 vs 车头外角最大扫掠半径

设某中型乘用车几何参数为：轴距 $L = 2.80\text{ m}$，车宽 $W = 1.90\text{ m}$，前悬（前轴至前保最前端）$l_f = 0.95\text{ m}$，后悬（后轴至后保最后端）$l_r = 1.00\text{ m}$（整车总长 $L_{\text{total}} = L + l_f + l_r = 4.75\text{ m}$），最大等效前轮转角 $\delta_{\max} = 35^\circ$（$\tan 35^\circ \approx 0.7002$）：

1. **后轴中心最小转弯半径 $R_{\min}$**（对应路径最大允许曲率 $\kappa_{\max} = \frac{\tan\delta_{\max}}{L}$）：

    $$R_{\min} = \frac{L}{\tan\delta_{\max}} = \frac{2.80}{0.7002} \approx 4.00\text{ m}, \quad \kappa_{\max} = \frac{1}{4.00} = 0.25\text{ m}^{-1}$$

    任何曲率 $|\kappa(s)| > 0.25\text{ m}^{-1}$ 的几何平滑曲线，方向盘打死也跟不上。
2. **整车四角扫掠环道宽度（为什么只检查后轴或中心点必撞）**：当车辆打满方向绕瞬时圆心做半径 $R_{\min} = 4.00\text{ m}$ 的转向（无论是前进左转还是倒车右打方向入库）时：
    - **后轮内侧车身边缘最小半径**：

        $$R_{\text{inner}} = R_{\min} - \frac{W}{2} = 4.00 - 0.95 = 3.05\text{ m}$$

    - **车头外侧前角距离圆心的最大扫掠半径**（纵向距后轴 $L + l_f = 3.75\text{ m}$，横向距圆心 $R_{\min} + \frac{W}{2} = 4.95\text{ m}$）：

        $$R_{\text{outer}} = \sqrt{\left(R_{\min} + \frac{W}{2}\right)^2 + (L + l_f)^2} = \sqrt{4.95^2 + 3.75^2} = \sqrt{24.5025 + 14.0625} = \sqrt{38.565} \approx 6.21\text{ m}$$

    - **车头外甩增量与扫掠环宽**：车头外角比后轴外侧车身（$4.95\text{ m}$）额外向外甩出了 $6.21 - 4.95 = \mathbf{1.26\text{ m}}$！整车扫过的环形通道宽度高达 $R_{\text{outer}} - R_{\text{inner}} = 6.21 - 3.05 = \mathbf{3.16\text{ m}}$（为静态车宽 $1.90\text{ m}$ 的 **$1.66$ 倍**）。这就是为什么倒车入库时后轮明明已经对准库位，车头前角却极易扫到过道对面的墙体或旁车车头。

---

## 二、三维位姿空间 $(x, y, \theta)$ 搜索与换向分段接口

在狭窄通道中，单次前进或单次倒车往往在几何上不存在连接起点 $(x_0, y_0, \theta_0)$ 与库位终点 $(x_g, y_g, \theta_g)$ 的无碰撞曲率受限曲线，必须通过多次“前进拉角度 → 停车换倒挡 → 倒车入库”的尖点机动（Cusp Maneuver）完成。

```mermaid
flowchart LR
  I["起点/目标位姿 (x,y,θ)<br/>+ 2D 占据栅格 OccupancyGrid"] --> H["Hybrid A* / RRT* 运动基元搜索<br/>状态扩展: 前进/倒车 × 左/直/右圆弧<br/>Reeds-Shepp 曲线解析启发式与连接"]
  H --> C["连续包络碰撞校验 + 代价评估<br/>路径长度 + 倒车惩罚 + 换向次数惩罚"]
  C --> S["按行驶方向在尖点 (v=0) 切分轨迹段<br/>Segment 1 (D挡) → Segment 2 (R挡)"]
  S --> E["纵向/横向跟踪控制器 + 里程计零速确认<br/>停稳换挡后再激活下一段跟踪"]
```

以经典泊车规划算法 **Hybrid A*** [1] 与 **Autoware `freespace_planner`** [2, 3] 为锚点，其输入输出与代价结构包含三项核心设计：

1. **连续状态锚定于三维离散网格**：搜索节点在 $(x, y, \theta)$ 三维栅格（例如位置分辨率 $0.2\text{ m}$、航向分辨率 $5^\circ$ 共 $72$ 个角度层）中去重，但每个节点内部保留精确连续浮点位姿，每次沿满足 $|\kappa| \le \kappa_{\max}$ 的短圆弧运动基元（前进三向 + 倒车三向，共 $6$ 个离散动作）积分扩展，末端用 **Reeds-Shepp 曲线**（含前进与倒车切换的最短曲率受限解析曲线）计算无障碍启发式代价并尝试直接解析连接终点 [1]。
2. **多目标加权代价防止“原地高频揉库”**：若只最小化欧氏路径总长，搜索器可能给出在狭窄处来回换挡 $6$ 次的锯齿形短路径。因此代价函数必须显式惩罚倒车里程与方向切换（Gear Switch）：

    $$J = \sum_{k} \left( w_{\text{dir}} \Delta s_k + w_{\text{steer}} |\delta_k| + w_{\text{change}} |\delta_k - \delta_{k-1}| \right) + N_{\text{cusp}} \cdot C_{\text{switch}}$$

    当换向惩罚 $C_{\text{switch}}$ 增大时，规划器倾向于往前多开 $1.5\text{ m}$ 借空间，换取一次倒车一把入库。
3. **单向轨迹分段与零速换挡握手**：轨迹跟踪控制器（如纯追踪或 MPC）不能直接跟踪一条速度符号在某一点瞬间从 $+0.5\text{ m/s}$ 跳变到 $-0.5\text{ m/s}$ 的混合曲线。Autoware `freespace_planner` 在每个速度变号尖点将全路径拆分为若干纯正向或纯反向子轨迹段，每到一段末尾必须读取车辆里程计（Odometry）确认实际车速降为零并维持驻车阈值时长、底盘档位完成 $D \leftrightarrow R$ 切换后，才下发下一段轨迹 [2]。

---

## 三、失效边界与工程代价

1. **曲率跳变与原地打方向（Dry Steering）滞后**：Reeds-Shepp 曲线或分段圆弧连接处的曲率 $\kappa$ 是阶跃跳变的（例如在换挡点要求前轮立即从左打死 $+35^\circ$ 切到右打死 $-35^\circ$），而电动助力转向（EPS）最大转角速率有限（典型前轮等效速率约 $15^\circ\text{–}25^\circ/\text{s}$，从 $+35^\circ$ 打到 $-35^\circ$ 需约 $3\text{ s}$）。若不等转向角到位就开始起步移动，实际走出的过渡螺旋线（Clothoid）会比理想圆弧向外多偏出 $0.2\text{–}0.4\text{ m}$，在极限窄车位直接引发擦碰。
2. **栅格分辨率与安全膨胀余量的可行性死锁**：车位宽 $2.40\text{ m}$、车宽 $1.90\text{ m}$ 时，两侧理论物理净空各仅 $0.25\text{ m}$。若占据栅格体素尺寸设为 $0.20\text{ m}$ 且碰撞检测再统一外扩 $0.25\text{ m}$ 定位保护垫，规划器眼中的车位入口已被障碍物彻底封死，直接返回无解；因此窄位泊车依赖厘米级超声波/环视鱼眼近场重定位（局部相对库位误差 $<5\text{ cm}$），而不是全局 GNSS 地图坐标。
3. **近场低矮盲区与动态开门侵入**：车顶主激光雷达在距车身 $1.5\text{–}3\text{ m}$ 内存在下视盲区（见 [020 传感器布局](020-sensor-layout.md)），地锁、限位器、蹲下的儿童或隔壁车突然推开的车门会随时改变自由空间；执行期间必须依靠环视相机、超声波雷达或补盲雷达持续更新占据栅格并支持中途刹停重规划。

---

## 参考来源

- **[1]** Dolgov, D., Thrun, S., Montemerlo, M., & Diebel, J., *Path Planning for Autonomous Vehicles in Unknown Semi-structured Environments* (Hybrid A*), International Journal of Robotics Research (IJRR), 2010, Vol. 29(5), pp. 485–501：三维连续位姿栅格运动基元搜索、Reeds-Shepp 解析扩展与非完整平滑优化。
- **[2]** Autoware Universe Documentation, *Freespace Planner* (`autoware_freespace_planner`)：起点/终点位姿与 `OccupancyGrid` 输入、尖点单向分段下发、里程计零速驻车确认与局部重规划逻辑。
- **[3]** Autoware Universe Documentation, *Freespace Planning Algorithms* (`autoware_freespace_planning_algorithms`)：Hybrid A* / RRT* 公共车体多边形碰撞校验、倒车与换向代价参数定义。

关联阅读：[004 施工改道扫掠几何](004-construction.md) · [052 搜索规划](052-search-planning.md) · [057 车辆运动学模型](057-vehicle-models.md) · [返回专题总目录](../catalog.md)
