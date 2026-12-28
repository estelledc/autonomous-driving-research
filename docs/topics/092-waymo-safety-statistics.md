# 092 Waymo 安全报告统计核验——里程曝光率、泊松置信区间与人类基准对齐

新闻标题常把自动驾驶安全报告浓缩成一句“严重事故率比人类司机下降 $94\%$”。要判断这个百分比究竟有多硬、边界在哪里，不能只看公关海报上的柱状图，而必须回到原始汇总表，把**分子事件口径、分母无安全员里程暴露量、小样本泊松置信区间（Confidence Interval）以及人类基准碰撞率的校准假设**逐项拆开验算。

本篇基于 Waymo Safety Impact Data Hub 公开的截至 **2026 年 3 月** 的车内无安全员（Rider-Only, RO）运行数据集（CSV1 里程表与 CSV3 碰撞基准对比表 [1][2][3]），结合站内确定性复核脚本 [`waymo-rate-audit.py`](../assets/waymo-rate-audit.py) 与输出快照 [`waymo-rate-audit-2026-03.json`](../assets/waymo-rate-audit-2026-03.json) 完成逐行算术与统计推演。

---

## 一、分子与分母契约：先把不重不漏的账面底座钉死

安全率比较的基本量纲是**每百万车辆行驶英里涉事率（IPMM, Incidents Per Million Miles）**。若甲车队出事 $10$ 起但只跑了 $100$ 万英里（$10\text{ IPMM}$），乙车队出事 $20$ 起却跑了 $1{,}000$ 万英里（$2\text{ IPMM}$），脱离里程暴露量 $E$ 谈绝对事故起数毫无统计意义。

### 1. 分母：互不重叠地理单元聚合与舍入误差区间

在 CSV1（`202009-202603-2022benchmark`）[2] 中，表格同时列出了县级（County）、都市圈汇总与全区域总计行（`All Locations (mileage blended)`）。若把所有行直接 `sum()` 会造成严重的重复累加。经 [`waymo-rate-audit.py`](../assets/waymo-rate-audit.py) 校验，八个互不重叠的县级行政区（旧金山湾区 `San Francisco` / `San Mateo` / `Santa Clara`、凤凰城 `Maricopa`、洛杉矶 `Los Angeles`、奥斯汀 `Travis`、亚特兰大 `DeKalb` / `Fulton`）的 Rider-Only 里程之和精确收敛于全区汇总公布值：

$$E = 220.613\text{ 百万英里（约 } 3.55\text{ 亿公里，仅统计车内无人类安全员的 RO 模式）}$$

注意两处细节边界：① `Rider-Only` 指驾驶位无安全员的纯无人运行，既包含载客收费行程，也包含无乘客的空驶调度里程；② 公布值保留到小数点后三位（千分之一百万英里 $= 1{,}000$ 英里），意味着未舍入真实里程落在 $E_{\text{true}} \in [220.6125,\; 220.6135]\text{ 百万英里}$ 区间内——直接拿 $k / 220.613$ 计算会与 CSV3 原始高精度率存在 $10^{-7}$ 量级的正常舍入微差。

### 2. 分子：涉事（Involved）非有责、结果桶非互斥

CSV3 在 `All Locations (mileage blended)`、`All Crashes` 分组下统计了不同严重度的碰撞结果 [3]，阅读时必须守住三条红线：
- **不按责任筛除（Regardless of Fault）**：只要 Waymo 车辆涉事（包括等红灯静止时被后方人类醉驾车辆追尾），均计入分子 $k$。因此 $\hat{\lambda}_W$ 是**涉事率**而非“Waymo 主责肇事率”。
- **跨桶包含而非互斥**：`Any-injury-reported`（$k=156$，任一涉事方报告任何程度受伤，哪怕轻微擦伤自述疼痛）、`Any Airbag Deployment`（$k=66$，任一涉事车辆气囊展开，不限于 Waymo 自车）、`Suspected Serious Injury+`（$k=3$，疑似重伤及以上）是**层层交叠的结果子集**——同一场既有气囊弹出又有人受伤的碰撞会同时在两个桶里各记 $1$ 次，**严禁把 $156 + 66 + 3$ 相加当成总事故数**！

---

## 二、涉事率、相对降幅与小样本泊松置信区间推导

### 1. 点估计复算与先舍入再相除的失真

对任一结果类别，记观测事件计数为 $k$、无安全员里程为 $E$（百万英里）、选定的人类基准率为 $\lambda_B$（IPMM），则 Waymo 观测率 $\hat{\lambda}_W$、绝对率差 $\Delta \lambda$ 与相对降幅（Relative Reduction）分别为：

$$\hat{\lambda}_W = \frac{k}{E}, \qquad \Delta \lambda = \lambda_B - \hat{\lambda}_W, \qquad \text{Reduction} = 1 - \frac{\hat{\lambda}_W}{\lambda_B} = 1 - \text{RR}$$

其中 $\text{RR} = \hat{\lambda}_W / \lambda_B$ 为率比（Rate Ratio）。核对 CSV3 原始双精度数值汇总如下 [3]：

| 结果对比口径（`All Crashes`） | Waymo 计数 $k$ | Waymo 率 $\hat{\lambda}_W$ (IPMM) | 人类基准率 $\lambda_B$ (IPMM) | 绝对减少 $\Delta\lambda$ (IPMM) | 相对降幅 $1 - \text{RR}$ | CSV3 公布 95% 降幅区间 |
|---|---:|---:|---:|---:|---:|---:|
| `Any-injury-reported` | $156$ | $0.707121$ | $3.913650$ | $3.206529$ | **$81.93\%$** | $[78.40\%,\; 85.02\%]$ |
| `Any Airbag Deployment` | $66$ | $0.299167$ | $1.683295$ | $1.384128$ | **$82.23\%$** | $[76.65\%,\; 86.77\%]$ |
| `Suspected Serious Injury+` | $3$ | $0.013598$ | $0.228489$ | $0.214890$ | **$94.05\%$** | **$[80.66\%,\; 99.06\%]$** |

*显示精度警示*：网页摘要卡片把最后一行四舍五入展示为 `$0.01$` vs `$0.23$`；若读者直接拿展示值算 $1 - 0.01 / 0.23 = 95.65\%$，会比真实未舍入比率 $1 - 0.013598 / 0.228489 = 94.05\%$ 虚高 $1.60$ 个百分点。

### 2. 稀有事件泊松置信区间（Garwood 精确区间）手算推演

为什么 `Suspected Serious Injury+` 点估计高达 $94.05\%$，置信区间却横跨 **$80.66\%\sim 99.06\%$** 这么宽？因为分子只有 **$k = 3$ 起事件**！

在里程暴露量 $E$ 下，罕见独立碰撞计数服从泊松分布 $K \sim \text{Poisson}(\mu)$，其中期望事件数 $\mu = \lambda E$。利用泊松累积分布与卡方分布（$\chi^2$）的精确对偶关系，给定显著性水平 $\alpha = 0.05$（双侧 $95\%$ 置信度），事件均值 $\mu$ 的精确 **Garwood 置信上下界**为：

$$\mu_L = \frac{1}{2}\,\chi^2_{\alpha/2,\; 2k}, \qquad \mu_U = \frac{1}{2}\,\chi^2_{1-\alpha/2,\; 2(k+1)}$$

把 `Suspected Serious Injury+` 的 $k = 3$、$E = 220.613\text{ 百万英里}$ 代入逐步手算：
1. **查卡方分位数**：自由度 $2k = 6$ 的下 $2.5\%$ 分位数 $\chi^2_{0.025, 6} \approx 1.2373$；自由度 $2(k+1) = 8$ 的上 $97.5\%$ 分位数 $\chi^2_{0.975, 8} \approx 17.5345$。
2. **折算期望事件数区间**：

    $$\mu_L = \frac{1.2373}{2} \approx 0.6187\text{ 起}, \qquad \mu_U = \frac{17.5345}{2} \approx 8.7673\text{ 起}$$

3. **除以里程 $E$ 得单纯 Waymo 涉事率 95% 置信区间**：

    $$\lambda_{W,L} = \frac{0.6187}{220.613} \approx 0.00280\text{ IPMM}, \qquad \lambda_{W,U} = \frac{8.7673}{220.613} \approx 0.03974\text{ IPMM}$$

    可以看到，虽然点估计是 $0.01360\text{ IPMM}$，但仅因样本计数小，真实参数上界高达 $0.03974\text{ IPMM}$（接近点估计的 **$3$ 倍**！）。
4. **率比转换与上下界翻转**：CSV3 联合人类基准率的不确定性后，给出率比 $\text{RR}$ 的 $95\%$ 置信区间为 $[\text{RR}_L, \text{RR}_U] = [0.009401,\; 0.193375]$ [3]。代入单调递减变换 $\text{Reduction} = 1 - \text{RR}$ 时**必须翻转上下界**：

    $$\text{Reduction}_L = 1 - 0.193375 = \mathbf{80.66\%}, \qquad \text{Reduction}_U = 1 - 0.009401 = \mathbf{99.06\%}$$

5. **零事故“三倍律（Rule of Three）”推论**：若某新开城市跑了 $E = 5.0$ 百万英里观测到 **$k = 0$ 起重伤事故**，能不能宣布“风险降幅 $100\%$、绝对零风险”？令 $k=0$，单侧 $95\%$ 置信上界为 $\mu_U = \frac{1}{2}\chi^2_{0.95, 2} = -\ln(0.05) \approx 2.9957 \approx 3.0$，即真实重伤率仍可能高达 $3.0 / 5.0 = \mathbf{0.60\text{ IPMM}}$（比人类基准 $0.228\text{ IPMM}$ 还要高出两倍多）！小里程零事故完全不足以证明超越人类。

---

## 三、人类基准率（$\lambda_B$）的口径对齐与监管排榜陷阱

### 1. 同一个分子 $k=156$，换一把人类基准尺子就差出 $8.4$ 个百分点

自动驾驶车身挂满传感器与黑匣子，哪怕轻微碰擦也会 $100\%$ 触发遥测记录；而人类驾驶基准来自交警事故数据库——大量未报警的轻微刮蹭根本不在交警统计里（漏报偏差 Under-reporting），且人类里程包含大量事故率极低的城际高速公路，而 Waymo RO 里程主要集中在复杂的城市街道。

为此，CSV3 对完全相同的 $156$ 起 Waymo 伤害报告（$\hat{\lambda}_W = 0.707121\text{ IPMM}$）并列提供了三种不同校准假设下的人类基准率 [3]：

| CSV3 人类基准校准口径 | 人类基准率 $\lambda_B$ (IPMM) | 对应相对降幅 $1 - \hat{\lambda}_W / \lambda_B$ | 口径差异根源 |
|---|---:|---:|---|
| `Any-injury-reported (Observed, Dynamic)` | $2.674599$ | **$73.56\%$** | 按 Waymo 实际行驶区域/道路类型动态匹配后的交警直接观测率（未加漏报上调） |
| `Any-injury-reported (non-Dynamic)` | $3.135551$ | **$77.45\%$** | 静态区域基准加漏报修正，未做细粒度动态路线加权 |
| `Any-injury-reported`（主展示基准） | $3.913650$ | **$81.93\%$** | 同时叠加动态道路匹配与人类轻微事故未报警统计修正后的基准率 |

同一批事故记录，仅因分母基准的人类漏报修正与道路类型加权模型不同，降幅就在 **$73.56\%\sim 81.93\%$** 之间浮动。严谨引用必须显式绑死基准标签，绝不能只挑数字最大的 $81.93\%$ 却隐去基准经过漏报放大的前提。

### 2. 为什么不能直接拿 NHTSA SGO 监管事故条数给车企排安全榜？

美国国家公路交通安全管理局（NHTSA）根据《常设通令》（Standing General Order, SGO）公开了各企业上报的 ADS 与 L2 ADAS 碰撞记录表，但官方在 `Data and Limitations` 中明确警告**严禁直接按企业事故行数做安全排名** [4]：
1. **缺少分母里程（VMT）与 ODD 归一化**：跑 $2$ 亿英里城区路段的车队上报 $150$ 条，与只跑 $50$ 万英里园区路段的车队上报 $5$ 条，绝对条数多不代表单位里程更危险。
2. **车载遥测捕获率不对称**：具备实时蜂窝回传的车企会自动捕获并上报每一次轻微碰撞，而无实时碰撞遥测的传统车型往往依赖车主投诉或经销商维修索赔才滞后获知，造成“遥测越完善的车企在表里行数越多”的观测偏差。
3. **跨时期累积不等于最新版本瞬时能力**：$220.6$ 百万英里跨越了 `2020-09` 至 `2026-03` 五年半内的数十次软件与硬件迭代，支持的是“该历史暴露集合下的累积运行记录”，既不能外推到尚未运营的暴风雪城市，也不能替代新软件发版前的独立回归门禁（见 [089](089-release-regression.md)）。

---

## 参考来源

- **[1]** Waymo LLC. *Waymo Safety Impact Data Hub (Data through March 2026)*. https://waymo.com/safety/impact/
- **[2]** Waymo LLC. *CSV1 — RO Miles per Location (`202009-202603-2022benchmark.csv`)*. https://storage.googleapis.com/waymo-uploads/files/documents/safety/safety-impact-data/CSV1%20-%20RO%20Miles%20per%20Location%20202009-202603-2022benchmark.csv （站内校验脚本：[`waymo-rate-audit.py`](../assets/waymo-rate-audit.py)。）
- **[3]** Waymo LLC. *CSV3 — Collision Counts and Comparison to Benchmarks (`202009-202603-2022benchmark.csv`)*. https://storage.googleapis.com/waymo-uploads/files/documents/safety/safety-impact-data/CSV3%20-%20Collision%20Counts%20and%20Comparison%20to%20Benchmarks%20202009-202603-2022benchmark.csv （站内复算快照：[`waymo-rate-audit-2026-03.json`](../assets/waymo-rate-audit-2026-03.json)。）
- **[4]** NHTSA. *Standing General Order on Crash Reporting — Data and Limitations*. https://www.nhtsa.gov/laws-regulations/standing-general-order-crash-reporting

关联阅读：[071 碰撞指标](071-collision-metrics.md) · [075 场景覆盖](075-scenario-coverage.md) · [091 SAE L2/L3/L4 职责边界](091-product-roles.md) · [093 辅助驾驶 MPI 与辛普森悖论](093-tesla-supervision-statistics.md) · [返回百篇总目录](../catalog.md)
