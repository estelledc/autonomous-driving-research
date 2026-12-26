# 049 预测指标：时间聚合与候选选择规则

阅读轨迹预测论文的实验表格时，最容易踩进两个数字陷阱：第一，两套基准都把列标题印成 `minADE_6`，对**完全相同的模型输出与真值**，一套代码算出来是 $1.00\text{ m}$，另一套代码算出来却是 $1.33\text{ m}$；第二，模型甲在 `minFDE_6` 上比模型乙低了 $0.20\text{ m}$，看似全面领先，但因为模型甲把 $85\%$ 的高概率押在了错误分支上、只给真正命中的那条轨迹分了 $10\%$ 的概率，一旦切到联合考核概率校准的官方主排名指标 `Brier-minFDE_6`，模型甲立刻大幅败给模型乙。

把 `minADE_K`、`minFDE_K`、`MissRate_K` 与 `Brier-minFDE_K` 的精确数学定义、代码级候选挑选顺序和概率惩罚机制一次性算透，是做任何预测方法对比与消融归因的前提。

## 一、单条轨迹基础距离与多模态候选裁剪契约

设在统一评估平面坐标系与对齐采样时刻 $t \in \{1, 2, \dots, T_f\}$（例如采样间隔 $\Delta t = 0.1\text{ s}$，Argoverse 1 为 $T_f = 30$ 步/$3\text{ s}$，Argoverse 2 为 $T_f = 60$ 步/$6\text{ s}$）下，目标车辆的真值位置序列为 $\mathbf{Y} = \{\mathbf{y}_t\}_{t=1}^{T_f}$，其中 $\mathbf{y}_t \in \mathbb{R}^2$。

模型允许提交最多 $M$ 条预测轨迹，每条附带预测置信度分数。评测器首先**按预测概率从高到低排序，截取前 $K$ 条候选**（常用 $K=1$ 与 $K=6$）构成参评集合 $\{(p_k, \hat{\mathbf{Y}}^{(k)})\}_{k=1}^K$（若 $M > K$，裁剪后的 $K$ 个概率通常需按协议归一化 $\hat{p}_k = p_k / \sum_{j=1}^K p_j$）。

对任意单条候选轨迹 $\hat{\mathbf{Y}}^{(k)} = \{\hat{\mathbf{y}}_t^{(k)}\}_{t=1}^{T_f}$，第 $t$ 步的瞬时欧氏位移误差为 $d_t^{(k)} = \|\hat{\mathbf{y}}_t^{(k)} - \mathbf{y}_t\|_2 = \sqrt{(\hat{x}_t^{(k)} - x_t)^2 + (\hat{y}_t^{(k)} - y_t)^2}$，由此定义单轨迹**平均位移误差（ADE）**与**终点位移误差（FDE）**：

$$
\text{ADE}\big(\hat{\mathbf{Y}}^{(k)}\big) = \frac{1}{T_f} \sum_{t=1}^{T_f} \big\|\hat{\mathbf{y}}_t^{(k)} - \mathbf{y}_t\big\|_2, \qquad \text{FDE}\big(\hat{\mathbf{Y}}^{(k)}\big) = \big\|\hat{\mathbf{y}}_{T_f}^{(k)} - \mathbf{y}_{T_f}\big\|_2
$$

注意两点代数细节：① $\text{ADE}$ 是逐时刻 $L_2$ 距离的算术平均，**不是**均方根误差 $\sqrt{\frac{1}{T_f}\sum d_t^2}$（由琴生不等式，后者恒大于等于 $\text{ADE}$）；② $\text{FDE}$ 中的“终点”仅指固定预测窗口末尾第 $T_f$ 帧的位置，与该车整趟行程最终去哪无关。

## 二、四大核心多模态指标的精确数学式与代码分歧

```mermaid
flowchart TD
  A["模型输出按概率降序截取 Top-K: {(p̂_k, Ŷ^(k))}_{k=1}^K"] --> B1["nuScenes 独立选择规则"]
  A --> B2["Argoverse 1/2 终点绑定选择规则"]
  B1 --> C1["minADE_K = min_k ADE(Ŷ^(k));  MR: 全程 max_t d_t ≥ d_th"]
  B2 --> C2["先锁死 k* = argmin_k FDE(Ŷ^(k))"]
  C2 --> D1["minFDE_K = FDE(Ŷ^(k*));  minADE_K = ADE(Ŷ^(k*))"]
  C2 --> D2["MR_K = I(minFDE_K > 2.0 m);  b-minFDE_K = minFDE_K + (1 - p̂_{k*})²"]
```

### 1. `minADE_K` 与 `minFDE_K` 的两种候选挑选口径
两套最广泛使用的开源评测源码在“对谁取 `min`”上存在关键分歧：
- **口径一：独立取最小（nuScenes `nuscenes/eval/prediction/metrics.py`）**
    分别在 Top-$K$ 集合里独立寻找 $\text{ADE}$ 最小的轨迹和 $\text{FDE}$ 最小的轨迹：

    $$
    \text{minADE}_K^{\text{ind}} = \min_{1 \le k \le K} \text{ADE}\big(\hat{\mathbf{Y}}^{(k)}\big), \qquad \text{minFDE}_K = \min_{1 \le k \le K} \text{FDE}\big(\hat{\mathbf{Y}}^{(k)}\big)
    $$

    在此口径下，汇报的 `minADE_K` 与 `minFDE_K` 可以来自**两条完全不同的候选轨迹**，且随着 $K$ 增大，两者都严格单调不增。
- **口径二：先按终点误差锁定最优模态 $k^*$（Argoverse `argoverse/evaluation/eval_forecasting.py` 与 Argoverse 2）**
    先用真值终点挑出终点最准的那唯一一条赢家轨迹 $k^*$，再报告**同一条轨迹 $k^*$** 的全程平均误差：

    $$
    k^* = \arg\min_{1 \le k \le K} \text{FDE}\big(\hat{\mathbf{Y}}^{(k)}\big), \qquad \text{minFDE}_K = \text{FDE}\big(\hat{\mathbf{Y}}^{(k^*)}\big), \qquad \text{minADE}_K^{\text{end}} = \text{ADE}\big(\hat{\mathbf{Y}}^{(k^*)}\big)
    $$

    在此口径下，恒有 $\text{minADE}_K^{\text{end}} \ge \text{minADE}_K^{\text{ind}}$，甚至会出现“增加候选数 $K$ 使 `minFDE_K` 变好，但 `minADE_K` 反而变大”的非单调现象！

### 2. 漏预测率 `MissRate_K`（$\text{MR}_K$）
衡量整个 Top-$K$ 候选篮子是否“全军覆没”（没有任何一条轨迹在容差阈值 $d_{\text{th}}$ 内贴近真值，通常 $d_{\text{th}} = 2.0\text{ m}$）：
- **Argoverse 1/2 终点判定**：只看最优终点是否超标，$\text{MR}_K^{\text{end}} = \mathbb{I}\big(\min_{1 \le k \le K} \text{FDE}(\hat{\mathbf{Y}}^{(k)}) > 2.0\text{ m}\big)$；
- **nuScenes 全程峰值判定**：单条轨迹只要在任意中间时刻 $t$ 偏出阈值（`max_t d_t >= tolerance`）即算该条轨迹 miss，只有前 $K$ 条全部 miss 时该样本才记为集合 miss：

    $$
    \text{MR}_K^{\text{max}} = \min_{1 \le k \le K} \mathbb{I}\left(\max_{1 \le t \le T_f} \big\|\hat{\mathbf{y}}_t^{(k)} - \mathbf{y}_t\big\|_2 \ge d_{\text{th}}\right)
    $$

    （注：Waymo Open Motion Dataset 进一步将固定圆形阈值细化为随目标初速度线性缩放的车体纵横向矩形双阈值，并在此基础上按轨迹动作桶计算平均精确率 `mAP`，对重复扎堆的冗余轨迹按假阳性扣分。）

### 3. 概率校准耦合指标 `Brier-minFDE_K`（`b-minFDE_K`）
纯几何指标 `minADE_6`、`minFDE_6` 和 `MR_6` 有一个共同盲点：**只要那条好轨迹挤进了前 $6$ 名，模型给它赋概率 $0.95$ 还是赋概率 $0.02$，算出来的几何误差完全一模一样**！这会纵容模型瞎报概率。为此，Argoverse 1 后期与 Argoverse 2 官方排行榜将 **`Brier-minFDE_6`** 确立为第一主排名指标（见 QCNet, CVPR 2023 第 4.1 节）：在终点最优模态 $k^*$ 的几何终点误差之上，直接叠加以米为单位量纲对齐的 Brier 概率惩罚项 $(1 - \hat{p}_{k^*})^2 \in [0, 1]$：

$$
\text{b-minFDE}_K = \big\|\hat{\mathbf{y}}_{T_f}^{(k^*)} - \mathbf{y}_{T_f}\big\|_2 + \big(1 - \hat{p}_{k^*}\big)^2
$$

若模型准确命中了真值终点（$\text{FDE}_{k^*} = 0.5\text{ m}$）且诚实赋予它 $\hat{p}_{k^*} = 0.90$ 的高置信度，概率惩罚仅 $(1-0.90)^2 = 0.01$；若模型虽然歪打正着有一条次要分支命中了终点，却只给它分了 $\hat{p}_{k^*} = 0.05$ 的概率（把 $0.95$ 押在了错误去向上），概率惩罚立刻暴增至 $(1 - 0.05)^2 = 0.9025$，相当于终点凭空多偏了近 $1\text{ m}$！

## 三、手算反例：同名指标分叉与 `Brier-minFDE` 排名大反转

### 反例 1：同一组输出在 nuScenes 与 Argoverse 下算出不同 `minADE` 及非单调增高
设 $T_f = 3$ 步，模型输出两条候选轨迹 A、B，各时刻相对真值的欧氏距离（单位 $\text{m}$）如下：
- **候选 A**：三个时刻误差依次为 $(0.0,\ 0.0,\ 3.0)\text{ m} \implies \text{ADE}(A) = 1.00\text{ m}$，$\text{FDE}(A) = 3.00\text{ m}$；
- **候选 B**：三个时刻误差依次为 $(2.0,\ 2.0,\ 0.0)\text{ m} \implies \text{ADE}(B) = \frac{4}{3} \approx 1.33\text{ m}$，$\text{FDE}(B) = 0.00\text{ m}$。

核对两套协议在 $K=2$ 时的输出：
1. **nuScenes 独立选择口径**：$\text{minADE}_2 = \min(1.00, 1.33) = \mathbf{1.00\text{ m}}$（取自 A），$\text{minFDE}_2 = \min(3.00, 0.00) = \mathbf{0.00\text{ m}}$（取自 B）——注意并不存在任何一条轨迹同时具备 $1.00\text{ m}$ 平均误差和 $0.00\text{ m}$ 终点误差！同时按全程峰值阈值 $2.0\text{ m}$ 检查，$\max d(A)=3.0 \ge 2.0$，$\max d(B)=2.0 \ge 2.0$，nuScenes 判为 **Miss**。
2. **Argoverse 终点绑定口径**：先由 $\text{FDE}(B) = 0.00 < 3.00$ 锁死 $k^* = B$，于是汇报 $\text{minFDE}_2 = \mathbf{0.00\text{ m}}$，$\text{minADE}_2 = \text{ADE}(B) = \mathbf{1.33\text{ m}}$，且因终点误差 $0.00 \le 2.0$ 判为 **Hit（未漏失）**。更反直觉的是：若原先 $K=1$ 只保留候选 A，Argoverse 报 `minADE_1 = 1.00 m`；把终点满分的候选 B 加进来扩成 $K=2$ 后，Argoverse 的 `minADE_2` 反而**从 $1.00\text{ m}$ 涨到了 $1.33\text{ m}$**！这不是代码写错了，而是终点绑定规则的固有代数性质。

### 反例 2：概率校准差导致 `minFDE_6` 领先但 `Brier-minFDE_6` 惨败
对比两个 $K=6$ 多模态预测器甲和乙在同一路口样本上的表现：
- **模型甲（几何覆盖好，但概率严重错配）**：第 $6$ 名冷门分支贴近真值，终点误差 $\text{FDE}_{k^*} = \mathbf{0.80\text{ m}}$，但模型甲只给该分支赋了 $\hat{p}_{k^*} = 0.10$ 的概率（把 $0.85$ 的高概率错判给了撞车直行分支）；
- **模型乙（几何误差略大，但概率高度校准）**：第 $1$ 名主分支命中真值去向，终点误差 $\text{FDE}_{k^*} = \mathbf{1.00\text{ m}}$，赋予概率 $\hat{p}_{k^*} = 0.80$。

手算两项指标：
- 若只看纯几何 **`minFDE_6`**：甲（$0.80\text{ m}$）优于乙（$1.00\text{ m}$），甲胜出 $0.20\text{ m}$；
- 计算官方主指标 **`b-minFDE_6`**：

    $$
    \text{b-minFDE}_6(\text{甲}) = 0.80 + (1 - 0.10)^2 = 0.80 + 0.81 = \mathbf{1.61}
    $$

    $$
    \text{b-minFDE}_6(\text{乙}) = 1.00 + (1 - 0.80)^2 = 1.00 + 0.04 = \mathbf{1.04}
    $$

    排名彻底反转！乙以 **$1.04$ 比 $1.61$** 大幅碾压甲。如果下游接入的是按概率加权评估碰撞风险的规划器，模型甲那 $85\%$ 的错误高置信度会把自车直接误导进危险动作，而 `b-minFDE_6` 准确惩罚了这一隐患。

## 四、一手论文与排行榜证据锚点

- **Argoverse 2 官方排行榜的 Oracle 选择鸿沟与 Brier 区分度（QCNet, CVPR 2023 第 4.2 节 Table 1–2）**：
    在 Argoverse 2 测试集（$6\text{ s}$ 预测时域）上，单模型 `QCNet` 的 $K=6$ 事后最优终点误差 `minFDE_6` 低至 **$1.29\text{ m}$**（`MR_6 = 16%`），但若只取事前概率第一名的单条轨迹（$K=1$），`minFDE_1` 立刻升至 **$4.30\text{ m}$**（`MR_1 = 59%`）！这 $4.30\text{ m}$ 与 $1.29\text{ m}$ 之间高达 **$3.01\text{ m}$ 的巨大落差**，客观度量了“事前单选第一名”与“事后靠真值从 $6$ 条里挑最好一条（Oracle Selection）”之间的固有不确定性鸿沟。同时在 Argoverse 1 排行榜（Table 2）中，`HOME+GOHOME` 虽然凭借热力图采样把 `MR_6` 刷到了极低的 $0.08$，但因 `minFDE_6 = 1.29 m` 且概率分散，`b-minFDE_6` 仅为 $1.86$，落后于几何与概率兼顾的 `QCNet`（`b-minFDE_6 = 1.69`，`minFDE_6 = 1.07 m`）。

## 五、失效边界与读表核查清单

1. **大盘均值掩盖冲突区长尾大错**：在未经分层采样的自然路测日志中，$70\%\text{–}80\%$ 的目标处于匀速直行或等红灯静止。设 $100$ 个目标里 $99$ 个远处直行车误差仅 $0.10\text{ m}$，唯一 $1$ 个正在横穿自车车头冲突区的骑行者预测错了 $10.0\text{ m}$，全集平均误差算出来依然是极其好看的 $(99\times 0.10 + 10.0)/100 = \mathbf{0.199\text{ m}}$！因此严禁单看全集均值下结论，必须查看交互切片（如 WOMD Interactive split）与分位数尾部。
2. **缺失帧掩码的宏平均 vs 微平均偏差**：目标在中途驶出视野导致有效真值帧数不等时（如样本甲仅 $5$ 个有效点、平均误差 $4.0\text{ m}$；样本乙满 $30$ 个有效点、平均误差 $1.0\text{ m}$），“先算每车平均再对车取平均（Macro，$2.50\text{ m}$）”与“把所有有效点混在一起求总平均（Micro，$\frac{5\times 4 + 30\times 1}{35} = 1.43\text{ m}$）”结果迥异，复现对比必须严格对齐评测脚本版本。

---

- **对应导论章节**：[第五章 别人接下来会怎么走：预测与交互](../book/index.md#chapter-05) · [第十章 怎样知道车开得更好：评测与证据](../book/index.md#chapter-10)
- **上一篇**：[048 分布外行为：陌生条件、置信度与检测](048-ood-behavior.md) · **下一篇**：[050 预测规划耦合：误差怎样改变决策](050-prediction-planning-coupling.md) · [返回百篇总目录](../catalog.md)
