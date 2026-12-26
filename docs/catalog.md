# 百篇专题总目录（001–100）

100 篇专题卡片按自动驾驶系统的十个技术模块分组，每组 10 篇，聚焦一个具体的物理约束、数学机制或工程评测边界。可配合[十二章系统导论](book/index.md)按需回查，也可直接按模块或关键字检索（陌生符号与单位见[核心术语与量纲速查](glossary.md)）。

---

## 一、场景建模与系统边界（001–010）

> **模块主问题**：在引入具体网络或滤波器之前，先把遮挡盲区、双向交互、开闭环反馈、现场与地图冲突、车身时空扫掠体积以及运行设计域（ODD）的系统级输入输出边界拆清楚。

1. [001 遮挡行人：系统全景](topics/001-occlusion.md)
2. [002 拥挤汇入：自己的动作改变旁车未来](topics/002-merging.md)
3. [003 回放与闭环：不同评测分别证明什么](topics/003-evaluation-loops.md)
4. [004 施工改道：为什么不是绕开几个锥桶](topics/004-construction.md)
5. [005 无保护左转：从距离判断到时空占用](topics/005-unprotected-left-turn.md)
6. [006 路口交通灯：从灯色到通行决策](topics/006-traffic-lights.md)
7. [007 紧急车辆：从警笛到完整事件响应](topics/007-emergency-vehicles.md)
8. [008 停车入位：车体、转向与换向约束](topics/008-parking.md)
9. [009 雨雾夜间：观测退化与不确定性](topics/009-adverse-conditions.md)
10. [010 ODD：系统能力与运行条件](topics/010-odd.md)

## 二、传感器物理与时空同步（011–020）

> **模块主问题**：相机透视投影、激光雷达脉冲飞行时间、毫米波多普勒频移各自测量什么物理量、漏掉什么维度，以及多传感器怎样在统一坐标系与同一参考时刻下对齐误差和协方差。

11. [011 相机成像：像素与深度信息](topics/011-camera.md)
12. [012 激光雷达：距离、采样与点云](topics/012-lidar.md)
13. [013 毫米波雷达：径向速度与多径](topics/013-radar.md)
14. [014 传感器融合：关联、权重与共同误差](topics/014-sensor-fusion.md)
15. [015 内参与外参：投影与坐标变换](topics/015-calibration.md)
16. [016 时间同步：配对时间差与结果年龄](topics/016-time-sync.md)
17. [017 运动畸变：逐点时间与自车补偿](topics/017-motion-distortion.md)
18. [018 车体与地图坐标：连续运动与全局修正](topics/018-coordinate-frames.md)
19. [019 不确定性与协方差：误差方向与相关性](topics/019-covariance.md)
20. [020 传感器布局：覆盖、遮挡与冗余](topics/020-sensor-layout.md)

## 三、三维感知与场景表征（021–030）

> **模块主问题**：如何将原始图像与点云组织成下游预测规划可消费的结构化信息——对比 2D/3D 检测框、跨帧身份跟踪、车道拓扑图、BEV 俯视特征网格、三态三维占用（Occupancy）与逐点场景流的信息保留与代价，并弥合平均感知指标（mAP/NDS）与驾驶后果的鸿沟。

21. [021 二维检测：框、类别、分数与候选筛选](topics/021-detection-2d.md)
22. [022 三维检测：位置锚点、尺寸与朝向](topics/022-detection-3d.md)
23. [023 多目标跟踪：关联、身份与状态更新](topics/023-tracking.md)
24. [024 可行驶区域：路面、车身与行为约束](topics/024-drivable-area.md)
25. [025 车道与道路拓扑：相邻、连接与冲突](topics/025-lane-topology.md)
26. [026 BEV：俯视网格、深度与信息边界](topics/026-bev.md)
27. [027 多视角特征融合：投影、可见性与聚合](topics/027-multiview-fusion.md)
28. [028 Occupancy：对象、占用与未知空间](topics/028-occupancy.md)
29. [029 场景流：逐点运动、对应与自车补偿](topics/029-scene-flow.md)
30. [030 感知评价：匹配、平均指标与驾驶后果](topics/030-perception-evaluation.md)

## 四、状态估计、定位与建图（031–040）

> **模块主问题**：卫星伪距、IMU 积分、轮速计与视觉/激光配准各有漂移或几何退化（如长直隧道/走廊）；通过卡尔曼滤波与因子图优化融合多源约束，区分离线高精地图与在线矢量化无图构建，并量化定位保护界（Integrity）。

31. [031 GNSS：伪距、时钟、几何与定位漂移](topics/031-gnss.md)
32. [032 惯性测量：比力、姿态与积分漂移](topics/032-inertial-measurement.md)
33. [033 轮速里程计：轮转、车辆几何与打滑](topics/033-wheel-odometry.md)
34. [034 卡尔曼滤波：预测、创新与协方差更新](topics/034-kalman-filter.md)
35. [035 因子图：变量、残差与轨迹联合修正](topics/035-factor-graph.md)
36. [036 视觉里程计与 SLAM：运动、地图与尺度](topics/036-visual-slam.md)
37. [037 激光定位：配准残差与几何退化](topics/037-lidar-localization.md)
38. [038 高精地图：几何、语义与更新时效](topics/038-hd-map.md)
39. [039 无图驾驶：地图依赖与在线道路表示](topics/039-mapless-driving.md)
40. [040 定位完整性：误差保护界与及时告警](topics/040-localization-integrity.md)

## 五、运动预测与多车交互（041–050）

> **模块主问题**：从运动学外推基线出发，建模多峰未来分布、目标意图与道路结构约束、多参与者联合相容性、以自车候选计划为条件的响应预测及博弈均衡假设，审视事后最优指标（$\text{minADE}_K$）与真实规划耦合之间的落差。

41. [041 运动学预测：恒速、加速度与转弯](topics/041-kinematic-prediction.md)
42. [042 多模态预测：未来分支、概率与评价](topics/042-multimodal-prediction.md)
43. [043 意图与目标：从线索到目标条件轨迹](topics/043-intent-goals.md)
44. [044 地图条件预测：道路结构与地图误差](topics/044-map-conditioned-prediction.md)
45. [045 联合预测：共同未来与条件分解](topics/045-joint-prediction.md)
46. [046 动作条件预测：自车计划与他车响应](topics/046-action-conditioned-prediction.md)
47. [047 博弈视角：最佳响应、均衡与合作假设](topics/047-game-theory.md)
48. [048 分布外行为：陌生条件、置信度与检测](topics/048-ood-behavior.md)
49. [049 预测指标：时间聚合与候选选择规则](topics/049-prediction-metrics.md)
50. [050 预测规划耦合：误差怎样改变决策](topics/050-prediction-planning-coupling.md)

## 六、运动规划与车辆控制（051–060）

> **模块主问题**：在有限实时预算内，利用状态机、图搜索、随机采样与带约束数值优化在时空冲突与风险下选出物理可行的参考轨迹，再经运动学/动力学模型、横纵向跟踪与滚动时域模型预测控制（MPC）克服执行偏差。

51. [051 行为规划：规则、候选与状态转换](topics/051-behavior-planning.md)
52. [052 搜索规划：状态空间、启发式与代价](topics/052-search-planning.md)
53. [053 采样规划：PRM、RRT 与 RRT*](topics/053-sampling-planning.md)
54. [054 优化规划：目标、约束与局部最优](topics/054-optimization-planning.md)
55. [055 时空规划：速度与动态冲突](topics/055-spatiotemporal-planning.md)
56. [056 风险规划：概率、后果与最坏情况](topics/056-risk-planning.md)
57. [057 车辆模型：运动学与动力学的边界](topics/057-vehicle-models.md)
58. [058 轨迹跟踪：横向和纵向控制](topics/058-trajectory-tracking.md)
59. [059 模型预测控制：滚动优化的机制](topics/059-model-predictive-control.md)
60. [060 舒适性与可执行性：平顺制动与约束耦合](topics/060-comfort-feasibility.md)

## 七、模仿/强化学习与端到端架构（061–070）

> **模块主问题**：剖析模仿学习的闭环状态分布偏移、强化学习奖励黑客、模块化与端到端的运行/监督/梯度三线分离，并逐一拆解 UniAD、BEVFormer、VAD、Alpamayo、驾驶 VLM/VLA 与世界模型的真实接口与失效条件（延伸精读见[前沿论文专栏](papers/drivezero.md)）。

61. [061 模仿学习：示范、条件与训练目标](topics/061-imitation-learning.md)
62. [062 分布偏移：误差累积与纠偏示范](topics/062-policy-distribution-shift.md)
63. [063 强化学习：奖励、价值与驾驶行为](topics/063-reinforcement-learning.md)
64. [064 模块化与端到端：接口、监督与梯度](topics/064-modular-end-to-end.md)
65. [065 UniAD：任务连接、规划与开环证据](topics/065-uniad.md)
66. [066 BEVFormer：空间采样、历史对齐与时间融合](topics/066-bevformer.md)
67. [067 VAD：向量化场景、查询交互与训练约束](topics/067-vad.md)
68. [068 Alpamayo：文字理由与连续动作专家](topics/068-alpamayo.md)
69. [069 驾驶 VLM 与 VLA：问答、动作与反馈接口](topics/069-vlm-vla.md)
70. [070 世界模型：动作响应、误差累积与策略评价](topics/070-world-models.md)

## 八、闭环仿真与安全评测（071–080）

> **模块主问题**：拆解碰撞归责启发式、TTC 恒速假设、路线进度与滤波后舒适度阈值、长尾场景覆盖与零失败二项统计上界、仿真器保真度缺口，深入 nuPlan 与 Bench2Drive 的状态推进源码与加权/相乘计分协议，建立结构化安全论证（Safety Case）与 SOTIF 边界。

71. [071 碰撞指标：几何、去重、分类与分母](topics/071-collision-metrics.md)
72. [072 TTC：运动假设、对象筛选与无穷大](topics/072-ttc.md)
73. [073 通行效率：路线进度、完成率与超时](topics/073-progress-efficiency.md)
74. [074 舒适性评分：采样、滤波、导数与阈值](topics/074-comfort-metrics.md)
75. [075 场景覆盖：组合、分层与零失败边界](topics/075-scenario-coverage.md)
76. [076 仿真保真：传感器、动力学、行为与事件](topics/076-simulation-fidelity.md)
77. [077 nuPlan：输入、闭环、交通响应与聚合分数](topics/077-nuplan.md)
78. [078 Bench2Drive：传感器闭环、路线分数与能力评价](topics/078-bench2drive.md)
79. [079 安全案例：主张、论证、证据与剩余风险](topics/079-safety-case.md)
80. [080 功能安全与 SOTIF：故障、功能不足和触发条件](topics/080-functional-safety-sotif.md)

## 九、数据闭环与车端实时工程（081–090）

> **模块主问题**：模型走出离线实验表进入实车运行必须跨越的工程闭环——长尾场景挖掘、4D 自动标注未来信息与误差传播、按行程/地理隔离防数据泄漏、合成数据分布迁移、车端 INT8 量化与显存带宽账本、排队造成的结果陈旧、传感器降级切换、多组件发布回归与远程协助容量限制。

81. [081 数据闭环：从道路问题到独立能力证据](topics/081-data-loop.md)
82. [082 场景挖掘：查询、时间定位、对象关联与筛选盲区](topics/082-scenario-mining.md)
83. [083 标签与自动标注：完整框、未来信息与误差传播](topics/083-labeling.md)
84. [084 数据切分与泄漏：事件、时间、地图与独立评价](topics/084-data-splits.md)
85. [085 合成数据：生成条件、标签一致性与真实迁移](topics/085-synthetic-data.md)
86. [086 车端推理：计算、内存、量化与部署边界](topics/086-onboard-inference.md)
87. [087 实时链路：排队、时钟与结果新鲜度](topics/087-realtime-latency.md)
88. [088 故障降级：剩余能力、控制切换与处置结果](topics/088-degradation.md)
89. [089 发布回归：版本组合、场景退步与证据继承](topics/089-release-regression.md)
90. [090 远程协助：信息权限、响应延迟与运营容量](topics/090-remote-assistance.md)

## 十、产品形态、统计口径与论文核查（091–100）

> **模块主问题**：用前九个模块的技术标尺审视真实世界的产品与文献——严格区分 L2 持续监督辅助与 L4 限定区域无人运营的职责和暴露量分母，复算公开事故统计与 Robotaxi 单车单位经济（UE）账本，建立从论文架构图、消融表到技术新闻主张的硬核核查清单。

91. [091 辅助驾驶与 Robotaxi：人的职责、ODD 与产品边界](topics/091-product-roles.md)
92. [092 Waymo 安全统计：事件、分母、基准与不确定性](topics/092-waymo-safety-statistics.md)
93. [093 Tesla：监督条件、遥测事件与比较基准](topics/093-tesla-supervision-statistics.md)
94. [094 中国乘用车辅助驾驶：手册与功能状态](topics/094-china-adas-manuals.md)
95. [095 中国 Robotaxi：测试、示范与运营证据](topics/095-china-robotaxi-permits.md)
96. [096 商业化成本：单车经济与公司利润](topics/096-unit-economics.md)
97. [097 规模扩张：新城市、新车型与新条件](topics/097-scaling.md)
98. [098 论文阅读：总图、消融与结论边界](topics/098-reading-papers.md)
99. [099 技术新闻：演示、性能与开放状态核查](topics/099-checking-news.md)
100. [100 领域总图：三个场景连接全部知识](topics/100-domain-map.md)
