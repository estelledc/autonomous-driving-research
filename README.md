# 自动驾驶技术学习站

传感器只能拿到带噪声、有遮挡、晚了几十到几百毫秒的局部观测，车辆却必须在满足轮胎附着与转向几何约束的前提下，在动态车流里每秒十余次算出可执行的轨迹与控制指令。

本站按这一条真实工程闭环组织内容，从物理测量、刚体变换、状态估计、BEV/三维占用表征、交互预测、运动规划与反馈控制，一路推演到端到端网络、视觉-语言-动作（VLA）模型、世界模型与闭环安全评测。每块内容坚持讲清**物理/工程矛盾、输入输出量纲与张量维度、不跳步的算例或公式推导、一手论文/开源代码锚点，以及方法失效边界**。

- 在线阅读：<https://estelledc.github.io/autonomous-driving-research/>
- 站点入口：[技术全景与选读路线](docs/index.md)
- 快速检索：[百篇专题总目录](docs/catalog.md) · [核心术语与量纲速查](docs/glossary.md)

## 内容结构

全站分为四个板块，可按主线顺读，也可直接按眼前问题检索单篇：

1. **十二章主线与算例**
   - [十二章系统导论](docs/book/index.md)：沿感知、定位、表征、预测、规划、控制、模型训练、端到端架构与系统评测展开完整技术链条。
   - [三份端到端手算算例](docs/examples/observation-to-control.md)：固定具体数值，分别手算“相机像素 → 车体/地图坐标 → 停车轨迹与速度反馈”“九参数神经网络前向、交叉熵与反向传播梯度核对”“图像块 Q/K/V 注意力 → 轨迹回归 → 扩散策略优势加权更新”。
   - [数学建模基础](docs/foundations/math-and-state.md)与[六个工程现场定量推演](docs/foundations/business/index.md)：聚焦制动时延预算、$SE(2)/SE(3)$ 坐标变换、卡尔曼方差融合、特征归一化与泄漏、多模态期望代价、上线分组退步与数据年龄。
2. **百篇专题检索（`001`–`100`）**
   - 见[百篇专题总目录](docs/catalog.md)，按场景与系统边界、传感器物理与时空同步、三维感知与表征、定位与建图、运动预测与交互、运动规划与控制、端到端与学习方法、闭环仿真与安全评测、数据闭环与车端工程、产品统计与论文核查十个模块编排。
3. **前沿论文精读**
   - 单篇深度拆解（固定 arXiv 版本原图、公式与消融表复算）：[DriveZero](docs/papers/drivezero.md)、[ReCogDrive](docs/papers/recogdrive.md)、[FIVE-VLA](docs/papers/five-vla.md)、[DriveLaW 与 ReWorld](docs/papers/drivelaw-reworld.md)，以及配合阅读的[经典基石与前沿对读（DAgger / DDPM / World Models）](docs/foundations/foundations-to-frontiers.md)。
   - 专题方法横评：[驾驶 VLA 架构演进](docs/papers/xiaomi-vla.md)、[三维重建与多模态生成世界模型](docs/papers/xiaomi-worldmodel.md)、[自然语言场景挖掘与风险合成数据](docs/papers/xiaomi-data.md)。
4. **核心术语与编写规范**
   - [核心术语与量纲速查](docs/glossary.md)：汇总坐标系、状态量、损失函数与评测指标的物理定义、典型公式与单位。
   - [编写与核验规范](docs/contributing.md)：正文五要素标准、一手来源引用要求与本地构建检查流程。

## 本地构建与校验

依赖 Python ≥ 3.10 与 [Material for MkDocs](https://squidfunk.github.io/mkdocs-material/)。推荐使用 `uv` 创建虚拟环境：

```sh
uv venv --python 3.12 .venv
uv pip install -r requirements.txt
.venv/bin/mkdocs serve
```

也可使用标准 `venv`（需确保 `python3 --version` ≥ 3.10）：

```sh
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/mkdocs serve
```

构建与严格断链校验：

```sh
.venv/bin/mkdocs build --strict
```

## 目录说明

- `docs/book/`：十二章系统导论正文
- `docs/examples/`：三份完整数值手算算例
- `docs/foundations/`：数学/模型基础、经典论文对读及 `business/` 六个工程现场推演
- `docs/topics/`：`001`–`100` 百篇技术专题卡片
- `docs/papers/`：前沿论文原图/原表精读与方向对比
- `docs/assets/`：原论文裁切图表（`.webp`）与公开统计复算脚本
- `docs/index.md`、`docs/catalog.md`、`docs/glossary.md`：首页路线、专题总表与术语量纲速查

第三方论文、开源代码文档及裁切图表的版权归原作者所有，各篇均保留固定版本出处与适用条件说明。
