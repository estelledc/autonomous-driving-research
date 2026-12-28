# 自动驾驶技术学习站

传感器只能拿到带噪声、有遮挡、晚了几十到几百毫秒的局部观测，车辆却必须在满足轮胎附着与转向几何约束的前提下，在动态车流里每秒十余次算出可执行的轨迹与控制指令。

本站按这一条真实工程闭环组织内容，从物理测量、刚体变换、状态估计、BEV/三维占用表征、交互预测、运动规划与反馈控制，一路推演到端到端网络、视觉-语言-动作（VLA）模型、世界模型与闭环安全评测。全站共 121 篇文档，每块内容坚持讲清**物理/工程矛盾、输入输出量纲与张量维度、不跳步的算例或公式推导、一手论文/开源代码锚点，以及方法失效边界**。

- 在线阅读：<https://estelledc.github.io/autonomous-driving-research/>
- 站点入口：[技术全景与选读路线](docs/index.md)
- 快速检索：[百篇专题总目录](docs/catalog.md) · [核心术语与量纲速查](docs/glossary.md)

## 内容结构

全站分为四个板块，可按主线顺读，也可直接按眼前问题检索单篇：

1. **首页与速查**
   - [技术全景与选读路线](docs/index.md)：六环节闭环接口总图、三条选读入口与高频问题直达表。
   - [核心术语与量纲速查](docs/glossary.md)：汇总坐标系、状态量、优化目标、损失函数与评测指标的物理定义、典型公式与单位。
2. **十二章主线、算例与工程现场**
   - [十二章系统导论](docs/book/index.md)：沿感知、定位、表征、预测、规划、控制、模型训练、端到端架构、评测统计与车端工程展开完整技术链条。
   - 三份端到端手算算例：[从相机像素到制动反馈](docs/examples/observation-to-control.md)、[九参数网络前向与反向传播](docs/examples/neural-network-training.md)、[图像块注意力与规划头梯度手算](docs/examples/from-input-to-paper.md)。
   - [六个工程现场定量推演](docs/foundations/business/index.md)：聚焦制动时延与建压预算、$SE(3)$ 坐标变换与速度解算、行人跟踪方差融合、特征归一化与统计泄漏、匝道汇入约束优化、上线分层回归与数据年龄。
3. **百篇专题检索（`001`–`100`）**
   - 见[百篇专题总目录](docs/catalog.md)，按场景与系统边界、传感器物理与时空同步、三维感知与表征、定位与建图、运动预测与交互、运动规划与控制、端到端与学习方法、闭环仿真与安全评测、数据闭环与车端工程、产品统计与论文核查十个模块编排。
4. **前沿论文精读**
   - 单篇深度拆解（固定 arXiv 版本原图、公式与消融表复算）：[DriveZero](docs/papers/drivezero.md)、[ReCogDrive](docs/papers/recogdrive.md)、[FIVE-VLA](docs/papers/five-vla.md)、[DriveLaW 与 ReWorld](docs/papers/drivelaw-reworld.md)（经典架构 [UniAD](docs/topics/065-uniad.md)、[BEVFormer](docs/topics/066-bevformer.md)、[VAD](docs/topics/067-vad.md)、[Alpamayo-R1](docs/topics/068-alpamayo.md) 位于百篇专题第七模块）。
   - 专题方法横评：[驾驶 VLA 架构演进](docs/papers/xiaomi-vla.md)、[三维重建与多模态生成世界模型](docs/papers/xiaomi-worldmodel.md)、[自然语言场景挖掘与风险合成数据](docs/papers/xiaomi-data.md)。

## 本地构建与校验

依赖 Python 3.12（与 CI 部署环境一致，最低要求 Python ≥ 3.10）与 [Material for MkDocs](https://squidfunk.github.io/mkdocs-material/)。推荐使用 `uv` 创建虚拟环境：

```sh
uv venv --python 3.12 .venv
uv pip install -r requirements.txt
.venv/bin/mkdocs serve
```

也可使用标准 `venv`：

```sh
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/mkdocs serve
```

构建与严格断链校验：

```sh
.venv/bin/mkdocs build --strict -d /tmp/adr-build-check
```

## 内容编写与核验要点

新增或修订章节、算例、专题与论文笔记时需满足五项硬标准：写清具体场景矛盾、模块输入输出维度/量纲、可手算核对的算例或推导、固定版本原论文/官方文档/固定 commit 源码锚点，以及方法失效边界与工程代价；算例中的 Python 代码须实际运行验算与正文一致；提交前通过 `mkdocs build --strict` 校验全站零断链、无未挂载孤立页且 LaTeX/Mermaid 语法闭合。

## 目录说明

- `docs/book/`：十二章系统导论正文（保持 `#chapter-01`–`#chapter-12` 锚点稳定）
- `docs/examples/`：三份端到端数值手算算例
- `docs/foundations/business/`：六个工程现场定量推演
- `docs/topics/`：`001`–`100` 百篇技术专题卡片
- `docs/papers/`：前沿论文原图/原表精读与方向对比
- `docs/assets/`：原论文裁切图表（`.webp`）与公开统计复算脚本
- `docs/javascripts/`、`docs/stylesheets/`：MathJax 渲染配置与站点样式表

第三方论文、开源代码文档及裁切图表的版权归原作者所有，各篇均保留固定版本出处与适用条件说明。
