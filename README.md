# 自动驾驶入门

车为什么在遮挡处减速，一张图像又怎样变成轨迹？这里面向零基础中文读者，用十二章主书、三份完整算例、基础与论文导读、100 篇专题解释驾驶闭环，以及怎样判断实验与产品信息。

- [GitHub Pages 阅读地址](https://estelledc.github.io/autonomous-driving-research/)
- [学习导航](docs/index.md)
- [研究底稿](docs/research/notes.md)
- [研究与维护约定](docs/contributing.md)

## 内容

从[主书第一章](docs/book/index.md#chapter-01)开始，[八阶段阅读路线](docs/start/reading-route.md)说明算例与论文在什么位置接入。无需预习、编程或先做测验；基础和[100 篇专题](docs/catalog.md)用于回查。

最新正文于 2026-10-08 同步发布，包括观测到控制、九参数网络训练、从输入到论文三份算例，以及 DriveZero、ReCogDrive、FIVE-VLA、DriveLaW / ReWorld 导读。原有[十章专题分组](docs/course/index.md)保留。

材料尚未经过零基础读者完整试读，发布与材料准备不代表学习者掌握。

内容整理于 2026-09-19，独立仓库建立于 2026-09-20。产品与论文结论以各篇来源日期为准；未开展训练、仿真或实车验证。

## 本地运行

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
mkdocs serve
```

## 验证与发布

```sh
mkdocs build --strict
```

使用 [Material for MkDocs](https://squidfunk.github.io/mkdocs-material/publishing-your-site/) 构建。启用 GitHub Pages 时，将发布源设为 GitHub Actions。配置生效后，推送到 main 会触发构建和发布。Pull Request 只构建，不发布。

内容源为 Markdown。`docs/book/` 保存主书，`docs/examples/` 保存完整算例，`docs/foundations/` 保存阅读基础，`docs/papers/` 保存论文导读与补充介绍，`docs/intro/` 保存简短概览，`docs/references/` 保存来源与核读范围。`docs/start/` 保存路线及早期基础页，`docs/course/` 保留专题分组，`docs/topics/` 保存专题正文，`docs/assets/` 保存必要图表。`site/` 是构建生成的页面，不提交到 Git。论文 PDF 指向 arXiv 固定版本，不在仓库重复托管。

第三方论文与图表的版权归原作者。每篇笔记保留来源，并说明结论在什么条件下成立、还有哪些问题未经验证。
