# 自动驾驶入门

车为什么在遮挡处减速，又怎样在拥挤车流里汇入？这里面向零基础中文读者，用基础导读、十章课程和 100 篇专题解释自动驾驶的工作过程，以及怎样读懂相关论文和产品信息。

- [GitHub Pages 阅读地址](https://estelledc.github.io/autonomous-driving-research/)
- [学习导航](docs/index.md)
- [研究底稿](docs/research/notes.md)
- [研究与维护约定](docs/contributing.md)

## 内容

从[零基础导读](docs/start/index.md)进入[十章课程](docs/course/index.md)，每章提供导入、阅读目标及参考练习。数学、模型和术语页用于补前置知识；已有具体问题时查[全部专题](docs/catalog.md)。

课程组织更新于 2026-09-21，尚未经过零基础读者完整试读。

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

内容直接维护在 Markdown 中。`docs/start/` 保存基础导读，`docs/course/` 保存章节组织与练习，`docs/topics/` 保存专题正文，`docs/assets/` 保存必要图表，`site/` 是构建生成的页面，不提交到 Git。论文 PDF 指向 arXiv 原文，不在仓库重复托管。

第三方论文与图表的版权归原作者。每篇笔记保留来源，并说明结论在什么条件下成立、还有哪些问题未经验证。
