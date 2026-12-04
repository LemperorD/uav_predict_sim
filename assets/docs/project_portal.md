# 项目门户维护与 GitHub Pages 发布

门户将仓库现有资料组织为使用与复现、研究文档、API 与方法、实验与数据、文献与引用、配置、源码与脚本、历史计划。页面不要求安装运行环境，全文搜索包含文档、数据字段与接口源码。

## 页面与源文件

| 文件 | 用途 |
| --- | --- |
| `index.html` | 完整门户，兼容 Windows 双击与 GitHub Pages |
| `scripts/build_project_portal.py` | 扫描资料、渲染 Markdown 并嵌入文本 |
| `scripts/portal/template.html` | 页面布局、样式、搜索和阅读器 |
| `scripts/portal/requirements.txt` | 生成阶段的 Markdown 依赖 |
| `scripts/build_predictor_docs.py` | 从当前源码生成预测器原理与 API 参考 |
| `scripts/build_reading_pack.py` | 更新题录、重建门户，打包便携阅读资料 |

维护 Markdown、报告和配置原文件，再运行生成器。不要手动修改生成的 HTML。生成器不使用文件修改时间，未改变内容时重复生成的结果相同。

## 更新步骤

```bash
python3 -m pip install -r scripts/portal/requirements.txt
# 若预测器接口有变化，先更新 API 文档
python3 scripts/build_predictor_docs.py
python3 scripts/build_project_portal.py
python3 scripts/build_project_portal.py --check
```

将新增资料、修改的源文件和生成的 `index.html` 一起提交。`--check` 仅检查门户是否与现有输入一致，不写文件。

若还需要 Windows 阅读包：

```bash
python3 scripts/build_reading_pack.py
```

阅读包包含门户引用的全部收录资源，不会把新门户覆盖回旧论文入口。新生成的资源会自动进入分类列表；首页精选入口维护在模板内。

## GitHub Pages

根目录的 `.nojekyll` 使 GitHub Pages 直接发布静态文件，也保留 `__init__.py` 等下划线开头的接口源码。

本仓库使用根目录静态 HTML，无需 Node、Jekyll 模板或在线 Markdown 渲染服务。在 GitHub 仓库 Settings → Pages 中，若采用 Deploy from a branch，将发布分支的目录选择为 `/(root)`。推送后由 GitHub Pages 发布，根地址进入 `index.html`。

所有内部文件使用相对路径，支持仓库项目站点的子路径。若已使用自定义 Actions 发布流程，确保产物中包含根目录的 `index.html`、`assets/` 和门户引用的 `src/` / `scripts/` 文件；不要只上传 HTML。

可分享文档或小节直达链接，例如 `index.html#file=assets%2Fdocs%2Fpredictors.html&anchor=contracts`。API 手册和论文题录在门户内展开，可按目录跳转或搜索本页内容。搜索框在当前分类中进行全文匹配，“全部资料”可以跨分类查询。图表直接预览；JSON 支持字段查找；CSV 支持前 100 行表格预览；其他源码以纯文本显示。

## 发布范围与实验含义

`outputs/` 不随 Git 发布。原始飞行、权重、检查点和逐步预测可按实验文档在本地生成。门户只公开 `assets/reports/` 等已归档资料，不把本地未提交的 480 MB 运行输出加入网站。

传统方法复杂机动实验与九项正式 baseline 使用各自的协议。先阅读对应报告中的输入、采样、历史窗口、时域、划分和统计约定，再解释误差。历史报告按原文呈现，不合并为跨协议排名。

浏览器可以阅读文档、检索和下载资料；训练、仿真、ROS、在线推理需要本地环境。页面采用静态相对资源，不需要访问第三方 CDN；在线文献来源仍需网络。
