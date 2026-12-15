# 自动化实验工况插件目录 (`experiments/`)

本目录存放 **PMSM Workbench** 内置的通用标准自动化实验脚本，同时也是第三方用户编写自定义工况的官方范本。

## 如何使用自定义工况（无需修改软件本体）

1. 将本目录中的 [`exp_speed_step_response.py`](exp_speed_step_response.py) 复制到你电脑上的**任意本地文件夹**（例如你的电机工程目录下的 `my_experiments/`），重命名为 `exp_<你的工况名>.py`；
2. 按需修改子类名、`exp_id`、`param_specs()`、`metric_columns()` 与 `run(ctx, params)`；
3. 打开 **PMSM Workbench**（macOS `.app` 或 Windows 安装版均可），连接 `CMD + DATA` 后切至 **「自动化实验」** 页，点击左侧 **「载入目录」** 选择你的文件夹即可加载并自动记住路径；
4. 后续每次修改脚本保存后，直接点击 **「↻ 重载」** 即可热更新生效，无需重启软件。

> 注：软件内置完整 Python 运行时与 `numpy`，外置脚本可直接导入标准库、`numpy` 以及 `from workbench.experiments.base import BaseExperiment, ExperimentContext, MetricColumn, ParamSpec`。
