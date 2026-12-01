# Agent 与协作约定

## 当前项目

本仓库在 UE5 虚拟环境复现和比较学界建图与定位方法；UE5 只作为实践/评分平台。GameScaling、Gamer、VLA 和游戏策略不进入目标或依赖；语义导航/路径规划为保留的历史实验。当前顺序以 docs/research-plan.md、docs/roadmap.md 和 docs/restart-2026-12-01.md 为准。

## 环境与操作

- 新会话、恢复或环境切换后，先只读确认主机名、OS、当前用户与工作目录，再核实实际工具路径和版本；不得推定另一台设备的环境。
- 先读 README、CONTRIBUTING、docs/repository-policy.md 和 docs/roadmap.md。
- 默认只做离线验证；训练、游戏输入、UE 采集、云资源、模型下载和长时间 GPU 任务需要对应的用户授权。
- 不复制权重、资产、游戏截图、真实数据、私人日志、论文全文或凭据到 Git；不要强制添加忽略文件。
- 不自动增加许可证。第三方代码、资产与模型分别核对授权。
- 区分已实现、离线测试、现场验收和规划；不把合同验证当成模型能力验证。
- 推理输入与评测真值隔离；训练期特权信息须单独声明，不能流入只允许玩家观测的评测。
- 改坐标、时间、标定、输入模态或动作协议时，同步 docs/data-contract.md 和相应测试。
- 完成前运行 README 的测试命令、`python scripts/validate_project.py`、`python scripts/sync_engineering.py`、`python scripts/check_repository.py`、`git diff --check`，报告跳过和平台限制。
- 共享工程文件按 engineering/manifest.json 管理；修改后按 docs/shared-engineering.md 升版并校验，不能靠兄弟仓库的未提交代码才能运行。

## 资产与独立推进

- 原神/蒙德场景源包、独立 UE 副本、旧数据、模型、代码、负结果与教学记录原地保留；转向不构成删除、覆盖或公开资产的授权。
- 两项目分别维护环境、数据、输出、计划与 PR，不使用兄弟仓库未提交文件作为依赖。共享设备的 GPU/UE 重任务使用既有锁或明确互斥时段。
- 研究进展同步面向初学者的解释，说明原因、术语、操作、结果、失败与未完成项；计划变更不追溯改写历史结论。
