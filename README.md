# SITP UE5 Spatial Lab

**当前目标（2026-12-01）：在 UE5 虚拟世界中复现、比较学界建图与定位的前沿研究。** UE5 是可控实践与独立真值平台；不依赖 GameScaling、Gamer 或游戏策略。已有语义导航、局部规划和颜色标记实验保留为历史资产。

先读[研究计划](docs/research-plan.md)、[路线图](docs/roadmap.md)和[继续点](docs/restart-2026-12-01.md)。[S0选型](docs/method-selection.md)冻结主选MASt3R-SLAM、后备VGGT-SLAM 2.0；[S1c](docs/s1-route-capture.md)已实际采集两代三路线并独立回放，最新900对采样质量合格，弱VO跟踪205/200/97帧（各300）。全图边界误差、公开路线信息及失跟仍限制研究验收；学习式SLAM尚未运行，R1实际平台阻塞见下文。两个项目分别开发、评测和发布，不互相等待；共享机器的重任务互斥运行。

当前按[计划调整](docs/research-plan.md#s1c后计划调整2026-12-01issue-50)执行了首个R1兼容性窗口：已建立独立WSL环境、取得官方制品并准备1362张隔离RGB；小型CUDA跨进程控制实际失败，完整SLAM尚未启动。实际构建、资源、失败与下一步见[R1执行记录](docs/r1-compatibility.md)和[新手记录](docs/learning-record-2026-12-01-r1.md)。S1仍按采样、几何/来源、评价隔离、基线运行分项补齐；不以弱VO成绩作为R1前置条件，R2仍未准入。

原神/蒙德源素材、独立场景副本、采集、模型、旧代码与失败结果保留在原位置；不因转向删除或覆盖，也不上传 Git。

## 可复用的既有实现与证据边界

- **已有实现：**UE5 RGB-D 采集 C++ 源码、独立标定与输入检查、离线 VO/COLMAP/深度融合、ORB-SLAM3 顺序回放适配与评测；另有独立场景副本中的引擎 NavMesh/oracle 任务、局部监督语义目标搜索闭环，以及与搜索观测关联的静态位姿 RGB-D 回放。
- **已做的本地验收：**UE 5.8.2 原生模块编译、合成地面/墙体的导航与碰撞控制案例，以及本地静态场景的固定 oracle 回合。资产与原始结果不随仓库发布，其他设备和场景仍需独立验收。
- **观测几何与执行：**校准深度生成局部地面支持/障碍/未知网格，经独立 A*、连续足迹检查和实际 CharacterMovement 执行；已实现停止采图重规划与固定红/蓝视觉标记目标搜索。眼高、相机外参与引擎位姿的重置/动作监督均明确声明，保留全部未知、危险、规划和动作失败。
- **尚待实现与验证：**家具类别视觉识别、语义场景关系与跨场景泛化；实时连续 SLAM、地图生命周期和连续采样导航仍待验收。颜色标记控制不代表一般语义能力，引擎名称、标签、位置和 NavMesh 仅用于显式 oracle 或监督条件。

上文是已完成工作的历史边界，不是新任务队列。当前主线转为建图与定位；导航、规划与语义扩展保留，近期不继续扩展。

## 离线开始

推荐 Python 3.12；先确认本机 Git、Python 路径和版本。只克隆本仓库即可运行以下检查，不需要兄弟仓库、GPU、游戏、模型或 UE。

```powershell
git clone https://github.com/Ziran-Ziran/sitp-ue5-spatial-lab.git
cd sitp-ue5-spatial-lab
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements/dev.txt
.venv\Scripts\python.exe -m unittest discover -s tests -v
.venv\Scripts\python.exe -m unittest discover -s ue5/tools -p "test_*.py" -v
.venv\Scripts\python.exe scripts/validate_project.py
.venv\Scripts\python.exe scripts/sync_engineering.py
.venv\Scripts\python.exe scripts/check_repository.py
git diff --check
.venv\Scripts\python.exe ue5/tools/continuous_slam_input.py --design experiments/slam/s1-control-v1.json
```

Linux/macOS 将解释器路径换成 `.venv/bin/python`。部分链接权限或真实会话回归会明确跳过；UE 与 ORB C++ 编译需独立环境。

[S1a 连续输入合同](docs/s1-input-contract.md)已提供独立只读检查器。`experiments/slam/s1-control-v1.json` 是新的建图定位设计，使用上述 `--design` 校验；该阶段只提供合同；运行数据尚未绑定，基线未在 UE 验收。

[S1b 管线](docs/s1-offline-pipeline.md)提供显式连续生产者、CPU RGB VO、RGB派生、独立 ATE/RPE 评分和固定种子失败账本。UE 5.8.2 模块编译及60帧内置几何控制的完整链路已通过；实际8.36Hz、VO38/60跟踪，正式研究路线仍未验收。全部负结果见[采集记录](docs/continuous-capture.md)，概念解释见[S1新手记录](docs/learning-record-2026-12-01-s1.md)。

`experiments/*.json` 是**设计阶段的研究配置**，尚未绑定数据或训练/导航执行器；`validate_project.py` 只检查配置与数据边界，不启动实验。

可执行的本地 oracle 任务使用独立入口 `python scripts/navigation_experiment.py --help`，见[导航基线复现](docs/navigation-baseline.md)。它需要本机 UE 5.8、C++ 工具链和已登记的独立场景副本；不依赖 GameScaling、模型或真实客户端输入。

局部监督搜索入口为 `python scripts/semantic_search_experiment.py --help`。它在当前观测/记忆中选择语义目标，通过引擎路径实际移动；探索点、位姿和标签仍是明确的引擎监督，尚未使用视觉模型或观测估计的几何地图。

RGB-D 位姿回放入口为 `python scripts/render_replay_experiment.py --help`。它先验收颜色、深度、位姿和曝光控制，再按固定搜索帧导出独立视觉输入；这是离线重渲染，未把图像接入在线搜索策略。

深度几何离线探针入口为 `python ue5/tools/depth_grid_replay.py --help`，只读取隔离的 input 序列，不读取相邻的引擎评测目录。固定局部起终点的路径可用性与导航成功率分别报告。

`scripts/pitch_sweep_experiment.py` 为同一冻结源帧采集新的水平/45°/垂直向下静态视图；`ue5/tools/pitch_sweep_report.py` 比较单视图与三视图的局部路径。视角是明确的相对外参，不是假定历史相机曾实际转动。

`scripts/depth_path_experiment.py` 将冻结的深度局部路径经连续足迹检查后交给真实 CharacterMovement，保留全部规划/检查/执行失败。几何只读隔离深度，重置与动作反馈明确使用引擎位姿；该入口专门评测离线观察到实际运动的局部探针。

`scripts/online_depth_experiment.py` 进一步在本次实际运动后停下采 RGB-D，并比较初始路线与每至多一米重新观察/规划。它仍是引擎位姿监督下的几何局部任务，已验收受控观察反馈；没有视觉语义识别、估计定位或连续实时采样。

受控视觉类别入口 `scripts/visual_marker_experiment.py` 使用固定 HSV 红/蓝标记检测、光轴深度局部目标、深度路径和同一直接动作模块。类别来自 RGB，任务请求不含目标坐标；真值只在结束后独立评分。它面向可核验的颜色标记控制，家具识别与跨场景泛化仍未实现。

`scripts/city_marker_experiment.py` 将同一颜色目标链路放入独立城市覆盖场景，保留所有源位姿、颜色误选与几何/动作失败。原两规划条件均为 0/96；新增同一 legacy planner 的三米/一米视距现场对照也各为 0/96，零接触。一米增加移动与观察但未提高成功率；完整失败和构造诊断可复查，不能用中性控制场景成绩替代城市结果。

观测支撑面入口 `ue5/tools/support_plane_replay.py` 与 `depth_path_experiment.py --ground-model-pair` 比较同图水平/坡面几何。当前完整冻结路径实测为 8/48 与 10/48 到达、测量中均零接触；两项增量来自一个相同深度输入组，不能当独立样本或城市语义成功。直立胶囊净空、失败拟合与未知区域均保留，详见导航基线。

保存观测还可用 `scripts/marker_perception_diagnostics.py` 区分颜色、组件过滤与几何可见性代理；真值只留在评测侧。已知色标尺寸的离线消融损失了原有效关联，保留负结果，未接入在线策略。

`scripts/support_physics_experiment.py` 另提供独立坡面/净空物理控制：十个固定合成用例的水平/支撑面模型原执行合同成功为2/10与5/10，支撑面三项实际运动仍因原高度限制失败。低顶与斜顶的直接参考确有物理阻挡；未测量拒绝与刻意参考接触分开，不能解释为城市成功。

## 可选的本地场景

已提供[两项目本地场景接入](docs/local-scenes.md)：共用源素材登记，各自维护独立 UE 实验副本；素材与本机绑定不上传 Git，也不构成训练或导航已验收。

## 工程入口

- [架构与模块边界](docs/architecture.md)、[开发与平台限制](docs/development.md)
- [研究问题与实验设计](docs/research-plan.md)、[阶段路线图](docs/roadmap.md)
- [输入、时间、模态和评测协议](docs/data-contract.md)
- [分拆来源与本地数据处理](docs/migration.md)、[共享工程工具维护](docs/shared-engineering.md)
- [贡献指南](CONTRIBUTING.md)、[发布范围](docs/repository-policy.md)、[授权说明](NOTICE.md)

原始混合项目保留为历史来源，本仓库不复制其私人日志、论文资料、资产、数据和模型；公开源码按固定提交导出。
