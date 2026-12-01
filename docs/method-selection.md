# S0 方法选型（2026-12-01）

结论：冻结 **MASt3R-SLAM 为主方法，VGGT-SLAM 2.0 为后备**。先做单目 RGB 定位与稠密点图复现；MonoGS 留到 S3，不同时搭建第三套框架。S0 是资料与输入合同审计，尚无 R1 官方样例或 R2 UE 结果。连续输入资格为阻塞，见 [输入审计](input-readiness.md)。研究独立于 Gamer/GameScaling。

## 检索范围与版本

执行状态更新：主方法与后备保持不变。后续R1首窗已准备独立环境和官方制品，实际GPU跨进程控制失败，尚未得到完整SLAM运行结果；详见[R1执行记录](r1-compatibility.md)。这属于平台兼容性证据，不能用于比较两种方法的定位质量。

查阅日为 2026-12-01；“近一年”指 2025-12-01 至查阅日。检索词包括 MASt3R-SLAM、VGGT-SLAM 2.0、2026 monocular SLAM foundation model、AIM-SLAM。只以作者论文、项目页和官方仓库作为选型证据；这是一轮有界筛选，不是穷尽综述或最新最优排名。2024/2025 方法保留作成熟参照，不能冒充近一年新论文。

| 候选与原论文版本 | 官方实现的冻结提交 | 判断 |
|---|---|---|
| MASt3R-SLAM，[arXiv 2412.12392v2](https://arxiv.org/html/2412.12392v2)、[CVPR 2025 正式版](https://openaccess.thecvf.com/content/CVPR2025/html/Murai_MASt3R-SLAM_Real-Time_Dense_SLAM_with_3D_Reconstruction_Priors_CVPR_2025_paper.html) | [e6f4e3d474fad0e11f561482012be864ba8c3f17](https://github.com/rmurai0610/MASt3R-SLAM/tree/e6f4e3d474fad0e11f561482012be864ba8c3f17)，main，2025-11-09 | 主方法：逐帧跟踪、回环与重定位路径较明确，已知内参可用，便于先建立审计链 |
| VGGT-SLAM 2.0，[2601.19887v2](https://arxiv.org/html/2601.19887v2)，2026-01-30，RSS 2026 | [35327ac28b7d193df9ccc39ba6346052bb6f1207](https://github.com/MIT-SPARK/VGGT-SLAM/tree/35327ac28b7d193df9ccc39ba6346052bb6f1207)，main，2026-06-29 | 后备：近期工作，代码已公开；以子图批次输出，内存及延迟需独立验收 |
| AIM-SLAM，[2603.05097v3](https://arxiv.org/abs/2603.05097v3)，2026-03-28，ICRA 2026 | [adb82fa3422524743c232196fb49027b2102bc4c](https://github.com/url-kaist/aim-slam/tree/adb82fa3422524743c232196fb49027b2102bc4c)，2026-10-21 | 近期多视图自适应关键帧方案；官方仓库仍只有待发布 README，无可执行实现，排除首轮 |
| MonoGS / Gaussian Splatting SLAM，[2312.06741v2](https://arxiv.org/abs/2312.06741v2)，2024-04-14，CVPR 2024 | [6c9254c319d8bff5caeef65259e6bb0941a9b9f6](https://github.com/muskie82/MonoGS/tree/6c9254c319d8bff5caeef65259e6bb0941a9b9f6)，main，2024-05-13 | S3 地图表示参考；不作为本轮后备定位框架 |

提交号通过 GitHub commits/main 元数据回读，时间为提交时间，不是论文发表时间。固定提交及其内含子模块引用，不随 main 自动升级。VGGT-SLAM 官方 main 已是 2.0，version1.0 分支才是原版；不可把原版 SL(4) 结论和 2.0 图优化混写。2.0 论文中的“将发布代码”是投稿时状态，查阅日官方仓库已有实现。另检索到 [VGGT-SLAM++ 的 CVPR 2026 Workshop 原文入口](https://openaccess.thecvf.com/content/CVPR2026W/VOCVALC/html/Mandal_VGGT-SLAM_CVPRW_2026_paper.html)，PDF 获取返回 403，未完成实现/许可核验，保留线索而不纳入可运行候选。

## 模态、因果性和资源

| 方法 | 算法实际观测与假设 | 资源/平台证据与本项目限制 |
|---|---|---|
| MASt3R-SLAM | 单目 RGB；中心相机，可使用独立内参。两视图先验、逐帧跟踪、历史关键帧回环及全局优化；不要求传感器深度或 IMU。校准单目仍不能据此宣称米制尺度可靠 | 论文 §4：i9-12900K、RTX 4090，最长边 512；约 15 FPS 是作者条件，非本机成绩。官方安装为 Python 3.11、PyTorch 2.5.1、匹配 CUDA 与自定义扩展，主要测试 Ubuntu；WSL 有单独 windows 分支建议，切分支将改变冻结版本，必须另记录。未找到权威最低显存值，不承诺 12 GiB 可用 |
| VGGT-SLAM 2.0 | 未标定 RGB，多帧 VGGT 子图及重叠帧对齐；不使用外部深度/IMU。等子图收齐才输出，其中较早帧用了同一子图内较晚图像；有在线入口，但不能称零等待逐帧定位 | 论文 §V-F：3090、16 帧子图约 8.4 FPS；Jetson Thor 4 帧子图约 3.5 FPS。最低显存未明确；默认子图不能凭本机容量推定可用。官方 Python 3.11、bash 安装、GTSAM 等依赖；原生 Windows 未在本项目验收 |
| AIM-SLAM | RGB，VGGT、多视图选择、Sim(3) 联合优化与回环；作者称支持 ROS | 无公开可执行代码和安装合同，权重组合、代码许可及最低资源未核实，不能安排 R1 |
| MonoGS | 校准单目/RGB-D，立体入口为实验性；在线优化高斯地图，不要求预先给定相机真值 | 官方主分支测试 Ubuntu 18.04/20.04、PyTorch 1.12.1、CUDA 11.x，实验使用 RTX 4090；最低显存未明确。旧依赖在本机新 GPU 上能否编译/运行未知 |

资源证据见各行原论文及固定提交的 README；数字是论文/作者报告。VGGT 的整段多视图前馈重建与 SLAM 子图增量不是同一运行模式，整序列优化另列为离线，不参与在线排名。文件回放快于采集不等于端到端实时。

本机只读确认：LAPTOP-8GS4N5SG，Windows 10.0.26200，Core Ultra 9 275HX，约 31.4 GiB RAM，RTX 5070 Ti Laptop，nvidia-smi 报 12227 MiB、驱动 592.27。WMI 的 AdapterRAM 截断值不用于显存判断。当前 Python 3.14.3 不是上述官方环境；新 GPU 架构、自定义 CUDA 内核、旧 PyTorch 组合均未验收。本轮没有创建模型环境、初始化 CUDA 或运行模型。后续环境准备须单独授权，不能直接执行会联网安装的上游脚本。

## 代码、权重和授权分别核对

- MASt3R-SLAM [代码许可](https://github.com/rmurai0610/MASt3R-SLAM/blob/e6f4e3d474fad0e11f561482012be864ba8c3f17/LICENSE.md)为 CC BY-NC-SA 4.0。官方 README 提供 MASt3R_ViTLarge_BaseDecoder_512_catmlpdpt_metric.pth、retrieval_trainingfree.pth 和 retrieval_codebook.pkl 三项下载入口；只核对入口，未下载或验证字节哈希。[MASt3R 权重说明](https://github.com/naver/mast3r#checkpoints)及 [CHECKPOINTS_NOTICE](https://github.com/naver/mast3r/blob/main/CHECKPOINTS_NOTICE)另要求遵守训练数据许可，含 MapFree 等限制，不能只看代码的 NC 标记就认为权重手续已完成。
- VGGT-SLAM 2.0 本体为 [BSD-2-Clause](https://github.com/MIT-SPARK/VGGT-SLAM/blob/35327ac28b7d193df9ccc39ba6346052bb6f1207/LICENSE)；[VGGT_SPARK](https://github.com/MIT-SPARK/VGGT_SPARK/blob/main/LICENSE.txt)和 [VGGT-1B 权重卡](https://huggingface.co/facebook/VGGT-1B)是 CC BY-NC 4.0，不能用本体 BSD 覆盖它们。[回环代码](https://github.com/MIT-SPARK/VGGT-SLAM/blob/35327ac28b7d193df9ccc39ba6346052bb6f1207/vggt_slam/loop_closure.py)还依赖 dino_salad.ckpt；[SALAD fork 代码](https://github.com/Dominic101/salad/blob/main/LICENSE)为 GPLv3。基础 VGGT 和检索权重有公开来源，但完整依赖 revision、权重 SHA-256 与逐项权重许可仍须 R1 前登记。setup.sh 还会安装可选 Perception Encoder/SAM3，本项目不启用 open-set 语义功能；未来需要单独的最小依赖安装方案。
- MonoGS 使用 [自定义学术/非商业内部研究许可](https://github.com/muskie82/MonoGS/blob/6c9254c319d8bff5caeef65259e6bb0941a9b9f6/LICENSE.md)，不是 MIT/BSD；还须逐项检查 rasterizer 等子模块条款。核心按序列优化地图，无统一主网络预训练权重下载步骤；这不等于所有依赖免许可约束。
- AIM-SLAM 未发布代码、权重清单与相应许可；论文/网页的公开访问不能代替软件许可。

本仓库不复制第三方代码、权重或论文全文，不新增本项目许可证。以上是来源与约束登记，不宣称完成法务授权。运行前保存全部依赖 commit、下载来源、条款版本、权重哈希；未核实项是 R1 门槛。

## 选型理由与切换规则

主方法具有逐帧跟踪和明确的已知标定入口，适合先学习、复核定位失败与地图更新。两视图处理相对多视图批次更便于从小序列诊断，这是工程判断，不是已测显存优势。后备保留一项 2026 方法及不同的子图路线；AIM-SLAM 尚不能复现，MonoGS 会引入另一套地图优化与旧平台适配，均不适合并行铺开。

先验收主方法 R1；若权重条款无法满足、GPU 扩展不能在独立环境构建，或固定资源预算下持续 OOM/不可输出原生轨迹，记录失败后以单独 PR 切换后备。不得按 UE 测试集 ATE 选择方法。后备也不满足则保持阻塞，不自动扩展框架名单。发生切换须重冻配置与模态，不删除主方法失败。

## 冻结评测与预算（待 S1 实现，不是已有 schema）

首批已准入连续序列为 **空集**。待采集开发/测试条件见输入审计；原数据冻结为输入诊断集，不拿静态重渲染填补 R2。先官方样例 R1，再控制场景 UE R2，最后城市扩展；本次不执行。

- 主轨为 RGB-only：MASt3R-SLAM 使用独立内参，VGGT 后备保持原生自标定，分别披露标定条件；当前 ORB runner 只有 RGB-D，S1 必须新增并验收 RGB 基线适配后才能宣称同模态比较。已有 RGB-D ORB/VO 单列，不能用更多观测的不等预算结果排名。
- 固定采集分辨率 640×480；主方法按官方预处理到最长边 512，保留 resize/crop 与 K 变换，后备按其原生预处理记录。不用真值裁图/挑帧。权重冻结，不做训练；调参仅用开发路线，测试配置一次冻结。
- 计划每序列运行 3 次、种子 0/1/2；随机性还包括线程调度，重复运行不是独立新场景。本机单任务预算 10 GiB 峰值显存、24 GiB RAM、600 秒 wall/序列，包含初始化并另报初始化耗时；超限、OOM、崩溃和无轨迹全部保留为失败。此为项目上限，不是官方最低资源声明；R1 需核实可行性，变更须先记录，不按测试成绩放宽。
- 主指标：ATE RMSE、1 秒 RPE（平移/旋转）、有效定位帧/全部交付 RGB 帧、初始化/丢跟踪/重定位次数与耗时；回环前后轨迹另存。单目每连续地图单独 Sim(3) 对齐，尺度因子与漂移另报，不拼接丢失段；RGB-D 用 SE(3)，Sim(3) 仅为诊断。时间关联容差计划 20 ms，拒绝跨丢帧长间隔插值。评测拟合帧与关联比例必须输出。
- 地图精度、完整度及 F-score 计划固定 5 cm/10 cm 阈值，单目地图沿用轨迹同一变换，不再为地图单独拟合；只比较冻结可见表面范围，未观察区域单列。渲染质量不替代几何质量。阈值/可见范围计算在 S1 版本化后方可评分。
- 所有计划运行均进入分母，包括零帧、缺产物和超时；ATE 无法计算填 null 并说明原因。逐序列结果先于聚合，3 次运行的离散程度不冒充多场景统计置信度。输出原生状态、原始轨迹/点图哈希、峰值内存/显存和总 wall；子图积累等待计入延迟，另报最终回环优化结果，不用最终轨迹冒充当时的因果估计。

S0 只冻结研究决策；S1 才修改实验 schema、适配器和评分合同并配测试。历史导航协议与结论不变。

## 当前选型执行规则（S1c后调整）

主选/后备与冻结参考版本不变，执行顺序以[研究计划](research-plan.md#s1c后计划调整2026-12-01issue-50)为准：先限时验证主方法R1，不等待UE输入全部验收。兼容修改必须保存patch及实际依赖，不能冒充原样构建；窗口内未解决则交付阻塞原因和后续依据。后备仍须单独核查，不因主方法阻塞就推定其能在本机运行。

现有自研RGB VO只作诊断基线。正式同模态比较在R1最小运行之后仅选择一套成熟SLAM基线，优先核对ORB-SLAM3的RGB模式；当前RGB-D适配不表示RGB已验收。未新增方法运行或改动S0历史结论。

## S1c后的R1静态复核

主选和后备不变。当前RTX5070Ti Laptop为sm_120，冻结MASt3R-SLAM扩展显式架构只有sm_60–86且无PTX；
默认构建不覆盖本机。Python、工具链、配对检索制品摘要及训练数据条款仍需独立准备。
详见带官方固定源码链接的[R1核查](r1-readiness.md)；本轮未下载、安装或运行方法，不把静态阻塞写成实测失败。
