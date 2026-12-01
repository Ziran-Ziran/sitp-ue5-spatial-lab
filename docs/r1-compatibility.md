# MASt3R-SLAM R1 首轮兼容性记录

**首窗结论：本机冻结栈在 CUDA IPC 处阻塞，完整官方 SLAM 未启动。** 独立环境、权重字节和实际 TUM RGB 输入已核验。两次小型 CUDA 控制均在子进程重建共享 CUDA 存储时失败，父进程完成参考计算。cuRoPE 首次编译失败，兼容修订后构建成功；随后 LieTorch 构建触及 8 GiB 限额，被 OOM 终止。无原生轨迹、UE5、R2、ATE、RPE 或逐帧跟踪覆盖结果。

本轮从 13:57:21 UTC 开始，最晚 15:57:21 UTC 结束，15:45 UTC 后停止新启动以留出取证和清理时间。准备、下载和构建都计入两小时窗口，扩展构建最多使用两个编译进程。按研究计划，单序列预算包括初始化、保存和清理，限时 600 秒、RAM 24 GiB、峰值显存 10 GiB。后备 VGGT-SLAM 2.0 没有启动。[研究计划](research-plan.md) · [运行前静态核查](r1-readiness.md)

## 冻结源码与独立环境

- 研究设备 LAPTOP-8GS4N5SG，Windows 11 / WSL2 Ubuntu 24.04.4 x86-64，GPU 为 RTX 5070 Ti Laptop，计算能力 12.0，驱动 592.27。独立前缀实装 CPython 3.11.14、`torch==2.7.1+cu128`、`torchvision==0.22.1+cu128`、CUDA 12.8.1 编译组件和 `nvcc` 12.8.93。保留 NumPy 1.26.4，使用 OpenCV 4.11.0.86、FAISS CPU 1.10.0 和 RealSense 2.55.1.6486。Torch 官方 CUDA 轮子与编译前缀分别固定，编译工具安装在本轮私有环境。上游 README 指定 Torch 2.5.1，本轮登记为 Blackwell 兼容变体。[PyTorch 2.7 发布](https://pytorch.org/blog/pytorch-2-7/) · [2.7.1 版本配对](https://pytorch.org/get-started/previous-versions/#v271) · [CUDA 12.8.1 官方组件清单](https://developer.download.nvidia.com/compute/cuda/redist/redistrib_12.8.1.json)
- 主源码冻结到 `e6f4e3d474fad0e11f561482012be864ba8c3f17`，对照上游 Git 树和 blob 校验。四条递归 gitlink 固定 MASt3R-SLAM 的 Eigen `bddaa99`、pyimgui `c79137d`、Dear ImGui `35b1148` 与 LieTorch 的 Eigen `824272c`。LieTorch 自身原始引用无提交约束，本轮另固定到 `e7df86554156b36846008d8ddbcc4d8521a16554`。五个依赖共核对 361 个 Git tree 和 4,328 个 blob 路径。兼容改动保存在私有工作副本，另记原始文件和补丁摘要。[MASt3R-SLAM 冻结源码](https://github.com/rmurai0610/MASt3R-SLAM/tree/e6f4e3d474fad0e11f561482012be864ba8c3f17) · [LieTorch 固定提交](https://github.com/princeton-vl/lietorch/commit/e7df86554156b36846008d8ddbcc4d8521a16554)
- 原始 SLAM 扩展 `setup.py` 显式指定的 GPU 架构止于 `sm_86`，且该列表没有 PTX。首轮兼容构建分别明确指定 SLAM 和 cuRoPE 的 `sm_120` 编译参数，两个脚本的这一轮差异只有架构列表。独立轮子环境与 ASMK、pyimgui、in3d 于约 15:09 UTC 完成离线安装或本地构建。CUDA 扩展仍有独立验收项。[冻结构建脚本](https://github.com/rmurai0610/MASt3R-SLAM/blob/e6f4e3d474fad0e11f561482012be864ba8c3f17/setup.py) · [cuRoPE 构建脚本](https://github.com/rmurai0610/MASt3R-SLAM/blob/e6f4e3d474fad0e11f561482012be864ba8c3f17/thirdparty/mast3r/dust3r/croco/models/curope/setup.py)

## 下载与环境准备的失败记录

| 尝试 | 观察结果及后续处理 |
| --- | --- |
| 首次引导、整包源码与 Git | 默认下载路径发生连接超时。重做引导仍有 TLS 超时和主源码归档截断。一次 Git 获取因低速超时退出。使用进程级连接设置与官方冻结树逐文件核验恢复主源码。 |
| 依赖源码归档 | 两份 Eigen 网页归档返回 HTTP 403，改用 GitLab 官方 API。LieTorch 的 Eigen 树元数据首次响应不完整，保留残片后重取。Dear ImGui 有 28 个归档文本因上游导出规则成为 CRLF，首轮 Git blob 检查停止，复核仅还原这些路径的 LF 并逐一通过。 |
| Python、轮子与依赖求解 | 初次 WSL 下载 `uv` 轮子只收到 4,960,509 字节后超时。后续从 CPython 源码构建私有解释器。一次运行时在线依赖求解超时。分阶段安装曾报告 Torch 的传递依赖缺失。15 份 NVIDIA 和 Triton 轮子从官方索引定位并验 SHA-256，配合同一私有环境中已有的 Torch 轮子完成离线安装。 |
| NAVER 和 TUM 大制品 | 主权重首次完整请求在 11,288,576 字节处结束，短于 2,754,910,614 字节。检索权重的完整请求成功。首轮区间下载结束时主权重和 TUM 仍有缺段。保留超时残片，对照 ETag、区间和摘要补齐尾段，完成拼装和本地 SHA-256。 |

## 制品与官方输入

下表是本机取得字节的本地 SHA-256。官方核查未发现四个确切对象的发布方 SHA-256。ETag 和长度用于绑定下载对象及续传区间。主权重按 329 段拼装并记录摘要。[冻结安装说明](https://github.com/rmurai0610/MASt3R-SLAM/blob/e6f4e3d474fad0e11f561482012be864ba8c3f17/README.md#installation) · [NAVER 权重入口](https://github.com/naver/mast3r/tree/64027e3d603f326e7e1e572b5dd45839bd1a475c#checkpoints) · [TUM 下载页](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/download)

| 制品 | 字节数 | 本地 SHA-256 |
| --- | ---: | --- |
| MASt3R 主 checkpoint | 2,754,910,614 | `e28f91b488554653e2b46ddae9c78c1143e0bcb2e27d3e26cdb0b717f1568eb2` |
| 配套 trainingfree 检索 checkpoint | 8,399,111 | `000a324f06f9369ab3e32d03dd4b8a838d48e98e3f3bf9d7dd034dce1bfd4c50` |
| 配套检索 codebook | 268,435,691 | `700af9e31ad0ca6159955dc80b4fd6e14234780b52f5c91884f6553991933c1a` |
| TUM RGB-D fr1/room 归档 | 782,381,450 | `5ace47a1d2e53696bc939a84999293a04a7226958e848a609666691fd3cc38da` |

实际 TUM 准备于 15:04 UTC 完成。输入树含原样 `rgb.txt` 和依索引复制的 1,362 张 RGB PNG。RGB 首尾时间差为 45.371686 秒。这个跨度来自 RGB 索引，TUM 页面的序列总时长为 48.90 秒。位姿真值原字节写入单独的 `evaluation/`，深度和其他传感器留在源归档。工具核对归档摘要、文件引用和时间戳顺序并记录输入指纹。1,362 是准备帧数，官方入口实际读取帧数和跟踪状态仍待运行回执。[输入准备工具](../ue5/tools/prepare_tum_rgb.py) · [TUM 下载页](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/download) · [冻结 TUM 读取逻辑](https://github.com/rmurai0610/MASt3R-SLAM/blob/e6f4e3d474fad0e11f561482012be864ba8c3f17/mast3r_slam/dataloader.py#L67-L102)

15:16 UTC 的 CPU 审计复核了三份权重工作副本的字节摘要，两份 `.pth` 的 ZIP 成员 CRC 均通过。PyTorch 的 `get_unsafe_globals_in_checkpoint` 对两份 `.pth` 各静态报告 `argparse.Namespace`。该次审计没有执行权重或码本反序列化，也没有运行模型。另逐张解码了全部 1,362 张 PNG，结果都是 480×640×3 的 `uint8` 图像。审计回执 80.442 秒，cgroup 内存峰值达到配置的 4 GiB，无 OOM，进程树清空。[PyTorch 2.7 序列化说明](https://docs.pytorch.org/docs/2.7/notes/serialization.html#torch-load-with-weights-only-true)

本轮登记为本机个人非商业研究。上游代码、模型与训练数据各自适用发布方条款。in3d 独立许可覆盖与所带资源分发权尚待核实。本地保留下载的源码、权重、数据、日志和原始回执。公开记录只引用来源、摘要和结论。[上游许可及依赖](https://github.com/rmurai0610/MASt3R-SLAM/blob/e6f4e3d474fad0e11f561482012be864ba8c3f17/Dependencies.md) · [权重条款](https://github.com/rmurai0610/MASt3R-SLAM/blob/e6f4e3d474fad0e11f561482012be864ba8c3f17/thirdparty/mast3r/CHECKPOINTS_NOTICE) · [TUM 数据许可与引用](https://cvg.cit.tum.de/data/datasets/rgbd-dataset#license)

## 资源守卫与实测入口

WSL 用户 systemd 服务对完整 cgroup 设置内存上限、禁用交换，并在 OOM 或停止时清理进程树。独立绝对定时器在截止前由 systemd 通过单元冲突停止作业。GPU 作业按共享独占锁协议互斥，只在确认 cgroup 清空后释放自己的锁。Windows 上的 CPU 实测模拟 1.8 秒提交延迟、暂停监护进程，并杀掉 `wsl.exe`。回执提前 0.720 秒写入，脱离会话的子进程已随 cgroup 清除，锁随后释放。提前关闭 `wsl.exe` 后，客体工作可以暂时继续到独立截止。此结果依赖运行中的 systemd 用户管理器。[资源守卫](../scripts/r1_resource_guard.py) · [资源守卫测试](../tests/test_r1_resource_guard.py)

持共享锁后以 `nvidia-smi` 采样全卡显存，超过 10,240 MiB 的读数触发停止。采样可能漏掉瞬时峰值，守卫也没有硬件级显存限额。WSL 下自有进程的显存样本为 `null`，全卡样本包含其他进程或系统占用。[NVIDIA WSL 查询限制](https://docs.nvidia.com/cuda/archive/12.8.1/wsl-user-guide/index.html#features-not-yet-supported)

| 实际入口 | 回执 |
| --- | --- |
| WSL GPU 监测探针 | 1.201 秒，采到 3 个全卡样本，最高 6,001 MiB，自有进程样本为 `null`。进程树已清空，锁已释放。 |
| 32×32 CUDA IPC 控制 | 父进程完成参考前向计算。`spawn` 子进程重建共享 CUDA 存储时报 `CUDA error: invalid resource handle`，未向队列返回数值，父进程最后报告 `_queue.Empty`。退出码 2，40.030 秒，整棵树 RAM 峰值 1,464,115,200 字节，122 个全卡样本最高 3,474 MiB，自有进程样本为 `null`。守卫未判超时或 OOM，树已清空，锁已释放。 |
| CUDA IPC 诊断复测 | 父进程有 1,024 个非零权重，输出和为 `8541.5`。子进程的 C++ 栈定位在 `THPStorage_newSharedCuda` 和 `NativeCachingAllocator::getIpcDevPtr` 所在的 GPU 内存导入路径。退出码 2，38.249 秒，整棵树 RAM 峰值 1,568,403,456 字节，124 个全卡样本最高 3,365 MiB，自有进程样本为 `null`。树已清空，锁已释放。 |
| 第一次 cuRoPE 兼容构建 | `kernels.cu:101` 中 `at::DeprecatedTypeProperties` 无法转换为 `c10::ScalarType`，批次于此处退出。回执 27.938 秒，整棵树 RAM 峰值 3,816,083,456 字节，无 OOM，树已清空，锁已释放。 |
| 第二批兼容构建 | cuRoPE 编译和安装成功，38.085 秒。随后 LieTorch 在 15:20:45 UTC 触及本批 8 GiB cgroup 限额；systemd 日志报告 `oom-kill`、8.0G 峰值。最终回执进程也被杀，守卫以缺失回执报错并保留锁。本批不能宣称有完整资源/清理回执；MASt3R-SLAM 后端构建未开始。 |
| cuRoPE 实际小内核 | 在 sm_120 上运行 2×32×4×64 的非零位置输入，CPU/GPU 最大差 `2.2158026695e-5`，逆变换最大差 `5.3644180298e-7`，通过预设容差。5.712 秒，cgroup RAM 峰值 897,249,280 字节，12 个全卡显存样本最高 3,114 MiB，自有归因为 null，无 OOM，树清空且锁释放。仅此扩展，未执行 MASt3R 推理或 IPC。 |

冻结主入口的 `--no-viz` 仍启动后端进程并共享模型。上游也记录过 WSL 下 CUDA 共享异常。NVIDIA 12.8.1 指南列出从 Windows 驱动 R510 起支持 legacy CUDA IPC。这里的失败结论限于本次环境和 PyTorch 默认分配器的共享路径，底层调用失败细节仍需进一步隔离。小控制尚无 SLAM 后端任务或轨迹证据。[冻结主入口](https://github.com/rmurai0610/MASt3R-SLAM/blob/e6f4e3d474fad0e11f561482012be864ba8c3f17/main.py#L145-L226) · [上游 WSL 问题](https://github.com/rmurai0610/MASt3R-SLAM/issues/21) · [NVIDIA WSL 支持表](https://docs.nvidia.com/cuda/archive/12.8.1/wsl-user-guide/index.html#nvidia-compute-software-support-on-wsl-2)

15:26:48 UTC 独立复核 OOM 作业：原确切 cgroup 已消失，原单元已卸载且 inactive，两条残留编译 PID 均不存在。保存 journal 后，核对遗留锁的 token、unit、invocation、文件身份和字节，只释放本次自己的锁。此后验恢复不补造普通成功回执，也不能证明 15:20:45 停止瞬间已经清空。已卸载单元的 `systemctl show Result=success` 是默认值，不用作本批成功证据。

由这次失败修订守卫：启动时在负载之外保存确切 cgroup/单元/invocation；普通回执缺失时，仍存活的外部启动器在既有截止内最多用 0.7 秒复核单元已停止和 cgroup 消失或 unpopulated，再释放匹配的自有锁。只写 `accepted=false` 的独立备用回执，未知内存/负载结果保留 null，退出仍为失败。启动器也死亡或缺少证明时锁继续保留。新增回归实际触发 56 MiB cgroup OOM，包含脱离会话子进程和再次 OOM 杀死清理程序；修订后不放行实验，留下失败证据并安全释放合成锁。原构建失败不被追溯改写。

## 类型接口与权重读取

除两个架构列表外，私有兼容树另修改两处 CUDA 类型分派：cuRoPE 的 `tokens.type()` 与 SLAM 匹配内核的 `D11.type()` 换为 `.scalar_type()`。前者依据本机编译错误，后者是冻结树内同一旧 API 的确切匹配。LieTorch 的两处原本已用新接口。原件、diff、Git blob、修改前后 SHA-256 分开保留；未改匹配、跟踪、阈值、优化或多进程结构。cuRoPE 的成功不代表另外两项扩展已通过。

| 私有兼容文件（相对冻结上游） | 原始 SHA-256 | 兼容 SHA-256 |
| --- | --- | --- |
| `setup.py` | `ea93ec7cd75c973fb6a5362755958f642ef70e49b59346080d59dd88138aafe6` | `0c6221f5b169eaf86a4400885246d73ba55bedf6beb2dda298c5afa96986d302` |
| `thirdparty/mast3r/dust3r/croco/models/curope/setup.py` | `8cdb30aa96562ea7a0048e551f55331a3e0bb854d4b4987ab7474940dccd021e` | `c9e6f9f3f18dc342a75056421290cb31fee6acb1f738a9665b5db7f4f0cf9959` |
| `thirdparty/mast3r/dust3r/croco/models/curope/kernels.cu` | `0fbd53befc0a31b058a98dd081604ed23751ad5b88d1b1fce8d5ea7616512e75` | `0ae1a9517eba744fd619f98b3761766d384ab090d35df4314d8946db72c5ca51` |
| `mast3r_slam/backend/src/matching_kernels.cu` | `7c3d6098dd686fe490fcd922ce6c14baa5d07ed3e2212b45b805463978d6c9dc` | `2cdf3030433e292e2389e1003ce4e08dd16bf3891c3e077ec9b7aa2b247b9da6` |

两份 `.pth` 的 ZIP CRC 检查通过，静态不安全全局扫描只列出 `argparse.Namespace`。随后用 CPU、`weights_only=True`、`mmap=True` 和局部 `safe_globals([argparse.Namespace])` 成功读取主权重的 1,017 项及检索权重的 2 项状态。上下文退出后允许列表恢复原值；没有执行模型构造字符串、反序列化 codebook pickle 或模型推理。第一次读取探针误假定 Torch 初始允许列表为空，末尾断言失败；原失败保留，第二次改为比较进入/退出前的实际列表后通过。没有全局关闭保护，也没有将读取探针写成官方加载器已通过。[PyTorch 2.7 序列化说明](https://docs.pytorch.org/docs/2.7/notes/serialization.html#torch-load-with-weights-only-true)

## 下一步与验收边界

当前不继续启动完整模型：冻结官方入口无条件向后端传 GPU 模型与状态，已失败的非零 IPC 对照是实际前置阻塞；另外 LieTorch 和 SLAM 后端尚未构建通过。不能把 `single_thread: True` 当作没有子进程，也不偷偷切换改变进程模式的 windows 分支。下一窗口先在能通过非零 CUDA IPC 对照的平台核验相同冻结版本，再恢复有截止的扩展和官方样例运行。更换环境或版本须新登记依据；不以无依据重装、扩大预算或改算法隐去本次失败。

原生 TXT/PLY/PNG 均未产生，ATE/RPE、逐帧状态和定位质量均未测。官方配置的 subsample=2 即使读取 681 张 RGB，也不能从最终关键帧 TXT 补出逐帧覆盖。R2 仍需 UE 来源、几何、隐藏评价及同输入成熟基线门槛。旧 [R1 运行前核查](r1-readiness.md) 保留静态时间点。[新手学习记录](learning-record-2026-12-01-r1.md)

## 工程验证与保留范围

Windows Python 3.14.3：主测试 419 项，15 项跳过；工具测试 184 项，4 项跳过，均无失败。跳过包括 14 项需要 Linux systemd 用户管理器的守卫测试、4 项本机符号链接权限限制和 1 项可选真实 COLMAP 会话。WSL Python 3.12.3 独立执行守卫 16/16、TUM 准备工具 11/11，均无跳过；守卫含两个 GPU 采样逻辑 mock，其余为真实 CPU/cgroup 控制，不能称为 16 项真实 GPU 测试。隔离 R1 环境 `pip check` 无缺失要求；本轮采用最小无窗口依赖，未安装全部训练/演示 extra，不代表完整上游 requirements 或尚未构建的两个 SLAM 扩展已验收。

`validate_project.py` 检查一个设计通过，`sync_engineering.py` 验证 bundle 1.1.0 的 14 个文件，发布检查核验 320 个索引文件、0 问题，暂存检查与 `git diff --check` 通过。连续输入设计仍报告 `dataset_bound=false`、`runner_implemented=false`，合同校验不变成实验结果。文档本地链接、兼容文件摘要及独立代码／证据审查通过。

模型、源码原件和兼容 diff、TUM 图像/真值、原始日志、下载残片、失败与回执均仅保存在本机私有前缀及忽略的 output；不进入 Git。只发布本项目工具、合成测试、双白名单文档和来源/摘要。原 1116 个传感器文件逐文件 SHA-256 复核不变，原 SITP 六个已暂存教学文件的二进制 diff 摘要仍为 `24067b86820aa73acbb21296f6dbfb71341dcc78ff898d897c0c0cba30ffa365`；没有修改原场景、采集或旧实验结论。CI 与 PR 状态以服务端回读为准。
