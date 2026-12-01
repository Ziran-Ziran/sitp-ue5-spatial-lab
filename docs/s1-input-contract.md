# S1a 连续输入合同与实现计划

承接 S0 已冻结的采集规格及“接着下一步”的推进指令。本轮只实现离线输入合同，不执行采集、模型、基线或评分。原静态重渲染格式保留，不能通过转换时间字段升级为连续数据。

## 设计选择

选择新增独立入口 `ue5/tools/continuous_slam_input.py`，不用旧 intake 的宽松名义时钟作为连续准入标准。直接修改旧 intake 会改变历史数据解释；修改共享 validate_project 会导致工程 bundle 漂移。独立入口可拒绝新合同不接受的输入，同时保留历史检查和共享工具。

输入根必须只含 sequence.json、frames.jsonl、rgb，以及 RGB-D 条件下的 depth。评价目录在输入根之外。所有 JSON 对象严格字段白名单；固定图像文件名，不接受任意路径。拒绝符号链接/junction、哈希不符、额外文件、重复/缺失 slot、无效数值、变化标定、名义时钟与静态来源。检查器只读，不创建传感器数据，不调用 UE 或网络。

每个计划采样 slot 都有一行，包括 dropped；交付图像集合必须与 captured 行完全一致。帧号从 0 连续，时间必须实测且递增。模拟时间与采样/采集 wall 单调时钟分开。RGB/深度在模拟时钟内相差最多 5 ms；capture_start ≤ t_sensor ≤ capture_end，采集时间窗不能回退/重叠。独立标定使用无畸变针孔、整数像素中心、CV 右/下/前，RGB/深度为共位配准。深度为 uint16 光轴毫米、0/65535 无效、30 m 上限。S0 计划的 640×480/10 Hz/300 slot 是将来首批采集目标，检查器支持小型合成尺寸以做 CPU 测试。

报告保留计划 slot 数、交付/掉帧数、时间间隔、图像重复数、深度有效率和输入哈希。哈希不证明来源真实性；source_kind 是声明。合成 fixture 可以通过合同检查，但 `ue_capture_accepted` 始终为 false：现场来源、场景完整性、独立评分与方法能力不由离线结构检查验收。报告不含评价真值、完整 metadata 或机器绝对路径。

## 实现清单

- [x] 在 `ue5/tools/test_continuous_slam_input.py` 建立临时 PNG 与严格 JSON 合成样例，先运行确认新模块缺失而失败。
- [x] 在 `ue5/tools/continuous_slam_input.py` 实现 `inspect(root)` 和 CLI；测试 captured/dropped 分母、RGB/RGB-D、时钟同步、标定/深度、哈希、额外特权字段与路径隔离。
- [x] 同步 data-contract、roadmap、README、双白名单与本文件教学/验收记录；不改旧实验 schema 和共享 bundle。
- [x] 跑两组完整测试和本地工程检查；发布检查仅审查下列明确暂存路径，PR 以 S0 分支为 base，CI 独立回读，不自动合并。

评分器、RGB 基线适配、UE 生产者与实验调度不在本 PR；它们依赖本合同，另行实现并测试。本轮不报告 ATE/RPE 或正式数据已就绪。

## 使用与格式

```powershell
# 仅验证新的建图定位设计，不运行任何实验。
python ue5/tools/continuous_slam_input.py --design experiments/slam/s1-control-v1.json
# 完整检查一个显式指定的传感器根，并核对冻结设计的序列 ID、尺寸、频率和 slot 数。
python ue5/tools/continuous_slam_input.py <sensor-input-root> --design experiments/slam/s1-control-v1.json
# 不加 --design 可检查小型合成样例或不同采集配置的合同，不能宣称符合首批计划。
python -m unittest discover -s ue5/tools -p "test_continuous_slam_input.py" -v
```

退出 0 表示设计/输入合同通过，2 表示拒绝；参数错误遵循 argparse。报告输出到 stdout，可重定向到新的本地文件；工具不向输入写文件。遇到首个错误停止，inspection_complete=false，已检查图像与交付/掉帧计数是部分统计，不能用来计算有效覆盖；有效的 sequence 元数据一旦读入，声明的 frames_expected 仍保留。未解析元数据时为 0，含义是未知，不是计划零帧。

| 文件 | v1 字段与含义 |
|---|---|
| sequence.json | schema_version=1、contract=sitp_continuous_sensor；sequence_id、attempt_id 为 1–128 字符标识；source_kind 只接受 ue_continuous 或 synthetic_fixture；time_source=sensor_capture_monotonic |
| 同上 | expected_frames 为 3–100000 的计划 slot 数；target_hz 为正数；producer_commit 为 40 位小写 hex，scene_sha256 为 64 位小写 hex；modality 为 rgb/rgbd。它们是来源声明，不是签名 |
| calibration 对象 | w/h 正整数≤8192，fx/fy 正数，cx/cy 在图像内；distortion=none，pixel_centers=integer，axes=right_down_forward。无逐帧变化标定入口 |
| depth 对象 | RGB 条件为 null；RGB-D 固定 unit=millimetres、meaning=optical_axis、invalid_values=[0,65535]、maximum_valid_mm=30000、registration=coincident_registered |
| frames.jsonl | 每行严格包含 frame_id、status、failure_reason、t_sensor_s、t_sim_s、capture_start_monotonic_s、capture_end_monotonic_s、rgb_t_sim_s、depth_t_sim_s、rgb_sha256、depth_sha256 |
| captured 行 | status=captured，failure_reason=null，采样/采集时间非负、有限且有序，RGB/depth 各自模拟时间也须递增；RGB 哈希必须与文件匹配，RGB-D 另需 depth 哈希。RGB-only 的 depth_t_sim_s/depth_sha256 均为 null |
| dropped 行 | status=dropped，failure_reason 为非空短文本；RGB/深度时间与哈希四字段均为 null；slot 采样触发/采集尝试时钟仍保留，不补造成功图像 |
| 图像 | 仅 captured ID 对应 rgb/frame_000000.png 等固定六位 slot 名；RGB 解码为 uint8 三通道 BGR，深度为同尺寸 uint16 灰度。必须是真 PNG 编码，额外、缺失、子目录和链接均不接受 |

捕获端 RGB/depth 的 t_sim 必须来自同一模拟时钟，不能将一张图的写盘时刻当另一张图的采样时间。dropped 的 t_sensor_s 记录实际触发采样的单调时刻，不是从 frame_id/target_hz 推导。采集 wall 时间窗包括触发和 readback；它不是算法延迟。预处理或 BGRA→BGR 转换应写入新的独立传感器目录并记录生产者版本，不改旧记录。实际图像和元数据的模板由合成测试展示，测试每次在临时目录生成，不提交 PNG。

输入哈希以固定次序绑定 sequence.json、frames.jsonl、逐 slot 的 RGB/depth 文件：对每个相对文件名 UTF-8 字节及文件内容分别写入 8 字节 big-endian 长度后再写字节，整体 SHA-256。重复统计对解码 RGB 字节做哈希，不能据此推断独立序列。深度全无效允许保留，报告有效率；深度有效不代表尺度已在 UE 解析控制中验收。文件哈希/白名单不是运行时沙箱，也不能防止并发恶意改写，生产者完成后须冻结输入再检查/运行。

## 新手记录：这一步解决了什么

“有时间戳”与“连续输入可信”是不同的问题。旧回放的时间是源搜索回合的模拟时间，新合同要求每个实际采样尝试自己记时。丢帧仍占计划分母，失败不会因少了一行而消失；把 true 当 1 或 false 当深度无效值 0 也会被拒绝。

本轮先写合成正反例并确认模块缺失，再实现；新增分母与 PNG 编码测试先复现错误接受再修正。相邻 evaluation 放无效 JSON 不影响传感器检查，输入内部出现真值文件或特权键则拒绝。检查器不靠读取真值来完成任何输入字段。原 SITP 已暂存的教学记录及数据没有修改。

下一步是实现新合同的 UE 连续采集生产者、RGB 基线输入适配和独立评分。当前只有离线 schema/合同测试，正式连续序列仍为 0，S1 整体未完成。


## 本轮离线验证

设备仍为 LAPTOP-8GS4N5SG / Windows 10.0.26200，Python 3.14.3，使用本机既有 CPU 依赖（不同于锁定版本），未安装环境或初始化模型。研究分支基于 S0 提交 d40c8db，S0 PR #43 未合并，因此本次为堆叠 PR。

- `python -m unittest discover -s tests -v`：383 项，0 失败，1 项符号链接权限跳过。
- `python -m unittest discover -s ue5/tools -p "test_*.py" -v`：75 项，0 失败，4 项跳过（3 符号链接权限、1 可选真实会话未提供），其中新合同 22 项。
- `python ue5/tools/continuous_slam_input.py --design experiments/slam/s1-control-v1.json`：设计有效，3 条规划路线，dataset_bound/runner_implemented 均为 false。
- validate_project 仍只检查 1 份历史顶层设计；sync_engineering 核验 bundle 1.1.0 的 14 项共享文件。CI 新增独立设计检查，避免子目录新 schema 被历史检查器忽略后误称已检查。
- 独立代码审查的 3 项边界问题均补了先失败的回归测试：极大整数、传感器通道时间倒退、深层 JSON；最终均能有界拒绝。测试均为合成 CPU 数据。
- 原 SITP 暂存 diff 哈希仍与 S0 相同；未改场景、原始输入、教学暂存或历史失败。源码/文档内部相对链接已核实。

发布白名单检查与远端 CI 结果以 PR 验证记录为准。S1a 的离线合同不等于 S1 基线复现完成；下一步仍需 UE 连续生产者与解析标定/尺度控制，及 RGB 基线适配和独立评分器，现场任务另行授权。


后续进展：S1b 的生产者源码、RGB弱基线与独立评分已完成离线实现，见 [离线管线与教学](s1-offline-pipeline.md)。本文件的 S1a 历史测试数字保持原样，UE现场验收和正式连续数据仍未完成。
