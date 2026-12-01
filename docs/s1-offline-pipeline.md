# S1b 两小时离线推进计划与接口

从 2026-12-01 17:19（Asia/Shanghai）起推进约两小时。承接 S1a/PR #45。前半程只做离线检查；用户随后明确答复“全部开放”，继续使用当前设备现有 UE 工具链验证。不改原 SITP 暂存教学、场景、旧数据或失败。该研究 worktree 已独立，工作分支 codex/s1-offline-pipeline。

## 工作顺序

- [x] 独立评分：新增 ue5/tools/slam_evaluation.py 与合成测试，验证 ATE/RPE、Sim(3)/SE(3)、丢帧/失败/多图分母及产物不可变。
- [x] RGB 基线：新增 sensor-only 的 CPU 单目 VO 与新合同适配，输出下述估计格式；不使用深度或评价根。不将逐对单位平移当米制尺度，非 SLAM/无回环。
- [x] 连续生产者：在保留旧 Recorder 的前提下提供独立 UE 源码与 CPU 可测写出核心；记录采样而非回填时间、RGB/深度配对、全部 slot 及独立相机真值。未编译或现场验收的部分明确标注。
- [x] 离线集成：合成连续图像→RGB 基线→独立评分，保存失败控制；独立审查后通过堆叠 PR #47 上传，CI 与授权后的 UE 验证单独记录。

实现任务一次只分派一个子代理；评分、生产者与根代理的基线文件边界分离。共享工程 bundle 和历史 schema 不改。

## 新估计格式：sitp_slam_run/v1

运行根包含 run.json、estimates.jsonl、config.json 三项必需文件；配置只冻结字节哈希，不由评分器当观测或解析任意字段。run.json 严格字段：schema_version=1、contract=sitp_slam_run、algorithm（标识）、modality（rgb/rgbd）、input_sha256（S1a 检查器的输入指纹）、pose_mode=causal、status（finished/failed）、failure_reason（成功 null，否则非空文本）、wall_s（非负有限）、seed（非负整数）、config_sha256（64位小写 hex）。

estimates.jsonl 每行严格字段：frame_id、t_sensor_s、status、map_id、Twc、processing_ms。status 为 tracked/initializing/lost/missing_input/not_processed；tracked 要求非负整数 map_id 与 16 项 row-major 的 SE(3) 相机到本图变换；其余 map_id/Twc 为 null。Twc 单目平移是本图任意尺度，RGB-D 才可声明米。处理耗时为非负有限数。正常 finished 必须有全部 slot，dropped 对应 missing_input；failed 可保留因果前缀，余下全计 not_processed，不能从计划分母消失。重复、逆序、越界帧或与输入时间不符均拒绝。

## 独立真值格式：sitp_slam_truth/v1

评价根位于传感器/运行根之外。evaluation.json 严格字段：schema_version=1、contract=sitp_slam_truth、input_sha256、sequence_id、attempt_id、coordinate_system=cv_right_hand_m、pose_direction=Twc、time_source=sensor_capture_monotonic、provenance（synthetic_fixture/ue_camera_component）。truth.jsonl 每行 frame_id、t_sensor_s、Twc（16项米制相机位姿，未知时 null）。源引擎真值不得先被传感器算法打开。评分只按输入中的计划 slot 关联，时间容差 20ms，不插值、不跨失跟踪段拼接。

单目每个连续 map 段用 Sim(3) 对齐，RGB-D 使用 SE(3)；至少3个非共线关联点才拟合位置对齐，退化段指标为 null 并解释，不影响跟踪覆盖计数。记录拟合帧、尺度因子和每段误差。RPE 取同段约1秒的关联对（20ms容差），平移/旋转分别报告；任何缺测段不插值。评分前后核验 run/estimate/truth 字节哈希，不改原产物。产物可读且合同成立仍不表示方法或 UE 已验收。

## 当前限制

正式研究连续 UE 数据仍为0。UE 5.8.2 的 UHT/UBT 编译已通过；没有 ORB 编译、模型 R1/R2 或稠密几何成绩。计分合同先用可解析合成控制验收，授权后的现场控制及其局限另报。

授权后新增内置几何实际连续控制：60/60 RGB-D →显式RGB派生→三个固定seed的VO→独立评分完整跑通。
实际8.36Hz，每次38/60 tracked、21 lost、1 initializing；5个段中36帧支持条件ATE约0.02884m，
1秒RPE仅3对，平移约0.11777m、旋转约2.6862°。同一场景与输入的重复运行不是独立场景。
此前0/60配置中止、48/60超时和慢速24帧0跟踪全部保留；数据身份、采集性能与几何边界见
[现场控制记录](continuous-capture.md)。未放宽算法时间/视差阈值来追求更好数字。

## 运行入口与隔离

```powershell
# 创建全新解析点纹理控制，生成独立 input/evaluation；永远标记 synthetic_fixture。
python ue5/tools/synthetic_slam_control.py <NEW-control-root> --kind textured_motion --frames 24 --seed 5
# RGB-only CPU 基线：输入必须已是 RGB；不给评价路径，不读相邻真值。
python ue5/tools/monocular_vo.py <control-root>/input <NEW-run-root> --seed 0
# 事后单独评分，报告不写入原产物目录。
python ue5/tools/slam_evaluation.py <control-root>/input <run-root> <control-root>/evaluation --report <NEW-score.json>
# 固定三个 seed 的完整账本；每次估计在独立子进程，结束后父进程再评分。
python ue5/tools/offline_slam_suite.py <control-root>/input <control-root>/evaluation <NEW-suite-root> --seeds 0 1 2
```

`finished` 表示消费完成；具体可用性由覆盖、失败和指标支持帧数解释。suite 的计划文件在执行前冻结，ledger 逐运行追加；超时、缺真值、非法产物和无 ATE 的运行均保留。summary 给出全部计划 slot 分母、无可验证覆盖的运行数及无 ATE 的运行数；条件 ATE 仅按真实支持帧汇总。进程异常终止时仍可从 plan/已写 ledger 识别未完成项，不生成虚假的完整 summary。

第一个估计子进程退出后，suite 才创建 `evaluation-frozen/{evaluation.json,truth.jsonl}` 私有字节副本，全部 seed 使用同一副本评分；每轮和收尾同时重核源真值与副本。summary 的 evaluation_frozen、evaluation_sha256、source_evaluation_unchanged 明示这一绑定。变化记作 evaluation_changed 并保留计划分母；不混合不同版本真值。估计前的 metadata/frames 原字节也与 intake 快照核对，K 不能来自另一版元数据。

CPU VO 使用独立 K、角点检测、双向 LK、essential RANSAC 与 cheirality；相邻位姿按 current←previous 的逆变换累积到 Twc。OpenCV 的 t 只有单位长度方向，[官方 API](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html)说明了这一尺度约束。因此该教学基线每对图采用单位步长；变速时不保持物理尺度一致，没有图优化、稠密地图、回环或重定位能力。它是学习式方法之前的可审计弱对照，不宣称复现了 ORB-SLAM3 或论文中的完整系统。

独立仅旋转竞争模型用归一化射线的 SVD 拟合，按固定 0.5px 中位数和 1px 支持率界保守拒绝旋转可解释的观察；不足视差、纹理、长时间断档和掉帧会失跟踪/重置。微小平移、远景和狭窄视野也可能被拒绝。参数保存在 config.json，另记 OpenCV/NumPy/Python 版本、单线程、seed、预算和实现源码 SHA256；每次运行单独保存原生估计，不挑最好 seed。

## 同一冻结 RGB-D 的 RGB 轨

```powershell
# 显式预处理会审计源深度，但输出 input 内不含深度；算法只接收派生 input。
python ue5/tools/sensor_projection.py <source-RGBD-input> <NEW-rgb-package>
# 单独的评价进程核对派生关系；绝不把此路径传给估计器。
python ue5/tools/slam_truth_projection.py <source-RGBD-input> <rgb-package> <source-evaluation> <NEW-rgb-evaluation>
```

派生保留 RGB 原字节、K、采样/模拟/采集时钟、slot 和失败，仅移除深度。provenance 在派生 input 根之外；新输入指纹由完整检查生成。评价工具检查源与派生指纹、逐字段不变性、原评价身份及每个真值 slot，原字节复制 truth，仅重绑评价元数据的 input_sha256。自洽伪造新指纹也不能绕过 K、RGB 或时钟改变检查。所有输出都必须新建，先拒绝 links/junction，再规范化检查目录关系；失败保留部分产物，不覆盖源。

## CPU 合成控制结果（非 UE、非论文基准）

本机 OpenCV 5.1.0 / NumPy 2.4.4 / Python 3.14.3；每条件同一24帧输入、构造纹理 seed=5，VO seed=0/1/2 全部运行。每个条件是一个构造实例，三次运行不是三个独立场景；本次三次结果一致。原始图像、真值、估计与失败仅保留本地 output/s1-control-matrix-v1，不上传 Git。

| 控制 | 每次跟踪帧/全部 slot | 每次 ATE 支持帧 | 每次一秒 RPE 对数 | 观察 |
|---|---:|---:|---:|---|
| 点纹理运动 | 10/24 | 3 | 0 | 5 个短连续段，覆盖有限 |
| 空白图 | 0/24 | 0 | 0 | 1 初始化、23 lost，ATE=null |
| 两个掉帧 | 8/24 | 0 | 0 | dropped/missing_input 保留为2，段长不足拟合 |
| 变速运动 | 14/24 | 10 | 0 | 3 段，单位步长不能恢复变速尺度 |
| 仅旋转 | 0/24 | 0 | 0 | 修复后不再伪造该控制中的平移 |

点纹理条件的条件 ATE 约0.00183m只使用3帧拟合；变速条件约0.02837m使用10帧。主证据是低覆盖、短段及缺少一秒 RPE 支持，不能把这些小的条件误差解释成整段定位可靠或 SLAM 已验收。另有预算极小、缺少真值和非法产物回归，失败运行仍进入全部运行/slot 分母。

## 实现中的负结果与教学记录

- 仅用 essential 自身旋转做视差检查时，真实像素的纯旋转控制误报5/24帧为单位平移。原产物与观测诊断保留 output/s1-rotation-investigation-v1；新增像素端到端红灯后加入独立旋转模型。复核的10组纹理各24帧均为0 tracked，这仍不是普遍退化检测保证。
- 两个时间流在20ms关联容差内可能倒退；新增严格递增/非负验证。GBK 下失败原因中的 Unicode 曾令 CLI 崩溃，stdout/report 改用标准 JSON 转义。
- 词法路径比较漏掉 `..` 别名，会把评价写进输入；三处新写出路径均采用先拒绝链接、再 resolve 比较。真实 junction 与目录别名回归保留。
- UE SHA256 接口的声明不能证明本平台有实现；查到 generic 实现会断言后，生产者改为 Windows BCrypt。实际 MSVC 测试校验 NIST 空串/abc及多块数据，未启动 UE。

## Windows native CPU 检查

```powershell
python scripts/check_capture_native.py --out <NEW-native-check-root>
```

脚本只发现已有 MSVC，用固定批处理命令和明确环境路径编译小型控制，不安装工具、不启动 UE/UHT/UBT。输出保留源哈希、编译日志和执行结果；含 `&` 的目录已先复现命令路径解析失败再修复为固定 compile.cmd + cwd。测试强制启用断言。系统 SHA256 的1048699字节多块控制与 Python hashlib 交叉匹配，摘要为 `1d602401b788270b43730edfe20aca94d26ef1085f9accda724b8c0d69782564`。

生产者与系统散列目前仅支持 Windows；非 Windows/Shipping fail closed，native 检查非 Windows 退出77表示跳过。Windows CI 会额外运行本检查；跨平台 Python 控制分别运行。组件详见 [连续采集接口](continuous-capture.md)。UE模块编译已通过；渲染同帧一致性、真实颜色/深度/标定和正式场景资产完整性仍按现场证据分别判断。
