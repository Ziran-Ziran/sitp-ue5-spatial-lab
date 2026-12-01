# S0 输入就绪审计（2026-12-01）

结论：**本次可准入的连续 RGB/RGB-D SLAM 序列为 0，S1/R2 数据门槛阻塞。** 当前盘上存在静态重渲染、同位姿多俯角及运动后停下采图；它们有诊断价值，但不能按文件顺序拼成连续 SLAM 轨迹。没有修改旧时间、标定或图像，也没有利用真值补输入。

## 设备、范围和证据

只读确认设备 LAPTOP-8GS4N5SG，Windows 10.0.26200，用户 Ziran；初始目录为 gamescaling，实际工作切至 `sitp-ue5-spatial-lab-research-plan`，基线提交 d19a466。Git 2.53.0 来自 Program Files/Git/cmd，Python 3.14.3 来自当前用户的 Python314 安装，rg 可用，gh 未在 PATH。Python 已有 OpenCV 5.1.0、NumPy 2.4.4、SciPy 1.17.1，与 requirements 锁定版本不同；本轮使用现有环境并记录限制，未安装依赖。

`git worktree list` 确认原 SITP worktree 为同级 `sitp-ue5-spatial-lab`，分支 codex/teaching-record-20261027。它的六项暂存变更（含 learning-record-2026-10-27.md）保持原状，不导入其未提交源码。以下仅把该 worktree 的既有忽略数据当作只读审计来源，不构成新仓库的运行时依赖。目标研究 worktree 无 local 绑定及输入数据。

扫描范围为原 SITP 的 output，按名称发现 sensor.json、timestamps.jsonl、meta.json、frames.tsv、observation.json 及图像。未做全盘搜寻，也未进入 WSL、云端或另一台设备；不能由本次未找到推断历史数据已丢失。output 内共 11082 张 PNG（含诊断图片），无本轮发现的视频；未发现旧连续采集所用 meta.json/frames.tsv。UE 原始采集默认位置 output/ue5-datasets 本次未发现会话，未假设另一电脑已有数据在此可用。

现有蒙德独立场景 binding 与外部 catalog 可读；使用当前仓库 local_scene.inspect_scene 对原 SITP 根目录只读核验：登记文件 549 项、缺失 0、修改 2。修改保留，不重新 prepare 或覆盖。binding 的源包在另一项目目录下，是已登记只读素材位置，不将其运行时代码作为依赖；场景/资产不上传、不复制。该检查不代表 Play、碰撞、SLAM 或完整场景重现验收。

## 连续性、重复性和完整解码

对全部 171 个 sensor.json 所在输入目录使用当前版本 inspect_slam_input.inspect(..., max_frames=0)，完整解码 387 对 RGB-D，无读取位姿/地标真值。下表计数是目录/帧，不是独立实验数。

| output/overnight 下的组 | 输入根数 | RGB-D 对数 | 来源类别 | 通用 SLAM intake 就绪 |
|---|---:|---:|---|---|
| render-city-v2、v3、v4（各组） | 各 12 | 各 48 | 搜索记录派生的静态位姿重渲染 | 各 0 |
| pitch-city-v1 | 36 | 144 | 相同源位姿的 level/down45/nadir | 0 |
| pitch-controls-v1 | 9 | 9 | 单帧俯角控制 | 0 |
| support-physics-v1、v2、v3（各组） | 各 30 | 各 30 | 单帧合成物理控制的三俯角视图 | 各 0 |
| 合计 | 171 | 387 | 非连续采样 | 0 |

解码后 RGB 与深度字节拼接计算 SHA-256，387 对只有 **103 对内容不同**。这是精确重复统计，不是独立轨迹数；像素不同也可能来自同一路线/同一构造，不自动成为独立样本。三俯角是同相机中心的相对外参观察，不能按三次独立移动计数；v2/v3/v4 重试也不能自动增加独立样本量。保留所有重试及失败，不去重删除。

另对 output 中全部 **1712 个 observation.json** 及其 input 下 **5136 对**停下采图的三视图图像完整解码：坏图 0，RGB 均为 240×320×4 uint8，深度为 240×320 uint16；5136 对有 **447 对精确不同内容**。这些涵盖 online-city-v4 的 114 次观察、城市色标/视距控制及重试等 20 组。它们声明 game_world_simulated_seconds_at_stopped_capture，只有 t_sim_s；当前证据支持停止观察，不支持运动中的连续传感器时钟。此项是结构/像素审计，未重算旧导航成绩、动作或执行真值，未假装已通过通用序列 intake。

## 时间、标定和深度

- 重渲染时钟声明 replay_source_simulated_seconds；行字段为 t_source_sim_s，不是 intake 所需 t_sensor_s。例：render-city-v4/sequence_000 保存 0、约 7、14.1、21.1 源模拟秒，代表被选源帧间隔，不是相机实际采样间隔。没有回填或改名来制造传感器时间；名义 FPS 也不能证明在线同步。
- 171 根均有 320×240、fx=fy=160、cx=159.5、cy=119.5 的独立 calibration，图像尺寸匹配；俯角为显式 0/45/90 度相对外参。数值匹配不等于亚像素标定、RGB/深度同步或历史相机运动恢复。IMU 未提供，不进入条件。
- PNG RGB 为 BGRA 四通道，通用 intake 要求 BGR 三通道；深度 metadata 用 millimeters/optical_axis_z，通用 intake 支持 millimetres/optical_axis。因而所有根均报 rgbd_requires_bgr_conversion、unsupported_or_missing_depth_contract、invalid_sensor_timestamp_row 和 timestamp_frame_set_mismatch；99 个单帧根还报 insufficient_frames_for_motion。这是两个已有合同不直接兼容，不说明历史重渲染损坏，也不能放松检查器把它们标为连续输入。
- 深度为 uint16 光轴毫米，0/65535 无效、最大有效值 30000 mm，不能按径向距离反投影。render-city-v4 的逐根有效比例约 60.18%–89.85%，pitch-city-v1 为 60.18%–100%，support-physics-v3 为 19.39%–100%；无效区域原样保留。有效比例高不能证明尺度正确。停下采图本轮只验尺寸/类型与清单，不宣称逐帧深度数值已完成完整来源校验。
- 旧 orbslam3_input.prepare 要求 meta.json、固定标定和 target_hz，写新目录并做 BGRA→BGR/饱和值处理；它只生成 frame_id/target_hz 名义时间，不适合直接处理此处回放清单。本轮没有调用 prepare 或 orbslam3_report 的真值评分模式。

## 真值隔离与证据边界

本轮传感器检查只打开 input 内图像、sensor.json、timestamps.jsonl、observation.json。没有打开相邻 evaluation、poses.jsonl、landmarks、execution、任务目标或引擎位姿来填时钟、标定、尺度或路线。目录结构中评价侧文件存在，不等于可把完整 capture 根挂给算法。

1712 份停下采图 observation 的顶层键均为 schema_version、modality、time_source、t_sim_s、calibration、views、files_sha256、depth_unit、eye_height_prior_m；眼高是历史规划先验，S1 RGB 估计分支不转交整份 observation。RGB 算法只接受 RGB、独立标定（若方法允许）和传感器时间；RGB-D 轨额外提供深度及其语义。评测侧才读取相机真值、地图网格/标签/NavMesh。硬编码眼高、重置/动作位姿或真值融合须作为单独 oracle 条件，不能混入无真值 SLAM。

检查器拒绝常见真值文件名和链接路径，但不构成运行时沙箱。本次未运行第三方 loader，不能证明第三方不会读同目录的 gt 文件。R1/R2 前必须把传感器白名单复制至新目录、只向算法挂载该目录，审查 loader 以及文件访问，独立评分在原生产物冻结后进行。不要给上游脚本原始 TUM/UE 整根目录后就声称隔离成功。

## 冻结的输入资格与可复查方法

连续 SLAM 正式列表为空。离线诊断冻结为原 SITP output/overnight 中 render-city-v4/capture/input（12 根）、pitch-city-v1/capture/input（36 根）、support-physics-v3/capture/input（30 根）；只用于标定、深度、重复与转换合同诊断，不用于 ATE/RPE/在线成功排名。早期版本与所有其他失败原地保留，不以冻结最后版本表示前序失败无效。

本轮传感器侧共 1116 个文件（171 根下所有图像和清单）的排序 `相对路径 空格 文件SHA256 换行` 清单，其 UTF-8 字节 SHA-256 为 `62cd9c3e3a3fdd7f2bfc3b320fe17465dc789a48b9bf91c643a4e4fd04ea7e16`。本地逐根结果保存在研究 worktree 被忽略的 output/s0-audit-20261201/sensor-audits.json，逐文件清单在 sensor-hashes.txt；不上传本机路径清单和原始数据。示例 sensor.json 哈希：render-city-v4/sequence_000 为 `099a592824c8c47de310cddedd6391ec488d3981f6903e0ef2faa46a2c71f8fa`。该清单不覆盖全部场景资产、停下采图或历史执行文件，不是完整数据集来源签名。

在本机显式设定只读 sourceRoot 后，可复查一个根（命令输出报告，不写源）：

```powershell
python ue5/tools/inspect_slam_input.py "$sourceRoot/overnight/render-city-v4/capture/input/sequence_000" --max-frames 0
# 当前预期退出 2；不把预期阻塞算成检查通过。
```

全量扫描按 sourceRoot.rglob('sensor.json') 排序逐根调用同一 inspect，max_frames=0；重复统计是 cv2.IMREAD_UNCHANGED 解码 RGB、depth 后按 RGB字节+depth字节哈希，不按文件名计独立性。sourceRoot 必须在新设备重新定位，不把本文机器路径作为配置。检查工具版本固定为本次仓库基线 d19a466，未修改算法代码或数据合同。

## 下一次采集规格（S0 时的规划，正式路线尚未执行）

S1 先给采集/评测合同升版并配测试，再申请 UE 采集任务。候选数据集 ID 为 s1-control-v1：独立解析房间地图含地面、墙体、非共面有纹理物体；开发路线 dev-loop 一条、测试 test-loop/test-no-loop 两条，每条 30 秒、640×480、RGB-D 10 Hz、水平 FOV 90°、固定曝光/渲染设置与相机安装。预计每条 300 帧；真实交付数、丢帧、采样时刻与全部失败逐项登记，不补帧凑数。速度上限建议 0.5 m/s、角速度 15°/s，固定路线/构造种子 0；不能根据测试真值或模型成败选路线。

每条是一次独立连续采集 attempt：不重置相机、不拼接回合、不按相邻帧随机拆开发/测试。开发和测试是同控制场景的不同路线，只能称同场景测试，不能称跨场景泛化。城市作为后续新场景单独冻结；相同路线重复渲染仅为重复测量。

传感器侧要求：每帧 ID、独立采样单调时钟 t_sensor_s、同帧 RGB/Depth 的模拟时刻、capture 起止 wall 单调时刻和同步差；固定相机须给独立 K、无畸变声明、整数像素中心、RGB/深度外参。目标同步差不超过 5 ms；超限/掉帧逐条标记，不隐藏。深度固定 uint16 毫米 optical_axis、无效 0/65535、30 m 上限。相机路径模拟时间、采样时间、磁盘写出和算法输出时间分别存，不靠文件 mtime 或评分位姿生成时钟。

评价侧要求：相机 Twc 与 UE 左手厘米到 CV 右手米的明确转换、时间关联合同、场景与外部资产摘要、网格真值及可见区域计算、attempt/路线/seed。不把角色脚底当相机中心。传感器文件清单与评价清单分别哈希和保管；完整 provenance 记录 producer commit、场景版本、采集参数和失败排除理由。RGB 轨屏蔽深度，RGB-D 轨单列。只有连续时钟、配对、转换、深度尺度解析控制及真值隔离验收后才能把新序列加入正式列表；这些是下一阶段工作，不在旧数据上追补。

## S1b 后续状态（与上述 S0 只读审计分开）

用户在后续两小时任务中明确答复“全部开放”，已在新的输出目录执行 UE 5.8.2 内置几何连续控制，
没有改写上述历史输入。先有0/60配置中止和48/60超时，再有24/24、12/12计时控制及60/60完整控制；
这些是同一构造场景的独立实际采集 attempt，属于相关重复测量，不是多个独立场景。
最新60帧合同检查通过、无重复RGB、实际8.36Hz，目标10Hz仍有缺口；中央光轴深度2000mm符合构造。
估计器使用显式RGB-only派生，独立真值仅事后评分，三个seed每次38/60 tracked。
正式研究序列列表仍为空，未把这些短控制绑定为 s1-control-v1 的三条30秒路线。
数据指纹、全部失败、采样性能及几何验收边界见 [连续采集记录](continuous-capture.md)。

## S1c后续状态（保留上述历史判定）

两代各三条300帧是新的真实连续采集，非静态重渲染或旧视图拼接；同场景相关重复测量，不算六个独立场景。
v1三条采满但7.68–7.90Hz不合采样门槛；v2三条各300/300、0 dropped、无重复RGB，
9.24–9.30Hz通过预声明偏差，实际跨度约32秒。18次RGB-only VO及六条全图几何评价均已完成，
指纹和全部负结果见[S1c](s1-route-capture.md)。最新900对的严格合同/采样合格不等于完整标定或定位验收。
固定内部最大1mm，但各条全图仍有573–863个>1mm像素，最大1014–1202mm；不删边界。

估计与raw评价仍分目录，实际VO不用真值；但公开路线ID、模拟时间与公式可恢复位置，不能称隐藏路线盲评。
旧v1/v2未冻结直接加载Entry地图字节，后补当前哈希不能替代原guard；新准备补上此检查。
正式研究accepted_sequences仍不填充，S1/R2未验收。原S0的1116文件清单和所有旧输入保持原样。
