# 独立连续采集生产者

`UContinuousSlamRecorderComponent` 是新增组件；旧 VisionRecorder 与历史采集入口不变。
组件默认不 tick、不自动激活，没有 BeginPlay、命令行或控制台自动采集。
前半程完成源码与 CPU 验证；用户随后明确答复“全部开放”，才使用当前设备的 UE 5.8.2 工具链。
真实 UHT/UBT 模块编译已通过；现场采集与正式研究序列资格分别记录，不能由编译结果推定。

## 显式接口与采样语义

在 UE Development/Editor 现场任务中，把组件挂到指定 Actor，显式调用：

```cpp
Recorder->StartContinuous(Camera, NewAbsoluteRoot, SequenceId, AttemptId,
    ProducerCommit40LowerHex, SceneSHA256LowerHex, 300, 10.0f, 640, 480);
// 可随时调用；保留不完整前缀，不补齐计划 slot。
Recorder->StopContinuous();
```

Camera 必须是明确指定且有效的透视相机，属于组件所在的 GameWorld（包括 PIE）；
普通 Editor world 被拒绝。组件不选择角色、不改变路线或相机姿态，也不启动 UE。
源提交与场景哈希必须由操作者明确给出；不根据工作目录或兄弟项目猜测。
新绝对根的父目录必须已存在；Windows 检查所有现存祖先，拒绝 reparse point（包括 junction/符号链接），
使用排他目录创建和排他文件创建，绝不删除、覆盖、清理旧文件。非 Windows 和 Shipping 构建直接拒绝启动。
这不是针对并发恶意文件系统修改的安全沙箱；开始后需保持输出目录独占。

默认计划 300 个实际 attempt，10 Hz、640×480。每次 Tick 到期最多尝试一次，采样时钟来自
`FPlatformTime::Seconds()`，模拟时间来自同一 `UWorld::GetTimeSeconds()`；后者不从帧号计算。
readback 的开始/结束 wall 时间包围真实同步采集，PNG 编码与写盘发生在 readback 结束后。
慢帧让实际间隔变大，不追赶循环，不创造错过或未来 slot 的时间。300 attempt 不承诺正好 30 秒。
真正发生的 readback/编码/hash 失败有 dropped 行和真实时钟；成功 captured 行绑定 PNG 文件 SHA256。
时钟倒退/模拟暂停、相机失效、K 或采集配置变化立即停止，仅保留发生过的前缀。
磁盘部分失败尽力记录 dropped 后停止，残留图像保留，正式 intake/finalize 将拒绝；
介质彻底失效时无法保证最后一行落盘，也不会伪造完成标志。

## 图像、几何与独立真值

输出根包含两个隔离目录：

```text
input/sequence.json
input/frames.jsonl
input/rgb/frame_000000.png
input/depth/frame_000000.png
evaluation-raw/truth.jsonl
evaluation-raw/capture.json   # 仅全部实际 attempt 完成且文件关闭后生成
```

输入原生遵循 `sitp_continuous_sensor/v1`；不需转换或修改既有输入工具。
两个 SceneCapture 在同一游戏线程 Tick 中固定到同一相机世界姿态，各同步 CaptureScene 后统一 flush，
模拟世界不在两个调用之间推进。它们使用同一固定透视矩阵。RGB 是显式打包 R/G/B 的三通道 PNG，
使用引擎自带libPNG；S1b为simplified RGB格式，S1c改为传统接口`PNG_COLOR_TYPE_RGB`、level0无filter（OpenCV解码为BGR），均无alpha、逐像素无损。
UE 5.8.2 的 ImageWrapper 没有 RGB 枚举，且彩色 PNG 使用 RGBA，故不能用它冒充三通道输出。
深度是 `SCS_SceneDepth`、`PF_R32_FLOAT`、`RCM_MinMax` 原始厘米红通道，
转换光轴毫米 uint16，四舍五入到最近整数；非有限、≤0、>3000 cm 为 0，不生成有效 65535。

K 使用 fx=fy=w/(2 tan(horizontal_FOV/2))、cx=(w−1)/2、cy=(h−1)/2，整数像素中心、无畸变。
关闭 temporal AA、其他 AA、screen percentage、postprocess materials、运动模糊和色差；
手动固定曝光，禁用物理相机曝光和曝光补偿曲线。Shipping 的固定 show flags 无法保证这个条件，故拒绝启动。
采集器不采用目标相机/场景的镜头效果；运行时改变固定矩阵、FOV、图像尺寸、曝光或渲染源会停止。
这些是源码约束，尚需真实已授权场景中验证颜色、动态物体、独立 render view 的同帧一致性与深度尺度。
尤其是材质按 view/time 的着色、引擎 view extensions 或项目自定义渲染插件仍需现场排查；
CPU 测试不能证明实际渲染完全共时或无畸变。

raw 真值来自目标**相机组件**世界变换，不是角色脚底。每行严格包含 frame_id、t_sensor_s、
ue_rotation（9 项 row-major，局部轴为列）与 ue_translation_cm（3 项）；未知时两者同时 null。
完成后的 capture.json 含 schema_version=1、contract=sitp_capture_raw、complete=true、
sequence_id、attempt_id、producer_commit、scene_sha256、expected_frames、
provenance=ue_camera_component（合成控制为 synthetic_fixture），以及 input 原始字节的
sequence_sha256、frames_sha256。frames 已绑定各 PNG 哈希。该关联不能证明来源真实。
未完成时不写 capture.json，所有已发生行原地保留。

## CPU finalizer

```powershell
python ue5/tools/continuous_capture.py --input <capture-root>/input `
  --raw-truth <capture-root>/evaluation-raw --evaluation <NEW-evaluation-root>
```

finalizer 只读完整输入与独立 raw，核对身份、来源、序列/行字节哈希、全部 slot 和精确采样时间，
运行 intake 得到实际 input_sha256，写入新的 `sitp_slam_truth/v1` evaluation.json 与 truth.jsonl。
输出根必须新建，三根不得相同、嵌套或有链接祖先。先检查原始路径的链接，再 resolve 规范路径，
然后判断三根关系，`..` 不能隐藏嵌套。原始 metadata/truth 字节做 SHA256 快照，处理末尾重读核对，
拒绝处理期间的普通并发更新；这仍不是对恶意并发文件系统写入的安全沙箱。不完整采集明确拒绝正式 finalize；
输出失败时保留部分输出。算法仅接收 input 根，不能把 raw/evaluation 给算法。

UE→CV 世界/相机均统一到右手坐标，B=[[0,1,0],[0,0,-1],[1,0,0]]：
t_cv=B t_UE_cm/100，R_cv=B R_UE Bᵀ。默认 UE 相机姿态映为 CV 单位旋转。
这与只更换相机局部轴或仅把位置除以100不同；最终 Twc 是米制相机到世界变换。

## 实际离线证据与未测边界

先运行缺失模块/头文件得到 Python import 红灯与 MSVC C1083 红灯，再实现。
`python -m unittest discover -s ue5/tools -p test_continuous_capture.py -v` 覆盖完整/掉帧分母、
输入不变、深度 PNG 数值、基变换、错身份/错hash/不完整/非法旋转/错时间、目录覆盖与 Windows junction。
portable `ContinuousSlamCore.h` 被组件真实调用；`continuous_capture_native_test.cpp` 实际由本机
MSVC 独立编译并运行，覆盖深度量化、实际触发时钟、慢帧不回填、未完成前缀和默认相机基变换。
编译产物放系统临时目录，不入仓库。

本机核对后发现 UE 5.8 的 GenericPlatformMisc SHA256 定义实际是致命 checkf stub，Windows 未覆盖，
故不使用该 API。组件调用 Windows 系统 BCrypt SHA256，小封装 `ContinuousSlamWindowsHash.h`
与 native 测试共享，Win64 链接 bcrypt.lib；失败返回 false，不发布 captured hash。
native 测试实际验证 NIST 空串/abc 向量，并以 `--hash-crosscheck` 输出 1048699 字节多块数据的摘要，
与 Python hashlib 比较一致：`1d602401b788270b43730edfe20aca94d26ef1085f9accda724b8c0d69782564`。
独立编译命令末尾增加 `/link bcrypt.lib`。
首次真实 UE 5.8.2 编译发现不存在的 RGB 枚举，失败日志保留；改用已有 libPNG 后 UHT/UBT 编译通过。
编译成功不证明实际 PNG、渲染共时或现场标定正确；这些需要下面的真实控制证据。
合成合同通过不代表 SLAM 已复现。

## 显式内置几何控制入口

新增 `AContinuousSlamControlGameMode` 只供新控制使用，不保存地图或素材。
必须同时指定 `/Engine/Maps/Entry?game=/Script/GSVSLAM.ContinuousSlamControlGameMode`
和 `-SITPContinuousControl=<absolute-config.json>` 才构造运行时几何并显式启动组件。
配置字段为 `new_root, sequence_id, attempt_id, producer_commit, scene_sha256, slots, hz, width, height`。
`new_root` 必须不存在；source commit、场景构造清单与实际源码哈希由操作者冻结，不填历史工程的身份。
只用当前引擎内置 Cube/WorldGridMaterial 和灯，不读取旧城市地图，不生成玩家 pawn。

控制墙前表面在 UE X=200cm；相机 X=0、朝 +X、FOV90，Y/Z 按实际模拟时间平滑移动。
中心射线不被干扰物遮挡，理论光轴深度恒为 2000mm；横移不应使它变成径向距离。
0.5秒模拟预热后采样，固定30秒真实 wall watchdog。该入口只允许名义 `slots/hz <= 25秒`
的短控制；慢帧仍可能触发超时并保留前缀。正式300帧路线用通用组件及单独冻结的路线入口。
完成仅以采集器确认所有流关闭、哈希和完成文件写出均成功的状态判定，非空残片不算成功。
失败/超时退出非零，不删除输出；运行仍需使用共享 UE/GPU 锁、源码哈希和有截止时间的 bounded_job。
它是实际 UE 渲染的内置几何控制，不是正式研究数据集或跨场景样本。

## 2026-12-01 实际 UE 控制记录

设备 LAPTOP-8GS4N5SG，UE 5.8.2（CL56702186），RTX 5070 Ti Laptop；使用独立研究 worktree，
`UnrealEditor-Cmd -game -RenderOffscreen -d3d12`，共享锁和 bounded_job。没有加载旧城市地图或下载模型。
场景清单冻结构造源码、直接引用的 Cube/WorldGridMaterial、项目渲染设置与引擎版本摘要；
它不是全部引擎材质传递依赖的完整来源审计。每次是新的实际连续 attempt，同一构造场景的重复测量。

| 本地 attempt | 计划/交付 RGB-D 对 | 实际结果 |
|---|---:|---|
| v1 | 60/0 | OnRegister 重置 show flags，约束检查中止；空前缀保留 |
| v2 | 60/48 | 30秒 watchdog 超时，exit3；finalizer明确拒绝不完整采集 |
| v3 | 24/24 | 完整 intake/finalize/RGB派生/三seed回放评分；慢采样导致VO全部重新初始化 |
| v4 | 12/12 | 独立计时控制，编码/散列耗时0.53–0.69秒，磁盘阶段仅几毫秒 |
| v5 | 60/60 | RGB改为单遍无损快速压缩；完整链路通过，实测8.36Hz，未达目标10Hz |

所有图像、独立 raw 真值、源码/二进制哈希、任务状态、原生估计与失败原地保留于
本地 `output/s1-ue-capture-v1` 至 `v5`，不发布数据或日志。v2 的48张RGB均不同、uint8三通道；
中央64×64深度全部为2000mm。v3无重复RGB，24个slot无掉帧；观察间隔0.540–0.725秒，
超过冻结VO的0.5秒断档阈值，三个seed均0/24 tracked、ATE=null。这不是运行失败被删掉的样本。

v5 生产提交 `19859f8`；RGB-D输入指纹
`6815a9667586e0b6062d7da8029b8512deea7a3292d80ddfe09dec3195f44fa9`，
派生RGB指纹 `b96afa3c163b9ff3ca2e32c2e7ccfb71c0c8a09e1777f3cce28386fbf552437d`。
60个slot无掉帧、无重复RGB，深度有效率均为1；观察间隔最小/中位/最大为0.10193/0.11730/0.15269秒。
中央深度检查与后续全图解析几何检查分开报告，不能由输入schema通过推定完整标定正确。

`-SITPContinuousProfile` 仅在引擎私有日志输出阶段耗时，不改input/raw合同。
v5中位耗时：readback26.24ms、编码/散列76.25ms、图像写出4.76ms、行写出5.12ms，
总计113.60ms。RGB子阶段包含像素打包、深度量化与压缩，共66.83ms；深度PNG7.56ms、hash0.32ms。
初步磁盘flush猜测被实际计时否定，不能当已证根因；主要改进是去掉RGB尺寸探测引起的第二次压缩，
并使用引擎libPNG针对本地中间文件提供的无损FAST选项。它改变文件字节与体积，不改变PNG像素类型。
没有放宽VO时间阈值或重写旧输入时间来提高跟踪率。

v5 三seed结果相同：每次38/60 tracked（63.33%），其余slot仍计分；ATE仅36帧支持，
条件Sim(3) ATE约0.02884m，不能解释为整段米制定位误差或完整SLAM通过。
共有5个跟踪段，2个单帧段不能拟合ATE；1秒RPE只有3对，平移RMSE约0.11777m、旋转约2.6862°。
这些有限支持和明显漂移同样是结论的一部分，不能只展示较小的ATE。
仍无正式三路线研究数据集、官方方法R1/R2或跨场景成绩。

## 独立全图解析几何检查

```powershell
python ue5/tools/builtin_control_geometry.py <capture-root>/input <capture-root>/evaluation-raw `
  --scene-definition <frozen-scene-definition.json> --report <NEW-geometry-report.json>
```

此工具只属于评价侧，不能把 raw 真值或它的报告传给 VO。它核对场景清单字节哈希、固定recipe及
构造源码摘要，验证raw与input身份/采样时刻，并在处理前后复查传感器、真值、源码字节。
按11个已审计Cube的轴对齐包围盒和相机真实位姿逐像素求最近ray-box交点；
射线 UE 方向为 `(1,(u-cx)/fx,-(v-cy)/fy)`，交点参数直接是光轴厘米，不归一化为径向距离。
若几何源码不匹配，仍可给当前recipe的探索比较，但provenance明确为false，不能宣称来源核实。
它不审计全部传递材质依赖，也始终保持 `calibration_accepted=false`。

固定内部掩码要求3×3邻域期望深度全有效且跨度≤max(10mm,1%)，不根据实测误差挑像素。
全图、中央64×64、内部及其补集均分别报告计划/选中/有效/实际无效分母；掉帧或未知真值不消失。
报告路径必须新建且在原input/raw之外，源数据不修改。

v5实测：场景构造源码身份匹配，60/60帧，输入与独立真值哈希不变。

| 区域 | 实际比较像素 | 平均绝对误差mm | 最大误差mm | 大于1mm像素 |
|---|---:|---:|---:|---:|
| 中央64×64 | 245760 | 0 | 0 | 0 |
| 全图 | 18432000 | 0.001152 | 713 | 15 |
| 固定内部 | 17964988 | 0.000685 | 1 | 0 |

全部期望/实际深度均有效；全图15项大误差都在内部掩码补集中，残差像素位置与原图一并保留本地。
这支持当前控制下的光轴深度、K/像素中心与轴转换一致性，但边界异常仍需单独排查，
不能说“全图误差≤1mm”或以内部子集替代全图。换场景、动态物体、view扩展与材质效应仍需新控制。

固定recipe识别器使用受限文本模式，不是C++语义分析器。以后改变GameMode的Box变换、几何或相机模型，
必须同步人工审查解析对照与测试；源码哈希匹配只证明引用身份，不能替代这种审查。
本次60个相机raw姿态均为零旋转，位置符合冻结的连续正弦路径；按实际模拟时间计算的离散速度为
0.043–0.281m/s，未靠瞬移到预存视图重渲染拼接输入。

### 后续诊断（保持原全图指标不变）

15个大残差都位于预期深度不连续处；各实测值恰好等于该点解析3×3邻域中的另一表面深度，
最近差均为0mm，邻域最小跨度13mm。这提示光栅化边界覆盖差异，但没有证明原因；
不能据此删除这15个像素或将本次改写成全图通过。坐标、邻域和实测值保留本地geometry-boundary-triage.json。

另用同一真实帧的解码RGB，在本机已有MSVC与UE自带libPNG/zlib上做独立CPU微基准，
每选项3次取中位数，四种输出均经OpenCV解码逐像素相等。它没有运行UE或GPU。

| RGB编码选项 | 纯编码中位ms | PNG字节数 |
|---|---:|---:|
| simplified默认压缩、尺寸探测后再写 | 139.23 | 340119 |
| 当前单遍FAST | 16.60 | 335811 |
| 传统接口level1、无自适应filter（候选） | 8.87 | 372924 |
| 传统接口level0、不压缩（候选） | 0.47 | 923622 |

这是单帧、单机、很少次数的CPU诊断，不是UE端到端吞吐保证；候选尚未接入生产者或现场验收。
实际UE的RGB子阶段还包含打包、量化、分配和运行时竞争，不能直接从纯编码时间相减推断各项成本。
下一轮应先细分这些阶段，再衡量编码速度与写盘体积，不根据本表直接宣布10Hz达标。

## S1c实际接续

上述候选已在后续独立开发控制接入并重新UE编译，细分测量与两代正式三路线结果见[S1c](s1-route-capture.md)。
传统PNG错误路径按引擎libPNG模式局部处理setjmp，不跨越非平凡C++对象。两代各900对、全部失败保留；
最新采样合格而定位仍失跟，不覆盖上述历史短控制。

历史构造源码可用`--geometry-source <frozen/ContinuousSlamControlGameMode.cpp>`显式指定；
同份稳定字节用于摘要和固定recipe解析，报告不得覆盖输入/raw/源码，链接先于resolve拒绝。
六条逐像素几何报告保留全图和固定内部/补集，均不自动接受标定。
新准备额外冻结Entry.umap/BuiltData；已有两代清单未包含地图，不补写旧来源证明。
