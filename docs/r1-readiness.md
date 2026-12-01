# MASt3R-SLAM R1 运行前核查（2026-12-01）

**历史快照：**下文保留执行前的只读核查，不代表当前机器仍未安装或下载。后续首个兼容性窗口已执行，环境、制品及实际CUDA IPC失败见[R1执行记录](r1-compatibility.md)。完整SLAM仍未启动，静态核查和平台控制均不构成R1成功。

状态：**未运行、未下载权重或样例**。沿用S0主选，不因UE测试成绩切换方法。
本记录是官方冻结源码、条款、HTTP响应头和本机只读环境核查，不是GPU运行结果。

## 当前执行优先级与窗口

R1已提前为当前P0，不依赖UE输入或弱VO成绩；它只使用冻结的官方样例。按[研究计划](research-plan.md#s1c后计划调整2026-12-01issue-50)，首个兼容性工作窗累计wall≤2小时，含准备/下载/构建并保留进程树清理余量，最多2编译进程。该窗口是投入上限，不能当作完成时间承诺。

先记录独立环境与源码/依赖revision、用途条款和制品摘要，再验证扩展与最小官方入口。原样构建与sm_120兼容patch分开登记。窗口末必须留下可运行证据或实际阻塞；新尝试须说明新依据，不无限重试同一失败。后备也须独立满足相同资源/许可条件，不自动切换或同时安装两个框架。

最小R1分别登记“官方入口完成”和“定位/地图指标是否可评价”。缺逐帧状态时明确未测，不从最终关键帧TXT补覆盖；这次最小运行不能替代正式定位验收。R1实际运行仍以10GiB显存/24GiB RAM/600秒每序列为上限，包含初始化和保存。本文目前仍是未执行状态。

## 当前实际缺口

设备LAPTOP-8GS4N5SG，Windows 11专业版，内核10.0.26200；RTX5070Ti Laptop，12227MiB，
驱动592.27，实测计算能力12.0（sm_120）。Windows当前Python3.14.3，包元数据torch2.11.0+cu128，
未找到torchvision；Windows PATH未找到nvcc、cmake、conda。

后续只读核对发现WSL2 Ubuntu已在运行（另有停止的kali-linux，本轮未启动它）。Ubuntu24.04.4、
内核6.6.87.2、同主机，系统Python3.12.3；只读包元数据有numpy1.26.4，无torch/torchvision/FAISS/scipy。
未加载用户profile的PATH可找到cmake/g++，未找到nvcc、conda、python3.11或ninja。
没有扫描其他虚拟环境，不能由系统环境推断所有Linux环境。未导入CUDA、安装依赖或更改已有环境。
WSL是可另行准备的候选，不等于当前独立R1环境已经可用，也不消除sm_120构建缺口。

冻结提交[e6f4e3d](https://github.com/rmurai0610/MASt3R-SLAM/tree/e6f4e3d474fad0e11f561482012be864ba8c3f17)
的[setup.py](https://github.com/rmurai0610/MASt3R-SLAM/blob/e6f4e3d474fad0e11f561482012be864ba8c3f17/setup.py)
显式列出sm_60/61/70/75/80/86的cubin，没有前向兼容PTX。
按这份架构列表直接构建的自定义内核不能覆盖本机sm_120；这与安装了较新的PyTorch是两回事。
单设TORCH_CUDA_ARCH_LIST也不能消除源码中显式架构参数，参见
[PyTorch扩展构建器](https://github.com/pytorch/pytorch/blob/v2.7.1/torch/utils/cpp_extension.py#L2303-L2322)
和[NVIDIA Blackwell兼容说明](https://docs.nvidia.com/cuda/blackwell-compatibility-guide/index.html)。
这是一项静态确认的默认构建不兼容，不是已经执行过的R1失败。

[官方安装](https://github.com/rmurai0610/MASt3R-SLAM/blob/e6f4e3d474fad0e11f561482012be864ba8c3f17/README.md#installation)
主要测试Ubuntu/Python3.11，指定PyTorch2.5.1及配套torchvision/torchaudio/CUDA。
冻结依赖的numpy1.26.4支持Python3.9–3.12，不能直接套到当前3.14环境，见
[NumPy发行说明](https://numpy.org/devdocs/release/1.26.4-notes.html)。
本机VS18也超出[CUDA12.8 Windows官方工具链表](https://docs.nvidia.com/cuda/archive/12.8.1/cuda-installation-guide-microsoft-windows/index.html)
所列版本。以上不等于已尝试安装或编译。

后续选择需单独登记：使用兼容GPU的独立Ubuntu环境做严格原样R1，或以冻结提交为基线，
审查并保存Blackwell构建兼容差异，再验证独立Python3.11及匹配的PyTorch/CUDA。
不偷偷改用windows分支；该分支改变多进程实现，属于另一版本。
升级PyTorch还须复核[反序列化行为变化](https://docs.pytorch.org/docs/2.7/notes/serialization.html)，
不得用全局绕过保护代替权重来源和加载兼容性核验。

## 权重、数据与许可

SLAM本体采用[CC BY-NC-SA4.0](https://github.com/rmurai0610/MASt3R-SLAM/blob/e6f4e3d474fad0e11f561482012be864ba8c3f17/LICENSE.md)。
vendored模块、Eigen、pyimgui/ImGui、ASMK、LieTorch及训练数据各有独立条款，不能只读顶层LICENSE。
冻结树中的Eigen gitlink为bddaa99e151244402c6e804e01b970288650da6b，pyimgui为
c79137d6c47040e6ce226f8109868a3018d5354b。无revision的LieTorch安装URL须另锁提交，
内置in3d的独立许可覆盖仍需确认，见[第三方声明](https://github.com/rmurai0610/MASt3R-SLAM/blob/e6f4e3d474fad0e11f561482012be864ba8c3f17/thirdparty/mast3r/NOTICE)。
不新增本项目许可证，也不把第三方代码复制到公开仓库。

三份[NAVER原制品](https://github.com/naver/mast3r/blob/64027e3d603f326e7e1e572b5dd45839bd1a475c/README.md#checkpoints)
的HEAD响应为200，但实际字节尚未取得，SHA-256均未核验：

| 制品 | 响应长度bytes |
|---|---:|
| MASt3R主checkpoint（.pth） | 2754910614 |
| 对应_retrieval_trainingfree.pth | 8399111 |
| 对应_retrieval_codebook.pkl | 268435691 |

响应长度/ETag不是制品摘要。检索文件与码本必须配对，不能借另一份Hugging Face safetensors的LFS哈希。
[CHECKPOINTS_NOTICE](https://github.com/rmurai0610/MASt3R-SLAM/blob/e6f4e3d474fad0e11f561482012be864ba8c3f17/thirdparty/mast3r/CHECKPOINTS_NOTICE)
列有独立训练数据条款，含MapFree对商业赞助等用途的限制；未找到检索制品可单独豁免的官方说明。
来源/用途适配未核实前，不能凭可下载链接宣称权重已就绪。

官方样例TUM fr1/room的[数据许可与引用](https://cvg.cit.tum.de/data/datasets/rgbd-dataset#license)
为CC BY4.0；[归档](https://webshare.cvg.cit.tum.de/g/rgbd/dataset/freiburg1/rgbd_dataset_freiburg1_room.tgz)
HEAD为782381450bytes，时长48.90秒，未下载、未核验SHA。
上游批量脚本下载九条序列，最小R1无需全取。

## 满足上述条件后的最小验收

在项目专用环境记录全部依赖/子模块提交、构建参数、制品来源与实际SHA，然后先测自定义CUDA内核、
CUDA进程间共享及NumPy/FAISS兼容。不要复用兄弟项目环境。
官方无窗口入口为：

```bash
python main.py --dataset datasets/tum/rgbd_dataset_freiburg1_room/ \
  --config config/eval_calib.yaml --no-viz --save-as r1/fr1-room/run-0
```

命令尚未执行。配置默认stride=2；no-viz只关闭窗口进程，仍有GUI模块导入、manager与后端进程。
须以完整进程树计算初始化、显存、共享内存与保存成本，不把无窗口当作无其他依赖。
预算仍为10GiB峰值显存、24GiB RAM、600秒/序列，是否可行只能实测；
关键帧固定缓冲、网络权重和临时张量不能仅用checkpoint文件体积估计。

原生TXT是最终关键帧TUM轨迹，另有PLY和PNG，见[输出实现](https://github.com/rmurai0610/MASt3R-SLAM/blob/e6f4e3d474fad0e11f561482012be864ba8c3f17/mast3r_slam/evaluate.py#L15-L85)。
不能从关键帧TXT反推全部交付帧跟踪覆盖，不能把最终回环轨迹当逐帧因果输出。
R1需单列输入读取、逐帧状态、最终优化、全部运行/失败和隔离真值评分；本轮没有R1/R2结果。
