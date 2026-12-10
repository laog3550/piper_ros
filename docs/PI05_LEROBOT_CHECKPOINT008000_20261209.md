# 8000步LeRobot权重接入既有真机推理程序

本次按用户要求复用checkpoint29999使用的相机采集、异步动作块交接、控制器和回位入口，新增LeRobot/PyTorch加载后端。新配置为`config/pi05_checkpoint008000_lerobot_runtime.json`，入口为`tools/vla_contract/pi05_lerobot_control.sh`。

当前权重来自`/home/mips/Desktop/modelweigts/model.safetensors`，SHA-256为`43ff92b08787e5cebae22ed15bff2ade3509f11ad9049eb34cb09ada58ff3221`。模型按提供的`training.json`标记为第8000步。配套文件位于同目录的补充包，`offline_checkpoint/`整合权重、处理链和本地tokenizer；其中前处理配置副本修正了tokenizer的旧服务器绝对路径。加载器逐文件核验15个固定指纹，直接使用`strict=True`加载完整模型。

## 控制接口

该权重使用14维绝对位置：左臂六关节、左夹爪、右臂六关节、右夹爪；关节单位rad，夹爪单位m。内部仍填充至32维，输出16步，训练采样率10Hz。

现有采集器把CAN开口加上闭合参考，保存成旧运行时raw坐标；新适配器在输入处减去同一参考，得到训练所用开口。输出反归一化后加回参考，原控制器再转换为CAN开口。左右闭合参考分别为−0.0018m、−0.0011m。转换不取绝对值、不裁剪，不对关节做ALOHA/Trossen变换。三路RGB依次映射为顶视、左腕、右腕，预处理继续使用checkpoint内保存的训练分位数和tokenizer。

该模型不输出29999模型末尾的两维力矩。运行配置采用现有14维位置模式，夹爪驱动力矩限额由执行参数给出，默认每侧0.5N·m。旧16维模型的`--gripper-feedback-control`、接触补偿和依赖模型力矩目标的抓取流程不能与该配置混用；维度、模式不匹配会被拒绝。

初始姿态检查、回位配置、动作限幅、跨块平滑和400ms观测时效规则沿用当前程序。相机来源沿用29999配置引用的`camera_source_profile.pi05_runtime_20261208_v1.json`。

## 本机入口

仅加载和预热：

```bash
bash /home/mips/piper_ros/tools/vla_contract/pi05_lerobot_control.sh prepare
```

只读采集真实相机和反馈，推理一次，不创建机械臂执行器：

```bash
bash /home/mips/piper_ros/tools/vla_contract/pi05_lerobot_control.sh observe
```

连续读取3秒现场观测，检查原交接时效和动作投影，不创建CAN控制器：

```bash
bash /home/mips/piper_ros/tools/vla_contract/pi05_lerobot_control.sh timed --inference-only --duration-seconds 3
```

执行一个1.6秒动作块，或连续运行指定时长：

```bash
bash /home/mips/piper_ros/tools/vla_contract/pi05_lerobot_control.sh infer
bash /home/mips/piper_ros/tools/vla_contract/pi05_lerobot_control.sh timed --duration-seconds 10
```

其余执行参数传给原程序，例如`--gripper-effort-nm 左 右`。以上`infer`、未加`--inference-only`的`timed`会在检查通过后提交实际动作；`prepare`、`observe`和`timed --inference-only`不提交动作。日志和结果写入`/home/mips/piper_ros/.offline/real008000_lerobot/`，与原程序共用推理互斥锁。每次启动约70秒用于完整指纹校验、加载和预热；运动时长从实际执行开始计算。

软件急停与回位仍使用原入口：

```bash
bash /home/mips/piper_ros/tools/vla_contract/pi05_real_control.sh estop
bash /home/mips/piper_ros/tools/vla_contract/pi05_real_control.sh initial
```

独立Python环境为`/home/mips/Desktop/modelweigts/.venv-pi05/`。固定LeRobot 0.4.4及专用Transformers 4.53.3的源码提交与训练记录一致，使用PyTorch 2.7.1/CUDA 12.6。`runtime-requirements.txt`记录主要依赖；运行时禁止模型、tokenizer联网下载。原文件是FP32，推理采用BF16常驻参数和BF16运算；CUDA图捕获去噪模块的原算子序列以减少调度开销，仍执行原来的10步去噪。每轮观测复制新的前缀KV、动作和时间，固定版`embed_suffix`的常量注意力标记改由同值GPU算子构造。可用环境变量`PIPER_LEROBOT_TIMEOUT_SECONDS`调整含加载和预热在内的总超时，默认300秒。

## 验证范围

纯离线测试覆盖夹爪坐标往返、负开口保留、RGB相机顺序、14/16维模式拒绝、固定指纹和既有控制逻辑。合成输入已通过813个张量的严格加载、有限16×14输出检查。

`/home/mips/Desktop/modelweigts/lerobot_runtime_validation.json`记录原加载接口在真实历史观测上的离线推理耗时、CUDA图与原始前向的输出差异。现场只读验证结果保存在对应`observe_*`目录。本次接入及离线验证不产生任务成功率结论。

现场连续只读验证已通过，结果在`/home/mips/piper_ros/.offline/real008000_lerobot/timed_20261209_134725/result.json`，副本为`/home/mips/Desktop/modelweigts/live_runtime_validation.json`。3秒完成15次推理，15次均满足原交接时效；推理163.6～189.9ms，中位169.9ms，交接检查时观测年龄247.1～290.4ms。CUDA图与原始BF16前向在同一历史观测、同一噪声下的224个动作值最大差异为0。相关测试套件89项，其中2项GPU检查在固定推理环境另行通过；另对左臂保持与预测诊断进行了14项检查。

本次现场原始预测出现小幅关节越界，连续程序的既有投影规则可以处理，15次推理的最大关节修正为2.36°。投影后全部通过静态边界检查。单次`infer`使用严格原始动作检查，会拒绝这种越界；连续`timed`继续使用原投影、速度限幅和驱动限位读回。只读验证未启动CAN控制器，运动指令数为0；实际执行时还须通过原控制器读回的硬件限位和实时反馈检查。

提供的训练记录仍标记`offline_experimental_unreviewed`、`deployment_approved=false`、`latch_confirmed=false`。这些是原训练包的来源与验证状态；接入程序不会把它们改写成已完成实机任务验收。
