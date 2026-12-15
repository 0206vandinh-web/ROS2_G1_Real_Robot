# G1 人形机器人真机控制与自主巡检系统

## 项目介绍

基于 Ubuntu 22.04、ROS2 Humble 和 Unitree SDK2 的 G1 真机联调准备工程。面向室内巡检与导览应用，建立 ROS2 导航业务与原厂运动服务之间的适配层，保留原厂平衡控制。当前已在 WSL2 完成核心 C++ 程序及 ROS2 消息包编译，截至 2026-12-15 已在开发者本机完成只读真机接入与遥控试验建图，正式运动、定位及导航仍未验收；最新进度见下方交接。

## 技术栈

C++、Python、Linux、CMake、Colcon、ROS2 Humble、CycloneDDS、Unitree SDK2、Nav2、SLAM Toolbox、AMCL、TF2、RViz2。

## 系统架构

```mermaid
flowchart TD
    A[巡检任务与点位配置] --> B[Nav2导航]
    B --> C[ROS2 cmd_vel]
    C --> D[速度适配器与限速]
    D --> E[独立SDK运动进程]
    E --> F[Unitree SDK2高级运动接口]
    F --> G[G1真机]
    G --> H[电机与IMU状态读取]
    G -.待适配.-> I[雷达与真实里程计]
    I -.待验证.-> B
```

## 早期功能基线（最新状态见下方交接）

| 模块 | 状态 |
| --- | --- |
| SDK2高级运动控制封装 | 编译通过，未实测 |
| 电机、IMU状态读取 | 编译通过，未实测 |
| ROS2速度指令适配、限速、超时检测 | 已编写，待离线验证 |
| 原厂手臂、音频示例 | 编译通过，业务封装待完成 |
| 多点巡检及导航结果处理 | 基础代码已编写 |
| SLAM建图、Nav2启动 | 接口及候选参数已准备 |
| 真实雷达、相机、里程计与TF | 待硬件适配与标定 |

## 工程目录

- `src/probe.cpp`：只读状态检测。
- `src/velocity_worker.cpp`：独立SDK运动进程。
- `src/velocity_bridge.py`：ROS2速度适配器，默认离线模式。
- `src/patrol.py`：多点导航任务。
- `config/waypoints.yaml`：实际场地巡检点，默认空列表。
- `scripts/`：环境安装、通信检测、建图与导航启动脚本。
- `vendor/`：本地官方依赖，不纳入本仓库版本控制。

## 环境安装

适用 Ubuntu 22.04 / ROS2 Humble。先安装 ROS2，再执行：

```bash
sudo apt install -y python3-numpy
unset PYTHONHOME PYTHONPATH
export PATH="/usr/bin:/bin:$PATH"
bash scripts/setup.sh
```

安装脚本默认使用 `/mnt/d/A VAM/G1_Real_Downloads` 作为 ZIP 缓存目录（WSL2）；原生 Linux 用户可按需修改脚本中的 CACHE 路径。官方 SDK2 和 ROS2 源码从官方仓库下载，也支持相应分支的 ZIP 文件。未固定 SDK 版本，后续版本可能需要兼容调整。

若 Ubuntu 22.04 的 yaml-cpp 0.7 在 H2x 示例中报缺少 `yaml-cpp::yaml-cpp` 目标，在 `vendor/unitree_sdk2/example/h2x/CMakeLists.txt` 的 `find_package(yaml-cpp QUIET)` 后加入以下兼容配置，再重新执行安装脚本：

```cmake
if(TARGET yaml-cpp AND NOT TARGET yaml-cpp::yaml-cpp)
    add_library(yaml-cpp::yaml-cpp ALIAS yaml-cpp)
endif()
```

已验证构建目标：`g1_probe`、`g1_velocity_worker`、`g1_loco_client`、`g1_audio_client_example`、`g1_arm_action_example`。ROS2 消息包 `unitree_api`、`unitree_go`、`unitree_hg` 已编译通过。

## 无硬件离线测试

所有终端从仓库根目录执行 `source scripts/env.sh offline`。离线模式使用 ROS_DOMAIN_ID=67、ROS_LOCALHOST_ONLY=1。

终端1：`/usr/bin/python3 src/velocity_bridge.py`（确认 DRY RUN）。

终端2：`ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}, angular: {z: 0.1}}'`。

终端3：`ros2 topic info /cmd_vel -v`，随后 `ros2 topic echo /cmd_vel`。

终端4：`bash scripts/make_nav_config.sh`，生成候选导航配置。

停止终端2，检查适配器超时归零。离线测试不连接真机、不发送实际运动请求。

## 真机联调原则

先确认机器人型号、固件、开发权限、网络接口及原厂控制模式。使用 `bash scripts/probe.sh NIC` 进行只读检测，NIC 替换为实际机器人网卡名称。不得将仿真地图、虚拟里程计或 MuJoCo 步态权重直接用于真机导航。真实雷达、里程计与TF必须实际验证；候选导航参数须标定。运动适配器不是安全认证控制器，有限时长指令及断网停止行为必须实测，保留原厂平衡控制和物理急停，现场需有人监督。运动授权服务没有认证，只能用于隔离可信网络。不得在未完成安全验收时开放自动导航。

## 与仿真工程的关系

- [G1 MuJoCo 运动仿真](https://github.com/0206vandinh-web/ROS2_G1_Guide_Robot)：双足步态及关节运动研究。
- [G1 Gazebo 联合导航仿真](https://github.com/0206vandinh-web/ROS2_G1_Gazebo_Navigation)：虚拟展厅、雷达、Nav2 与巡检业务验证。
- 本工程：使用相同的 ROS2 导航接口思路，替换为官方 SDK 真机适配层；并非两个仿真工程的完整源码合并。

## 官方依赖

- [Unitree SDK2](https://github.com/unitreerobotics/unitree_sdk2)
- [Unitree ROS2](https://github.com/unitreerobotics/unitree_ros2)

第三方资源遵循各自许可证。本项目为开发与联调准备工程，不代表宇树官方产品或已通过实机验收的交付系统。

<!-- G1_HANDOFF_20261215_BEGIN -->
## 2026-12-15 真机开发进度与 A/B/C 交接（当前状态）

> 状态说明：以下真机结果来自开发者本机终端日志；本次先同步交接文档。现场运行的新增代码（g1.sh、private/g1_full_rviz、maps 下指定源码）仍需从开发者 Ubuntu 工作区提交。不能仅凭当前远程 README 认为全套建图源码已同步、或正式 SLAM/导航已验收。原厂运动保护和 Real 锁保持不变。

### 1. 工程职责与仓库

| 工程 | 负责人 | 主要职责 |
|---|---|---|
| A（本仓库） | 具身智能工程师 A | G1 状态、传感器、SDK2、运动及动作适配；地图、定位、导航、避障、安全仲裁和真实执行 |
| [B：ROS2_G1_Intelligence](https://github.com/0206vandinh-web/ROS2_G1_Intelligence) | 具身智能工程师 B | 展品/人员视觉识别、语音 ASR/TTS、多模态、LLM、知识库、结构化意图；目标部署于 XC3588H-IPC-2A2R |
| C：G1_Management_Platform（计划独立仓库） | 全栈工程师 C | Web/数据库、地图版本、点位路线、剧本、讲解内容、知识库编辑、状态监控、唯一业务任务调度入口 |

A/B/C 分进程独立开发，最终集成需固定提交及协议版本；两套参考仿真工程继续独立。只有一台 G1，A 负责运动及安全联调，B 优先使用获授权的图像、音频离线回放。B 不直接发布 /cmd_vel、不操作关节或电机、不授予运动权限。C 解析地图坐标并分发，A 最终决定执行与否；急停以原厂物理安全路径为准。

### 2. G01–G11 需求、分工及验收

下表数值为需求/招标目标，不是已实现指标；关联编号沿用需求表。

| ID / 关联 | 功能范围 | 主责 / 配合 | 验收与待办 |
|---|---|---|---|
| G01 / 1,2,4,5,8 | G1 状态、位置、运动、相机、雷达、音频、动作、断连、急停和控制权冲突 | A；B 配合媒体 | 确认子型号/固件/传感器/SDK 权限；里程计、关节、IMU、点云已本机接入；相机、音频、真实动作、断连/急停/控制权尚待验收 |
| G02 / 1 | 自主建图、保存/加载/更新、地图版本及坐标系 | A；C 管理界面 | 1200㎡为目标；已有试验点云地图，精度、面积、闭环、版本管理待验收 |
| G03 / 2 | 定位、导航、动态规划、检测绕障及失败恢复 | A | “80% 动态障碍物环境中导航稳定性≥99%”为目标；先约定场景、分母、失败定义，正式导航未解锁 |
| G04 / 7,8,9 | 点位、路线顺序、到点姿态、驻留时间、保存/重载 | C；A 执行 | 地图版本、point_id、map 坐标统一；现场路线待测 |
| G05 / 7,8,9 | 导航、定时讲解、动作剧本、开始/暂停/续跑/结束及异常恢复，剧本机载本地加载 | C；A/B 执行 | 流程执行准确率≥99%为目标；定义完整流程及失败判定 |
| G06 / 7,10 | 网页编辑讲解、顺序、点位关联，同步后 TTS | C 管内容；B 播报 | 内容版本、到点事件及真实音频联动待测 |
| G07 / 3,4 | 展品识别、授权人脸录入、已录入/陌生人区分、触发问候/讲解 | B；C 管理 | 现场授权数据、准确率、误识拒识边界待确认 |
| G08 / 4,5 | 麦克风、网页文本、物体识别、降噪、唤醒、意图和应答 | B；C 提供网页 | 唤醒距离3–5m目标；现场噪声、语料和测量方法待定 |
| G09 / 5,6,10 | 资料导入、Q&A 编辑、检索、版本；本地/联网联合检索 | B；C 管理 | 学校资料、审核、网络条件待定；离线优先，联网仅在授权时启用，标注出处 |
| G10 / 5 | 语音转受控导航、讲解、动作任务，权限和安全限制 | B 解析；C 调度；A 执行 | ASR准确率≥98%、响应≤1.5s目标；定义指令集、测量起止及统计方法 |
| G11 / 未提供 | Web 导航参数、地图/点位/剧本、讲解、知识库、设备状态监控 | C；A/B API | 网页、权限、持久化及实际三方联调待验收 |

### 3. A 工程当前真机结果

- Windows/WSL2 mirrored、Ubuntu 22.04 / ROS2 Humble / CycloneDDS 真机通信已本机通过；读取 G1 里程计、关节、IMU、MID360 点云，RViz 29关节模型、位置和动作同步。
- 离线二维 SLAM 试验建图及实时水平扫描输入；实时二维地图质量待独立验收。
- 遥控三维点云累积建图：5cm 体素、500000 点容量上限，达到上限正常保存退出；已保存 500000 点 PLY、重新加载；后续一键测试保存 160115 点 PLY。
- 三维高度过滤、切片、候选墙面线框与透明面已试验；存在重影、碎片和未覆盖区域，不是建筑级 Mesh。
- DDS ParticipantIndex=auto、MaxAutoParticipantIndex=19；解决参与者索引耗尽后，预览数据及 TF 通过。
- 本机 g1.sh 一键启动关闭旧终端后通过：双端 ping 无丢包、五类预览话题收到数据、TF True、RViz 与 mapping 正常启动并保存；完整电脑和机器人重启后的恢复仍待测。
- 已备份现场配置和采集数据。现场地图/rosbag/备份不默认进 Git。

**仍未完成：** 正式时钟同步、动态外参、运动去畸变、三维配准/闭环、容量与性能优化、完整场地采集、重定位、Nav2 正式验收、动态避障、多点巡检、真实任务及动作 API、无线 DDS 与跨设备 A/B/C 联调。预览配置保持 model_confirmed=true、extrinsics_verified=false、clock_mode=preview、mapping_verified=false。禁止为演示解锁。

当前三维地图是里程计驱动点云累积，不是完整三维 SLAM；点数上限触发后不再采集。重启可能重置 odom，不自动延续旧地图。1200㎡等指标需独立实测。

### 4. A 一键启动与网络（本机已验证；新增文件待本地同步）

首次部署需准备原 README 依赖、SDK、URDF 和现场配置；不是全新环境安装器。机器人按原厂流程开机并安全静止，关闭旧会话，确认原厂控制权。

Windows PowerShell：`wsl -d Ubuntu`。Ubuntu：

```bash
cd ~/A3/G1_Real_Robot
code .
bash g1.sh mapping
```

仅当 NETWORK: PASS、PREVIEW DATA GATE: PASS、STARTED rviz、STARTED mapping、FRAMES 持续增加且 RViz 数据合理时，才按原厂安全规程低速遥控试验。脚本不发送运动命令。

| 命令 | 功能 |
|---|---|
| bash g1.sh audit | 文件/语法/网络配置检查，不是实时 DDS 验收 |
| bash g1.sh network | 恢复策略路由、检查双端 ping |
| bash g1.sh start | 实时预览 |
| bash g1.sh mapping | 实时试验三维建图、新地图 |
| bash g1.sh status / logs | 状态/最近日志 |
| bash g1.sh backup | 停止写入后备份关键源码、配置、地图和记录 |
| bash g1.sh view | 离线查看指定本机 PLY；路径以查看器配置为准 |
| Ctrl+C | 先安全停止机器人，再结束会话并尝试最终保存 |

日志 .g1_session/；地图 maps/live_3d/g1_3d_*.ply；备份 ~/G1_backups/。本机现场地址示例：eth1，192.168.123.99/24，G1 PC1 192.168.123.161、PC2 192.168.123.164，路由表12399、规则12390/12391，ROS_DOMAIN_ID=0；离线域隔离。不是所有场地通用配置。Windows secondary IP 丢失时先恢复 Windows，再启动 WSL。无线方案：官方 APP 或有授权的 SSH/NetworkManager 一次配网，电脑同一授权局域网；静止时断开外部网线，先 network 再 start，验证持续 DDS 数据。SSH 可登录不等于内部 DDS 可达。若网卡/IP/拓扑变化，统一修改 g1.sh、DDS XML、env_full.sh、run.sh 并回归，不改机器人内部运控 IP，不自行开启转发。当前无已实现的 wifi/wired 参数。无线断连/时延/丢帧尚未验收。

### 5. B 目标算力设备与部署

依据广州向成电子 XC3588H-IPC-2A2R 工控主机 V1.0（2025-04-28）规格书第2–7页；具体出货及选配以实机和合同为准。

| 项目 | 参数及部署注意 |
|---|---|
| CPU | RK3588，ARM64，4×Cortex-A76 + 4×Cortex-A55，最高2.4GHz |
| GPU / NPU | Mali-G610 MC4；RKNN 6 TOPS 三核；不等于 CUDA 或 LLM 实时性能 |
| 内存 / 存储 | LPDDR4 标配4GB，可选8/16GB；eMMC 标配64GB，可选128GB，TF扩展 |
| 通信 | 千兆 Ethernet，Wi-Fi 6 2.4/5GHz，BT5.1，4G/5G 模块选配 |
| 音视频 | 3.5mm 音频输出/MIC输入；HDMI2.0；3路USB2.0 HOST、1路USB3.0 OTG可复用HOST |
| 外设 | 2路RS485、2路RS232、4路GPIO |
| 电源 | DC12V/3A（DC5.5×2.0mm母座）；供电/极性/负载须厂家确认，断电接线，不接未经确认的24V |
| 系统 | Android11默认；列出 Ubuntu20.04、银河麒麟V10 SP1、星光麒麟1.0 |
| 工作温度 | 0–65°C；验证机载散热、供电和安装条件 |

B 先确认实际 Linux 镜像、内存、ARM64 ABI、NPU 驱动及外设。不要擅自刷机或混装系统仓库。

```bash
uname -m
cat /etc/os-release
python3 --version
free -h
df -h
ip -br addr
ls -l /dev/video* /dev/snd 2>/dev/null || true
```

A 的 ROS2 Humble 官方 Ubuntu 二进制环境是22.04（amd64/arm64），设备规格书只列20.04，不可直接假设兼容。优先 B 使用独立 HTTP API，ROS 图像桥在经验证的 Humble 环境运行；确需板端 Humble 时验证厂家22.04镜像/BSP或容器、设备驱动。参考 [ROS2 Humble](https://docs.ros.org/en/humble/Installation.html)。视觉模型评估 [RKNN-Toolkit2](https://github.com/airockchip/rknn-toolkit2) 与板端 Runtime/Lite2；语音先跑轻量 CPU 基线，LLM 按实际内存选量化模型；不得把 x86 wheel 直接用于 ARM64。离线预置 wheelhouse、模型及哈希、知识库和运行依赖，测 RAM/CPU/NPU、温度、首响/端到端延迟及持续稳定性。厂商 PDF 不默认上传。

### 6. A/B/C 对接方法

```mermaid
flowchart LR
    U[语音 / 视觉 / 网页] --> B[B 智能交互 RK3588]
    B -->|结构化意图 / 识别事件| C[C 业务调度]
    C -->|地图版本 / 控制租约 / 任务| A[A 安全执行]
    A -->|任务状态 / 到点 / 异常| C
    C -->|讲解与播报| B
    A <-->|SDK2 / DDS| R[G1]
```

A 远程仓库已有候选 v1.0.0 [接口合同](interfaces/API_CONTRACT.md)、[集成说明](docs/INTEGRATION_PREARRIVAL.md)、OpenAPI 与 schemas；B 远程仓库已有 [README](https://github.com/0206vandinh-web/ROS2_G1_Intelligence/blob/main/README.md) 和 interfaces/openapi.json，其中包含 /v1/intents/parse。B 原有 /v1/intent 与 /v1/tasks 属于自身业务 Mock，不能与 A /v1/tasks 请求体混用。B 三方接口说明含较早方案，优先冻结双方实际代码及 schema 后进行契约评审。

历史 G1_AB_Mock_Check.py 本地联调 PASS（临时 C 测试客户端），验证 navigate/entrance、action/wave、cancel、重复请求、旧地图拒绝及租约释放；simulated=true、real_locked=true、physical_motion_authorized=false，不是正式 C 或真实执行。

| 所属 | 方法与路径 | 语义 |
|---|---|---|
| A/B | GET /health | 进程健康与模式，非运动授权 |
| B | POST /v1/intents/parse | request_id、text → api_version、event_id、intent、point_id/action_id 等 |
| B | POST /v1/ask、/v1/asr、/v1/tts | 知识问答、转写、播报；请求体以 B OpenAPI 为准 |
| A | GET /v1/status | session_id、map_id/version、software_lock、状态 |
| A | POST /v1/lease/acquire | session_id、ttl_s（2–30）；申请租约 |
| A | POST /v1/lease/heartbeat、/v1/lease/release | 心跳与释放，心跳间隔小于半 TTL |
| A | POST /v1/tasks | dispatcher 提交受控任务；202不等于完成 |
| A | GET /v1/tasks/{task_id} | 权威状态，区分 simulated |
| A | POST /v1/tasks/{task_id}/command | pause/resume/cancel，以契约与实测为准 |
| A | GET /v1/maps、/v1/maps/{map_id}/{map_version} | 当前是合成地图，不可用于真机 |
| A | WS /v1/events | 状态快照，不是持久事件历史 |

Mock 示例：B 解析 `{"request_id":"demo-001","text":"去展厅入口"}`，C 用自身目录把 entrance 映射为模拟地图坐标。A 请求（只用于 Mock）：

```json
{
  "api_version": "1.0.0",
  "session_id": "<mock-session>",
  "lease_id": "<mock-lease>",
  "task_id": "<event-id>",
  "task_type": "navigate",
  "timeout_s": 20,
  "payload": {
    "map_id": "demo",
    "map_version": "1",
    "frame_id": "map",
    "pose": {"x": 2.0, "y": 2.0, "yaw": 0.0}
  }
}
```

动作 payload 为 action_id（wave/greet 是模拟标签）；实际单位米、弧度，C 不把 point_id 直接传作 A 位姿。鉴权使用 Bearer，C dispatcher，B 常规只读 observer，凭据本机保存不入 Git。会话重启改变 session_id，任务不自动恢复；重复请求按契约幂等，过期或旧地图拒绝，断线重连查权威状态。真实任务网关和运动后端未完成，A real-readonly 禁止所有写操作，包括软件 stop；不能代替物理急停。

A 本地 Mock：`bash scripts/setup_integration.sh`（依赖准备），`bash scripts/run_integration.sh mock --port 8766`（独立离线 shell）。B 本地 Mock：`bash scripts/setup.sh`、`bash scripts/run_mock.sh`，默认 127.0.0.1:8765。两者各自 health、OpenAPI 检查；从实际测试器或经批准的 C 客户端对接。跨机器须受控网络、身份/TLS、凭据和访问限制，不把未加固 API 暴露公网或共享办公网。

A 预览内部话题 /g1_viz/odom、/g1_viz/cloud、/g1_viz/scan、/g1_viz/joint_states、/g1_viz/imu、/g1_viz/live_3d_map，隔离 TF /g1_viz/tf、/g1_viz/tf_static。调试话题非稳定业务契约；B 不需订阅整幅高带宽点云。图像/音频由 A/B 共同确认来源、QoS、时间戳和权限；原厂接口由 A 适配，B 做业务处理。

### 7. B 当前能力、未完成工作

B 仓库已有基础 REST/WS、展品颜色特征、可选 YuNet/SFace、Vosk、VAD、eSpeak NG、轻量哈希检索/摘录式问答、意图与模拟调度。已有的不是正式现场精度或机载性能。B 仓库 [验收报告](https://github.com/0206vandinh-web/ROS2_G1_Intelligence/blob/main/docs/验收报告.md) 记录 2026-12-09 基线 Mock 10 PASS、Offline 8 PASS/9 SKIP、Real 未执行；开发者后续本机记录 Mock 11 PASS、Offline 11 PASS/6 SKIP，属于不同运行记录，不替换仓库原报告，仍须以实际最新 logs 复核。B 的 RK3588 实机未验收。

| 待完成 | 实施与验收 |
|---|---|
| 真人中文 ASR / 远场唤醒 | 已有代码及小模型准备记录，补真人语料、噪声、3–5m唤醒、98%准确率、≤1.5s；区分 CER、整句准确率及端到端首声 |
| 展品及授权人员/陌生人识别 | 实拍、光照/距离/遮挡，阈值、误识/拒识；同意撤回和删除；不上传生物样本 |
| USB/ROS 相机 | RK3588 V4L2、实际驱动、帧率、内参、Image/CameraInfo、QoS及热拔插 |
| 麦克风 / 扬声器 / TTS | ALSA 设备、16kHz PCM、真录音与播报、AEC/半双工、打断恢复及延迟 |
| 本地 LLM / RAG | 实际模型、学校资料、语义检索、版本、依据及拒答；真实问答和资源压力 |
| 授权联网搜索 | 真实服务、来源审核、超时、离线回退；隔离部署不强制外网 |
| 原厂媒体接口 | 厂家 SDK 权限与返回码，A 提供媒体适配，B 不抢占硬件 |
| RK3588 部署 | ARM64 依赖、RKNN、离线资源、自启动、监控/回滚、散热、内存、长时间稳定 |
| A/B/C 真联调 | C 实际调度器、跨主机安全协议、点位/地图/剧本版本、取消、异常/重启对账；Real 锁保持直到验收 |

B 工程师在独立开发环境按 B README 运行：

```bash
cd ~/work/ROS2_G1_Intelligence
bash scripts/setup.sh
bash scripts/setup_models.sh asr-small # 仅联网准备阶段，部署离线预置
bash scripts/prearrival.sh check
# 在独立终端启动 bash scripts/run_mock.sh 后
curl --noproxy '*' http://127.0.0.1:8765/health
```

本机 A/B 测试器如已取得，在不带 G1_REAL_NIC 的离线 shell 运行：`python3 "/mnt/d/A VAM/G1_AB_Mock_Check.py" --a "$HOME/A3/G1_Real_Robot" --b "$HOME/work/ROS2_G1_Intelligence"`。该测试器不在 A 当前远程树中，需团队提供。B 不依赖 A 的源码或 Python 包。

### 8. 下一阶段与交付边界

A：重启复现、无线 DDS、记录原始同步数据、容量及配准/去畸变、完整地图与重定位，随后安全导航验收。B：确认工控机镜像和实际内存，ARM64 离线部署及真实音视频/模型验收。C：任务分发、地图/点位/剧本、内容、状态、权限。顺序：固定协议 → 本地 Mock → C 客户端 Mock → 跨机 Mock → 静止真机读状态 → 批准的受控真机任务 → 现场指标验收。每次记录 commit、软硬件及地图版本、模式、日志和测量口径。

本次文档提交不上传现场地图、录包、备份、密码、token、SSH 私钥、人脸和录音；新增现场代码由开发者从本机审查后同步，避免将未实测替代代码冒充已验证版本。
<!-- G1_HANDOFF_20261215_END -->
