# G1 人形机器人真机控制与自主巡检系统

## 项目介绍

基于 Ubuntu 22.04、ROS2 Humble 和 Unitree SDK2 的 G1 真机联调准备工程。面向室内巡检与导览应用，建立 ROS2 导航业务与原厂运动服务之间的适配层，保留原厂平衡控制。当前已在 WSL2 完成核心 C++ 程序及 ROS2 消息包编译，尚未完成实机验证。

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

## 功能与当前状态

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
