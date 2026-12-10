# G1 Digital Twin — A 工程独立扩展包（第一版）

目标：同一份 G1 位姿、关节、地图、路径、实际轨迹及巡检状态驱动 RViz、Gazebo Classic 11、MuJoCo。三端是**只读运动学镜像**，不执行任何真实或模拟电机控制，不启动 SDK 控制器，不解除 A 工程安全锁。无真机演示路线和挥手/步态是合成的，不是 Nav2 规划或双足动力学结果。

## 安装（无需修改原有文件）
从 PowerShell 执行 `wsl -d Ubuntu-22.04`，然后：
```bash
cd ~/A3/G1_Real_Robot
unzip -n "/mnt/d/A VAM/G1_Digital_Twin.zip" -d "$PWD"
code .
source scripts/env_full.sh offline
bash G1_Digital_Twin/run.sh check
```
如已有同名目录，`unzip -n` 不覆盖；不要混用不同版本，建议先检查旧目录。运行时数据位于 `~/.cache/g1_digital_twin`，不属于源码。不要提交真实地图、轨迹或 vendor 模型、虚拟环境。

## 先看 RViz
```bash
bash G1_Digital_Twin/run.sh demo rviz
```
自动从既有 preflight 日志查找最新 `PREVIEW_ONLY_g1_mode15.urdf`，使用原模型和绝对 mesh URI。也可 `export G1_TWIN_URDF=/absolute/path/to/model.urdf` 指定已确认的 pelvis-root 模型。RViz 固定坐标 map，机器人描述来自 robot_state_publisher。演示先挥手约 8 秒，再沿四点路线运动约 39 秒。蓝色路线、绿色已走轨迹、黄色当前点。终端与 RViz 显示进度。按 Ctrl+C 关闭；避免与此前域 91 的演示并行。

## Gazebo Classic 11（仅此版本，尚未在你的电脑验证）
`run.sh check` 确认 gzserver、gzclient、Gazebo C++ 开发包均存在。若仅有现代 `gz sim` 或 `ign gazebo`，不要强装旧版；需另做现代 Gazebo adapter。Classic 已停止官方维护。Ubuntu 22.04 上先检查 `apt-cache policy gazebo libgazebo11-dev`；仅在确实使用 Classic 11 且有可用候选时，才自行安装缺失依赖。编译：
```bash
bash G1_Digital_Twin/run.sh build-gazebo
bash G1_Digital_Twin/run.sh demo gazebo
```
URDF 每个 visual 的网格、局部变换及关节正运动学被转换成静态视觉模型，Gazebo world 插件只更新镜像模型位姿（不使用控制器或动力学）。不是单一可受力的 Gazebo G1 模型，不提供碰撞、接触或平衡仿真。地图墙体为 2D 栅格挤出近似，未知空间不显示为已知障碍。蓝/绿路径点、完成/当前点颜色；进度文字在共用终端。地图版本改变时停止镜像并提示重启 Gazebo。地图矩形上限 600，路径最多 100 个显示采样，巡检点各颜色池上限 40。使用独立 Gazebo master 127.0.0.1:11491，不连真机。

## MuJoCo
```bash
bash G1_Digital_Twin/run.sh setup-mujoco
bash G1_Digital_Twin/run.sh check
bash G1_Digital_Twin/run.sh demo mujoco
```
仅在缺失时安装 MuJoCo Python 3.3–3.x（独立 .venv），缺失时克隆 Unitree 官方 unitree_mujoco 仓库。已有模型时直接 `export G1_TWIN_MJCF=/absolute/path/to/scene_29dof.xml`；已有可用 Python 环境时 `export G1_TWIN_MJ_PY=/absolute/path/to/python`。若 GitHub 下载失败，不重装环境；使用已有官方模型或经确认的下载方式。运行要求根 body 为 pelvis、唯一 free joint，且可动关节名称集合严格与 URDF 相同；不匹配时停止，不猜测映射。使用 qpos + mj_forward，不调用 mj_step。地图及路径由 user_scn 绘制，3D 地图上限 300 矩形，路径每条最多 100 采样点；进度在终端。实际模型轴、零位、根位姿需要硬件验收。

## 三端同步
先单端验证，再：
```bash
bash G1_Digital_Twin/run.sh demo all
```
三端共用一个 20 Hz 名义速率的本地原子 JSON 状态源，实际渲染速率依机器负载，不承诺同步延迟；任何显示进程结束会关闭本次全部演示。各端读取最近快照，非逐帧锁步。快照失效后 RViz 标记红字、MuJoCo 冻结并标红、Gazebo 隐藏机器人并标红。所有 viewer ROS 话题使用 localhost-only domain 91；不发布 /cmd_vel、SDK 命令、导航 Action 或硬件服务调用。

## 真机到货后：只读观察模式（尚未实测，禁止直接视为完成）
1. 先用厂商流程和 A 的只读检查确认真实型号、关节顺序与符号、实际定位和坐标系。需要真实时间戳 /joint_states、完整 map→pelvis TF、保存后加载的 /map、Nav2 实际 Path 话题及真实巡检反馈。平面 map→base_link 并不能代替全身根节点的真实 6D 位姿；不允许用合成高度、cmd_vel 积分或默认关节角伪装成真实数据。
2. 在经核对的**真实 ROS 环境**中启动 observer（下面是候选话题，必须先核对，脚本不自动配置网络）：
```bash
cd ~/A3/G1_Real_Robot
# 已手动 source 经确认的只读真实 ROS 环境；不启用任何运动
export G1_TWIN_OBSERVE_CONFIRMED=YES
bash G1_Digital_Twin/run.sh observe --joint-topic /joint_states --map-topic /map --plan-topic /plan --map-frame map --root-frame pelvis --progress-topic /patrol/progress
```
如果现有硬件只有 unitree_hg/msg/LowState，可改用 `--lowstate-topic <核对后的话题> --joint-map <审核后的JSON>`，JSON 必须覆盖全部可动关节，例如 `{"某实际关节名":{"index":0,"sign":1,"offset_rad":0.0}}`（仅格式示例，不是有效映射）。程序只订阅 LowState，使用收包时间近似关联最近有效 TF，明确标记 OBSERVED_RECEIPT_TIME；不是精确硬件同步。必须确认 DDS 来源和时间戳。标准 JointState 使用消息时间查询 TF。
3. 另一终端（脚本自动隔离 viewer 域）启动：
```bash
bash G1_Digital_Twin/run.sh view rviz
# Gazebo / MuJoCo 单端验证成功后可改为 view all
```
4. `patrol_progress.py` 提供可插入实际巡检执行器的发布助手。必须由真正的任务接受/到达/取消/失败事件调用 `update(waypoints,completed,status)`，只有收到真实成功结果才增加 completed。该助手尚未接入 A 的执行器，不会自动伪造巡检进度。候选协议是 std_msgs/String JSON：`{"frame_id":"map","waypoints":[[1.0,2.0],[3.0,4.0]],"completed":1,"total":2,"status":"RUNNING"}`；每 0.5 s 更新，超过 2 s 未收到则 UNKNOWN。真实进度定义为已完成点位比例，不等于行驶距离。计划路径缺失或超过 5 s 则不显示；实际轨迹由已观测位姿组成（保留最近 1000 个采样点）。地图版本改变清空旧路径和进度；Gazebo 需要重启加载新地图。实际地图无法由二维栅格恢复真实展厅纹理、物体高度或材质。

## 验证与限制
```bash
cd G1_Digital_Twin
PYTHONPATH=. /usr/bin/python3 -m unittest discover -s tests -v
bash -n run.sh
```
交付时 Python 语法、Bash 语法、RViz YAML、合成 URDF 正运动学、演示进度、栅格地图、文件原子更新和 Gazebo world XML 构造已检查。没有 ROS2/Gazebo/MuJoCo 运行环境的容器无法进行图形运行或编译 Gazebo 插件验证；模型真实性来自用户本地文件和官方模型下载，不内置或重新绘制。真正的同步性能、真实地图、全身动作、巡检进度、Gazebo Classic 插件运行均需用户端和到货后的验证。当前不包含完整 Gazebo 双足物理控制器、现代 Gazebo adapter、真实 SDK 索引标定或 rosbag 回放。A/B 既有接口、业务和安全配置保持原样。
