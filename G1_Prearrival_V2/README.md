# A V2.0 到货前扩展（保留安全锁）
- `bash G1_Prearrival_V2/run.sh check`：新增纯软件测试。原回归另跑 `bash scripts/preflight_integration.sh` 和 `G1_PREFLIGHT_NO_BACKUP=1 bash scripts/g1_preflight.sh --robot-disconnected`（先 source offline）。
- `G1_TWIN_RECORD=1 bash G1_Digital_Twin/run.sh demo all`：独立域91；10Hz快照、RViz路线标记5Hz、Gazebo/MuJoCo降低刷新负载，1.5s显示端失效阈值未放宽。Marker地图保守降采样，仅显示用途。日志 `logs/twin_snapshot_*.jsonl`，最大128MiB；不含原始雷达/摄像头。`python3 G1_Prearrival_V2/record_report.py 文件` 分析采样，不等于延迟测量。
- `bash G1_Prearrival_V2/run.sh probe 实际网卡`：调用原只读 SDK 探针；现场厂商确认、支撑、网络隔离之后才运行。
- `bash G1_Prearrival_V2/run.sh hardware 实际网卡 --scan /实际扫描 --odom /实际里程计 --lowstate /实际LowState`：诊断连续性、时间戳、有效性、重复节点、发布者数量、TF。话题需用 `ros2 topic list -t` 先确认；可用 `--joint-topic /实际关节话题`。默认 scan/odom 均需有数据；缺少任何项 NOT_READY，不代表机器人故障。`nav` 增加 `/map`、map TF、5个生命周期GetState与导航Action存在性。只查询 GetState，不启动/激活Nav2，不发目标。不代表物理安全授权。
- `G1_PATROL_PROGRESS=1` 是原巡检执行器的可选结果回报开关，真实部署在完成安全审查后设置；按成功的 Nav2 result 统计，不按距离。当前原实机API仍只读，尚未接入真实运动任务后端；不提供启用运动命令。
- `bash G1_Prearrival_V2/run.sh api-mock`：原A本地Mock API。另一个终端 `bash G1_Prearrival_V2/run.sh mock-task`：只对本机 Mock 发测试巡检，打印 session/task ID。B 使用 observer token 读取。`api-readonly` 启动原真实只读API，不是急停。
- `bash G1_Prearrival_V2/run.sh observer-token`：在 logs 写仅 observer 权限文件（0600，不打印）；不要传 dispatcher/operator token。将此文件通过获批私密通道复制到 B 的 `private/a_observer.token`，之后删除传输副本。所有 token、音视频样本和日志不提交Git。
- 跨电脑优先用授权SSH端口转发；A不开放8765。B: `ssh -NT -o ExitOnForwardFailure=yes -L 127.0.0.1:18765:127.0.0.1:8765 用户@A实际IP`；需要A已有受限SSH服务、可信主机指纹和WSL实际可达。若未配置SSH，按IT要求设置仅允许该目标的专用转发账号/密钥，禁止shell/密码，网络防火墙只允许B。
- 真机数字孪生：实际型号、URDF（不能用预览文件冒充）、真实 joint 或 LowState 映射、TF/map 校验通过后，设置 `G1_TWIN_URDF=/已审核模型绝对路径`，在真机环境 `G1_TWIN_OBSERVE_CONFIRMED=YES bash G1_Digital_Twin/run.sh observe --joint-topic /实际关节 --root-frame 实际根帧 --map-frame map`。LowState 选项需 `--lowstate-topic /实际话题 --joint-map /审核JSON`，不得猜索引/符号。另终端同一URDF变量 `bash G1_Digital_Twin/run.sh view rviz`，成功后再 all。Gazebo 地图变更需重开；真实位姿缺失时无有效状态，不补假数据。V2只降低负载，实际长跑/渲染/真实同步仍需验收。
