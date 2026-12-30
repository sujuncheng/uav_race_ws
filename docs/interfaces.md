# 运行接口与边界

## 坐标和观测

所有任务坐标使用米和弧度。原点是 5 × 5 m 净场的西南角，X 向东、Y 向北、Z 向上。地垫铺装的 5.4 m 外缘不能作为围栏。地图右上为东北，航向正角沿俯视逆时针。

- S 中心为 (0.65, 0.85)。前视相机默认光轴指向机头，图像上方朝机体上方，右方指向机体右侧。
- 设定位系起飞点为 `map_start`，定位系 +X 在场地中的方向为 `map_yaw`，起飞垫中心为 S0。场地位置由 `S0 + Rz(map_yaw) × (p_map - map_start)` 求得。控制速度只做逆旋转。MAVROS 的 `map` 与已配准点云须共用方向和零点，偏差需要先通过底座标定或转换节点消除。
- `camera_xyz` 是光心在前左上机体系中的坐标。矩阵 `body_from_optical` 的三列分别是图像右、下、前在机体系中的轴向。代码检查正交性及右手系，按采样时刻使用机体完整四元数。
- 若使用下视测距，配置 `range_topic`、探头机体安装平移 `range_xyz` 和静止时读数 `ground_range`。按姿态修正斜距和杠杆臂。仅适用于平整、无遮挡地面。滑轨、靶板、横梁等可能引入阶跃，应在上游处理。缺失或延迟超过 0.12 s 时丢弃对应位姿。留空时使用定位系 Z 减起飞高度。SITL 选择测距，实机需据机载硬件配置。

| 输入 | ROS 类型 | 约定 |
| --- | --- | --- |
| `/mavros/local_position/pose` | geometry_msgs/PoseStamped | map，位置和有效单位四元数，单调时戳 |
| `/cloud_registered` | sensor_msgs/PointCloud2 | 默认 camera_init，已配准 XYZ float32，单位米 |
| `/usb_cam/image_raw` | sensor_msgs/Image | bgr8 或 rgb8，光学帧 |
| `/usb_cam/camera_info` | sensor_msgs/CameraInfo | 需与图像分辨率、帧名相同。K 非零，原图可带 plumb_bob 或 rational_polynomial 畸变 |
| `/camera/depth/image_raw` | sensor_msgs/Image | 与 RGB 光学帧、分辨率一致的光轴深度，32FC1 米或 16UC1 毫米。使用可覆盖门框的配准点云时可禁用 |
| 可选下视测距 | sensor_msgs/Range | 沿机体负 Z，量程内，单位米 |
| `/uav_ctrl/state` 和 `/uav_ctrl/ready` | std_msgs/String 和 Bool | 飞控控制权和底座健康状态 |
| 可选 `/mavros/rc/in` | mavros_msgs/RCIn | 只读发令开关 |

相机处理在独立工作线程运行，优先使用最新帧。图像与位姿允许偏差 0.10 s，有前后两帧时进行位置线性插值和四元数球面插值。CameraInfo 需在 0.12 s 内，点云在 0.25 s 内，对齐深度在 0.06 s 内。实际飞行需验证高速运动对应的投影误差。各输入消息必须同钟，话题名见 [YAML](../src/race_mission/config/vehicle.example.yaml)。

## 定位与仿真差异

- 实机部署复用 `~/uav_base_ws` 中的 Livox 驱动、FAST-LIO、里程计桥接、MAVROS 和控制器。按底座的 `docs/localization.md` 核对 `/Odometry`、`/mavros/odometry/out`、`/localization/quality`、`/uav_ctrl/localization_status`。检查飞控是否真正融合机载里程计。任务程序读取融合后的本地位姿和机载点云，不能从 ROS 话题有消息推断飞控定位正确。
- 运动学测试替身提供本地坐标，PX4 测试复用底座的 Gazebo Classic Iris 及模拟 GPS。两个模式都未模拟 Livox 扫描线、FAST-LIO 漂移和室内定位丢失后的全部行为。传感器观测由场景进程单独发布，飞行程序仅接收公开场地基准和传感器配置，不读取 Gazebo 模型状态、随机道具坐标或复核文件。
- SITL 内置两条独立对地测距链路。场景节点将 `/v9/floor_scan` 的 15 束下视激光按姿态投影，取有效读数中的次远距离过滤窄门槛，任务接收 `/floor_range`。仿真飞控从 Gazebo 的 lidar 插件接收测距以放慢末段下降。为保持机体惯量分布，传感器模型的质量中心与机体基准重合，只移动测量光心和外观。PX4 光心在前左上机体系为 (0.28, 0, 0.22) m，PX4 前右下坐标系对应 (0.28, 0, −0.22) m。
- `start_sim.sh --sitl` 在仿真进程内设置 Iris 的悬停推力 0.706、自动降落速度 0.60 m/s 和近地速度 0.30 m/s。这些值用于本机通用模型。实机脚本不写入飞控参数。

## 发令、飞行和中止

1. 实机用校准后的配置启动任务节点。控制器进入 `HOVER`，`ready` 为真，传感器和发布链路有效时，`/race/phase` 发布 `READY`。三分钟准备上限从节点预检开始计。按现场发令时刻触发，等待底座期间也受 30 s 起飞时限约束。
2. `start_channel` 为 1 至 18 时监听对应 RC 开关从低于 1300 到高于 1700 的新鲜切换，开机已在高位不会触发。为 0 时启用机载 `/race/start`，类型为 std_srvs/Trigger，仅接受一次无参数发令。仅供机载启动适配器对接，仿真由本地场景自动触发。没有任务答案或航点输入接口。
3. 任务节点以约 20–25 Hz 向 `/uav_ctrl/cmd_vel` 发布带时间戳的 geometry_msgs/TwistStamped，单位 m/s 与 rad/s。水平按向量限速，垂直与偏航独立限幅，水平阻尼可配置。底座还会执行自身限幅与失联保护。不要同时运行其他位置、速度或示例任务发布者。
4. 位姿超过 0.25 s、感知超过 0.60 s、点云超过 0.75 s、控制器或时钟过期、围栏越界、任务超时均会结束本轮。通过机载 `/race/abort` (std_srvs/Trigger) 可中止。若仍持有有效速度控制权，节点尝试发布一次零速度。已接管时不再发指令。任务中止不等同于降落、停桨或飞控急停。
5. 正常结束只请求一次 `/uav_ctrl/land`，接受请求后交给底座处理。需底座经历 AUTO.LAND 并在上锁后报告 LANDED，且最近多个位姿平稳、接近地面、落点满足约束。任务节点没有独立桨速传感器。若收到 LAND_FAILED、LINK_LOST、RELEASED 或 DISARMED 等异常终态，应检查实际飞控与现场情况。

## 机载记录复盘

任务进程退出后，在赛事工作空间根目录执行 `python3 scripts/inspect_flight.py 本场日志目录`。参数取自启动时打印的目录。工具在该目录写入或更新 `telemetry.html`，用浏览器打开后可从任务事件、时间轴或曲线上定位到同一个采样点。这一工具仅依赖 Python 标准库，不连接 ROS Master 或飞控。

- 只用机载端的 `flight.jsonl`、`events.jsonl` 和可选的 `result.json`。没有场景文件的实机数据或中途停止的仿真也可查看。尚未生成任何航迹采样时，直接查看预检或启动失败原因。
- 图上显示场地系估计轨迹、当前导航目标、估计高度、感知帧时间差及底座状态。位置和高度是机载估计值。显示的时间差包括传输、排队和推理时间，无法单独确定哪个环节最慢。
- 该页面不估分。仿真结束后的几何复核使用另一份 `replay.html`，由启动脚本自动生成。

## 记录和复核

| 文件 | 内容 |
| --- | --- |
| `config.json` | 本场加载的参数快照 |
| `flight.jsonl` | 场地位姿、目标、观测与障碍、阶段、底座状态 |
| `events.jsonl` | 发令、离地、阶段、任务事件、降落请求与终态。time 为发令后秒数，ros 为 ROS 时钟 |
| `result.json` | 本轮程序结束原因和飞控确认状态 |
| `scene.json`、`race.world`、`assets/` | 生成的实体场地、物体布局快照和本次贴图，参见[场地配置](scene.md) |
| `fixture.jsonl` | 仅本地仿真端记录的轨迹、场景条件和外围设备事件，任务程序不读取 |
| `review.json`、`replay.html` | 仿真退出后由 scripts/review.py 复核。估分无法替代首次触靶、碰撞和压线的正式判罚 |

任务时钟为 `rospy.Time`，仿真时使用 `/clock`。控制节点和指令新鲜度还带有独立的运行时检查。比赛限时的起点按项目区分，降落请求或接近地面不会提前停止计时。
