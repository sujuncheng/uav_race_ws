# uav_race_ws 救援竞速

按《低空安全巡防挑战赛》V9 阅读稿的图 5、图 6、表 1、表 3、表 4 和表 6 实现。机载前视相机和距离观测识别红圆环、蓝方门及上半封闭的绿半环。程序估计门心高度和法线，按南段向东、中段向西、北段向东排序，侧绕两根桁架。整机越过出口后记录穿门，漏穿时回到入口补穿，六门完成后在 F 垫降落并确认停桨。

[飞行回放](docs/replay.html) · [验证记录](docs/validation.md) · [航线与补穿](docs/mission.md) · [门环感知](docs/perception.md) · [场景生成](docs/scene.md)

## 在本机运行

Windows 入口 `F:\Projects\uav_race_ws` 是指向 Ubuntu-20.04 的目录符号链接，实际工作空间在 `/home/phoenixtech/uav_race_ws`。两处编辑的是同一份文件。请用 WSL 的 Linux 路径构建，避免经 `/mnt/f/Projects` 回访链接。

```powershell
wsl.exe -d Ubuntu-20.04 --cd /home/phoenixtech/uav_race_ws
```

## Gazebo 场地

WSL 中首次运行先执行 `bash build.sh`。本机已构建好，可直接选一条命令运行。图形模式需要 WSLg 或本地 X11 显示。

```bash
bash start_sim.sh --world-only           # 只看场地，关窗结束
bash start_sim.sh --gui --layout B    # 带窗口自动跑一场
bash start_sim.sh --gui --keep-open      # 降落后保留窗口，关窗再生成回放
bash start_sim.sh --generate-only        # 只生成本次 world 和贴图
```

每次启动都从 [base.world](src/race_mission/worlds/base.world) 生成独立场地。起降点和默认布局在 [simulation.yaml](src/race_mission/config/simulation.yaml) 中设置。选择 [布局 A](src/race_mission/config/layouts/A.yaml)、[布局 B](src/race_mission/config/layouts/B.yaml) 或 [布局 C](src/race_mission/config/layouts/C.yaml) 修改门和立柱。保持 `seed: 0`，保存后重启即可，无需重新编译。可查看[改坐标示例](docs/scene.md)和 [Gazebo 运行截图](docs/gazebo.png)。

## 任务与回放

默认使用图 5 的布局 A。布局 B、C 中绿半环分别出现在 G3、G4。不同布局可用以下命令复现。布局参数只交给场景生成器，任务节点从传感器确认门的位置和类型。默认种子 0 保持图示示例。传入非零 `--seed` 可重复打乱门型并调整门位、偏角、高度及桁架位置。

```bash
bash start_sim.sh --layout B
bash start_sim.sh --sitl --layout C
bash start_sim.sh --layout A --seed 101
```

每场在 `logs/sim_*` 新建独立目录。完整任务结束时终端显示复核结果和 `replay.html` 路径。在 Windows 中用浏览器打开即可拖动时间轴、调整播放倍速或点击事件。回放不依赖网络。中途停止及机载记录可用[日志复盘工具](docs/interfaces.md#机载记录复盘)查看轨迹、高度和感知延迟。
本次归档包含三组图纸示例及三组扰动布局，可在回放页切换。页面底部展示每道门采样余量最小时的机体投影，点击即可跳转到对应时刻。


| 模式 | 运行内容 | 用途 |
| --- | --- | --- |
| `bash start_sim.sh` | 独立 ROS Master、真实 `uav_ctrl` 节点、运动学飞控替身、合成相机与点云 | 快速检查决策、消息和时序 |
| `bash start_sim.sh --gui` | PX4 SITL、Gazebo Classic 实体赛场、MAVROS、底座控制器 | 可视化自动飞行，结束后复核 |
| `bash start_sim.sh --headless` 或 `--sitl` | 同一套 PX4 和 Gazebo，无窗口 | 后台跑完整仿真 |
| `bash start_sim.sh --world-only` | Gazebo 场地，不启动飞控和任务 | 调整道具位置，可加 `--headless` |
| `bash check_config.sh config/local/vehicle.yaml` | 离线解析实机参数，检查相机安装、传感器、机体包络和控制限制 | 无需 ROS Master，无法验证实际设备和标定是否正确 |
| `bash tests/run_offline.sh` | 算法单测与独立仿真，全程不启动 ROS Master | 开发回归 |
| `bash tests/run_ros.sh` | 所有示例及故障注入 | 检查传感器断流、接管、中止及结果记录 |
| `bash tests/run_ros.sh --sitl` | 对所有示例做 PX4 闭环测试 | 单场通常需要一至两分钟，受仿真负载影响 |

仿真脚本在 Linux 用户、挂载、进程和网络命名空间内运行，只开启回环网络。每次使用新 Master、临时 `/tmp` 和单独的日志目录。只有带 PX4 的仿真会在隔离环境内自动切换和解锁。请使用脚本启动，避免直接将仿真 launch 加载到其他 ROS 图。

## 依赖和工程结构

本仓为独立的 ROS 1 Noetic Catkin 工作空间，依赖同级 `~/uav_base_ws`，可通过 `UAV_BASE_WS` 指定其他路径。底座在本机已构建。迁移时先构建底座的 `sim` 或 `full` 模式。赛事包不复制 FAST-LIO、雷达驱动、MAVROS 或控制器。

- 本机使用 Ubuntu 20.04、Python 3.8、NumPy 1.24.4、OpenCV 4.13.0、PyYAML、ROS 的 `tf`、`rospy`、`mavros_msgs` 和标准消息。Catkin 测试使用 `python3-nose`。仿真隔离需要 `unshare`、`mount`、`ip`、`timeout` 和可用的无特权用户命名空间。
- 可选 SITL 需要 `PX4_ROOT` 指向已编译 Gazebo Classic 插件的 PX4 工程，默认 `~/PX4-Autopilot`。使用底座的 `uav_sim` 包与 Gazebo ROS 插件。每次运行只在日志目录生成 Iris 副本。`scripts/add_range.py` 用 `libgazebo_ros_laser.so` 提供 `/v9/floor_scan`，场景节点换算为 `/floor_range`，另从同一 PX4 工程的 `models/lidar/model.sdf` 加载飞控测距，需已编译 `libgazebo_lidar_plugin.so`。
- [任务包](src/race_mission)内的 `sensors.py` 负责对时与系间变换，`perception.py` 处理图像观测，`planning.py` 和 `mission.py` 执行导航，`runner.py` 对接 ROS。场景、仿真、估分和回放工具与飞行决策隔离。
- [坐标与接口](docs/interfaces.md)列出传感器依赖、运行时保护和记录格式。[测试场景](docs/scene.md)说明哪些参数来自图纸，哪些是开发用假设。

## 实机准备

**当前交付已通过本地仿真。没有连接实机，配置模板默认禁止实机启动。** 赛方正式接口、资源限制和场地标定仍需核实。SITL 使用通用 Iris 动力学和 PX4 仿真定位，默认模型含模拟 GPS。此模式覆盖任务闭环，尚未验证无卫星条件下的机载定位。Gazebo 中的立柱和门框具有碰撞体。相机帧和点云由同一份场地参数合成。Iris 副本保留动力学，外观和碰撞尺寸按示例机体包络缩放。复核按配置的机体包络与采样轨迹做几何检查，无法验证实际电机、保护架、定位精度或接管效果。

在本机首次配置时用以下命令复制模板，已有的本地配置会保留。

```bash
mkdir -p config/local
cp -n src/race_mission/config/vehicle.example.yaml config/local/vehicle.yaml
bash check_config.sh config/local/vehicle.yaml
```

原始模板会返回状态 2，提示尚未完成标定。每次调整后都可重新运行检查。脚本使用与任务节点相同的配置解析器，不连接 ROS Master，不创建发布器。

1. 对照 [vehicle.example.yaml](src/race_mission/config/vehicle.example.yaml) 修改被 Git 忽略的 `config/local/vehicle.yaml`。按机体实测值设置定位起点、航向、相机外参、飞行包络、速度上限及启动通道。核对起飞方向、实测净空、对地高度、底座围栏与接管机制。
2. 接入前视相机及配准深度、点云。用真实机体含保护架的外廓校验绿半环下半圆净空，用起落架半径校验 F 垫。示例参数未按 LARK 150 实测，SITL 的 Iris 也不代表该机的实际尺寸。
3. 按底座说明完成独立的无桨检查。单独启动底座的 `start_physical.sh`、传感器与外设，仅保留一套 MAVROS 和控制器。机载定位按底座的 `docs/localization.md` 检查 Livox、FAST-LIO、里程计桥接和飞控融合。需确认无卫星信号时的定位质量。核实全部参数后，在本机副本中设 `calibrated: true`，再运行 `bash check_config.sh config/local/vehicle.yaml`。
4. 在赛事工作空间执行 `bash start_physical.sh config/local/vehicle.yaml`。脚本先复查配置文件，再确认底座使用实机模式。该入口只连接现有实机底座，不申请解锁或切模式。发令触发方式及中止语义见[运行接口](docs/interfaces.md)。准备状态下不要预先触发。比赛中不得通过外部设备注入航点或任务答案。

退出任务进程不等于停桨。遇到 `STOPPED` 或接管、定位、链路异常时，按现场安全流程处置并核实飞控状态。确认上锁、无需继续处置后再按底座说明结束平台。下一场需新建控制器和任务会话。
