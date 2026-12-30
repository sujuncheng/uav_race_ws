# 竞速场地与仿真

![Gazebo 中的竞速场地](gazebo.png)

## 修改位置

坐标原点在 **5 × 5 m 净场西南角**，向东为 +X，向北为 +Y，向上为 +Z，单位是米。外侧 5.4 × 5.4 m 地垫的边缘与原点相差 0.20 m。各道具 XY 均指中心。默认值根据 V9 示意图和标注设置，未标注的位置和外观是训练示例。

从工作空间根目录运行。可直接修改 [layouts/A.yaml](../src/race_mission/config/layouts/A.yaml)，也可以复制一份做试验，避免覆盖默认布局。

```bash
cd ~/uav_race_ws
mkdir -p config/local
cp -n src/race_mission/config/layouts/A.yaml config/local/training.yaml
# 保存对 training.yaml 的改动后，选一条启动
bash start_sim.sh --world-only --objects config/local/training.yaml --seed 0
bash start_sim.sh --gui --objects config/local/training.yaml --seed 0
```

`--objects` 指定完整道具文件。`--config` 可换整份 [simulation.yaml](../src/race_mission/config/simulation.yaml)。命令行相对路径从工作空间根目录解析，YAML 内的相对路径从该 YAML 所在目录解析。复制主配置到其他目录时请同步调整其中的路径。`--seed 0` 严格使用指定坐标，正整数种子用于可复现的随机布场。修改后重启生效，不需要编译。程序会检查字段、尺寸范围和部分重叠条件，任意改动后仍需确认飞行通道可用。

### 竞速道具

用 `--layout A`、`--layout B` 或 `--layout C` 选 [A](../src/race_mission/config/layouts/A.yaml)、[B](../src/race_mission/config/layouts/B.yaml)、[C](../src/race_mission/config/layouts/C.yaml)。在相应文件中编辑 `gates.G1` 至 `G6`、`pillars.T1` 和 `T2`。例如在 A 布局修改下面两行，保留其余字段。

```yaml
gates:
  G1: {kind: red, center: [1.64, 1.06, 1.45], yaw_deg: 10}
  # G2 至 G6 保持原值
pillars:
  T1: [4.05, 1.75]
  # T2 保持原值
```

`center` 表示门框中心 [X, Y, Z]。Z 为 1.20～1.70 m。`yaw_deg` 是相对当前航段的偏角，逆时针为正，取值 −30～30°。G1、G2、G5、G6 默认向东，G3、G4 向西。三段按南、中、北顺序排列。保持 3 个红圆环 `red`、2 个蓝方门 `blue` 和 1 个上半封闭的绿环 `green`。起飞坪 `start` 和终点 `finish` 在 [simulation.yaml](../src/race_mission/config/simulation.yaml) 中。

每根立柱为一个 0.20 × 0.20 × 1.80 m 的实心长方体。蓝门用四根长方体拼出方框，支撑杆和底脚也用方块。红、绿门使用启动时生成的环形碰撞面，保留真实开口和绿环的上半封板。外框尺寸 0.90 m，净开口 0.70 m，框厚 0.06 m。

## 生成与查看

[启动脚本](../start_sim.sh) 调用 [场景生成器](../scripts/scene.py)，读取 [基础 world](../src/race_mission/worlds/base.world) 中的地面、光照、相机和物理设置，再添加地垫与各道具。`--generate-only` 只写文件。`--world-only` 仅启动场地预览，关闭窗口或按 Ctrl+C 退出。`--gui` 跑完整 PX4 仿真，`--keep-open` 可让窗口在降落后保留。`--headless` 使用相同的 PX4 和 Gazebo 场地，不开窗口。不加参数运行快速 ROS 运动学测试。

生成目录是终端输出的 `logs/sim_*`。`race.world` 与 `assets/` 配套使用，生成的资源路径指向原目录。`scene.json` 固定该场布局供仿真与复核使用。`public.yaml` 仅包含公开的场地基准和标定参数。飞行程序不从布局读取待识别的道具位置。修改参数请编辑 YAML，下次启动会重新生成文件。在 Gazebo 窗口中临时拖动模型不会同步到合成传感器或回放。

Gazebo 负责场地显示、实体碰撞、PX4 飞行动力学和下视测距。相机与配准点云由同一场地快照另行合成。Iris 的外观和碰撞范围缩放到任务示例包络，电机力臂与惯量沿用仿真模型。原始 PX4 和底座文件不变。复核使用几何轨迹估算，无法作为实际接触判定或正式比赛成绩。

**窗口提示**　启动脚本仅开放本地回环网络。Gazebo Classic 的在线模型库可能提示 `Could not resolve host: fuel...`，本地场地无需下载模型。手动关窗后若 ROS 显示 `REQUIRED process [gazebo_gui-…] has died` 且紧跟 `process has finished cleanly`，表示查看器正常退出并触发该场仿真关闭。若窗口初始化时崩溃，启动脚本会自动重试一次。

## 竞速 RGB-D 闭环仿真

`race_mission.scene.Scene("A")` 复用 V9 图 5 的示例布置，另可选 `"B"` 和 `"C"`。门的高度和细支架尺寸为测试参数。模拟器与任务层隔离，任务层只接收 [感知模块](perception.md) 从图像和点云测得的静态地图。

## 随机布场

`Scene("A", seed=101)` 与 `bash start_sim.sh --layout A --seed 101` 使用相同的场景。种子为 0 时保留图纸示例，正整数种子会重新排列红、蓝、绿门型，门位沿 X、Y 分别扰动至多 0.14 m、0.12 m。门心高度在 1.20 至 1.70 m 之间，水平夹角在 ±30° 内。桁架中心 X、Y 分别扰动至多 0.06 m。这些扰动范围用于本地复现，正式布场规则没有给出同样的位置变化上限。

`tests/run_ros.sh` 自动测试原始 A、B、C 及 A/101、B/202、C/303 六种布置。可用以下命令批量验证更多合成图像与深度。该测试按顺序检查真实几何净空，期间不启动 ROS。

```bash
cd ~/uav_race_ws
source devel/setup.bash
OPENBLAS_NUM_THREADS=1 PYTHONPATH="tests:$PYTHONPATH" python3 - <<'PY'
import cv2
from test_scene import SceneTest
cv2.setNumThreads(1)
for seed in range(1, 61):
    name = "ABC"[(seed - 1) % 3]
    SceneTest().check_course(name, seed)
    print(name, seed, "OK")
PY
```

## 传感器输出

- `render(t, pose)` 输出 BGR8 彩色图、3×3 内参和米制浮点光轴深度。未命中的像素深度为 0。前视图为 640×480，焦距 250 px，主点为 (320, 240)，水平视场约 104°，垂直视场约 88°。
- `pose` 是场地米制坐标及偏航弧度 `(x, y, z, yaw)`。仿真相机位于机体中心，无俯仰和横滚，光学轴向右、向下、向前。场景静止，`t` 由外层仿真时钟提供。
- 图像按射线与竖直平面的交点、地垫和起降垫生成。近中远三个截面近似 60 mm 框带厚度。像素保留最近的有效深度，因此近门、绿半环封板、门杆和桁架均可遮挡远门。
- `cloud()` 输出无标签的 N×3 场地系浮点点云。该夹具模拟已配准的实心立柱表面和门杆，包含两根桁架的完整表面采样，与当前相机视角无关。彩色门面由深度图测量。

## 本地复现

从工作空间根目录执行以下命令。

```bash
PYTHONPATH=src/race_mission/src python3 tests/test_scene.py -v
```

测试先核对框面深度与中心开口，然后从 S 垫执行三组原始场景及三组扰动场景的闭环。每个仿真步长为 0.2 s，依次生成传感器数据、更新视觉地图、运行任务决策、推进运动学模型。测试端另用图 5 夹具几何核对穿越方向与整机净空，确认按序通过六门并在 F 垫结束。仿真程序不将测试端门位或经过判断输入任务。

该测试适合复查感知和任务接口的一致性。模拟图像不含真实光照、镜头畸变和运动模糊，点云不模拟雷达扫描线、遮挡损失和定位漂移，运动学推进不模拟推力、阻力、飞控时延和触碰。测试用时和通过结果不能替代赛方仿真或实飞验收。
