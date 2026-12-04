# Go2 EDU · L1 4D LiDAR 点云优化与 SLAM 桥接

面向 **Unitree Go2 EDU** 的 ROS 2 实机点云处理脚本，使用 **Unitree L1 4D LiDAR（Unilidar L1）** 的原始点云，结合机器人 IMU 和 Sport 里程计，生成供 `slam_toolbox` 使用的二维扫描，并输出调平后的三维点云。

本仓库整理自 v5 实机 SLAM 桥接代码。特点是 **反射强度滤波、逐点运动畸变校正、IMU 三维调平、自适应滑窗聚点，以及 540 → 1080 射线扫描输出**。

## 雷达型号与适用输入

| 项目 | 说明 |
| --- | --- |
| 机器人 | Unitree Go2 EDU，默认 `robot_model:=go2_edu` |
| 激光雷达 | **Unitree L1 4D LiDAR / Unilidar L1** |
| 原始点云 | `/utlidar/cloud`，消息类型 `sensor_msgs/msg/PointCloud2` |
| 几何字段 | `x`、`y`、`z` |
| 可选字段 | `intensity` 用于反射强度滤波，`time` 用于扫描内运动补偿 |
| 姿态与运动输入 | `/lowstate` 与 `/lf/sportmodestate`，来自 Unitree ROS 2 消息接口 |

L1 的“4D”指三维位置与反射信息；逐点 `time` 是本脚本用于去畸变的额外输入字段。当前读取 XYZ 的实现要求它们位于每个点的前 12 字节，按三个 `float32` 排列，并使用与代码相符的字节序和紧凑点云布局。接入其他驱动时，应先核对 `fields`、`point_step`、`row_step` 与 `is_bigendian`。

雷达型号名称可参阅 [Unitree L1 官方产品页](https://www.unitree.com/LiDAR/)。本仓库处理已由驱动发布的 ROS 2 点云，不包含雷达硬件驱动。

## 点云优化流程

```text
L1 原始点云 + LowState IMU + Sport 里程计
    ↓
无效点 / 距离 / 反射强度过滤
    ↓
安装外参旋转 → 逐点平面运动补偿 → IMU roll/pitch 调平
    ↓
2 cm 高度直方图地板追踪 → 机身包络剔除
    ├─ 5 cm 体素降采样 → /utlidar/cloud_synced
    └─ 高度切片 → 15/5 帧自适应滑窗 → 每扇区约 25% 分位
                  → 1D 毛刺处理 → 短缝补齐 → 1080 射线 /scan
                                                       ↓
                                                slam_toolbox
```

| 优化项 | 当前实现 |
| --- | --- |
| 反射强度滤波 | 在检测到有效强度数据时，按 `min_intensity` 剔除低强度点 |
| 扫描内去畸变 | 使用每点 `time`、偏航角速度和平面速度进行近似运动补偿 |
| 雷达安装外参 | `lidar_mount_rpy` 同时用于点云旋转与原始雷达静态 TF |
| IMU 三维调平 | 利用 `/lowstate` 的 roll/pitch 修正点云倾斜 |
| 动态地板追踪 | 以 0.02 m 高度分箱定位地板，使用指数平滑更新地板高度 |
| 机身自遮挡剔除 | 按机身 XY 包络排除机器人自身点云，再进行墙体高度切片 |
| 自适应滑窗 | 默认累积 15 帧；偏航角速度超过 0.28 rad/s 时使用最近 5 帧 |
| 扫描去噪与补缝 | 扇区低分位距离、孤立毛刺处理，以及受间隔和距离差限制的短缝插值 |
| 扫描超采样 | 默认 540 个扇区、2 倍插值，输出 1080 射线，角间隔约 0.33° |
| 三维点云输出 | 默认 0.05 m 体素保留代表点，输出 XYZ 点云供 RViz2 核验 |
| 里程计桥接 | Sport 位置锚点间速度预测，结合 IMU 航向，发布 `/odom` 与 TF |

`1080` 是输出射线数，`0.02 m` 是地图栅格分辨率配置，均不代表实测定位或建图精度保证。扫描内补偿采用平面运动近似，不是完整六自由度 IMU 预积分；效果取决于逐点时间字段、姿态、里程计和安装标定。

## 文件结构

```text
scripts/
├── go2_real_slam_bridge.py       # v5 点云优化、IMU、里程计与 TF 桥接
├── launch_go2_real_slam.sh       # 原项目完整 SLAM 启动入口
├── go2_real_slam_params.yaml     # 雷达安装旋转与 slam_toolbox 参数
└── go2_real_slam.rviz            # 地图、扫描、机器人与三维点云显示配置
```

文件名仅将原来的 `go2w` 改为 `go2`。主脚本、YAML 参数和 RViz 配置内容保持原样；启动脚本只同步修改参数文件和 RViz 文件的引用名称。运行时节点名 `go2w_real_slam_bridge`、类名、ROS 包名 `go2w_driver` 及 `--go2w` 兼容选项仍沿用原项目定义。

## 环境与依赖

- Ubuntu 22.04 / ROS 2 Humble；WSL 2 需要能够接收机器人 DDS 数据。
- Python 3、NumPy、`rclpy`、`sensor_msgs`、`nav_msgs`、`geometry_msgs`、`tf2_ros`。
- 已编译并加载的 Unitree ROS 2 工作区，提供 `unitree_go/msg/LowState` 和 `SportModeState`。参阅 [Unitree 官方 ROS 2 仓库](https://github.com/unitreerobotics/unitree_ros2)。
- 建图需要 `slam_toolbox`；可视化需要 RViz2；机器人模型显示需要对应 URDF、网格与 `robot_state_publisher`。
- 雷达驱动与机器人状态数据应已经可用；DDS 网络接口、ROS domain 和通信中间件应按实际连接配置。

原项目注释中的 480 Hz IMU、10 Hz Sport 状态是集成时使用的数据频率背景，脚本本身不会配置这些发布频率，应以实机话题测量为准。

## 使用方法

### 1. 单独运行点云桥接脚本

先加载 ROS 2 和实际安装的 Unitree 消息工作区。以下第二条 `source` 中的路径需要替换为自己的工作区：

```bash
source /opt/ros/humble/setup.bash
source /path/to/unitree_ros2/cyclonedds_ws/install/setup.bash

git clone https://github.com/ZENGSZ27/go2edu-l1-lidar-deskew-slam.git
cd go2edu-l1-lidar-deskew-slam

python3 scripts/go2_real_slam_bridge.py --ros-args \
  --params-file scripts/go2_real_slam_params.yaml \
  -p robot_model:=go2_edu
```

脚本沿用的 ROS 节点名为 `go2w_real_slam_bridge`，因此 YAML 顶层同名键保留不变。修改文件名不需要修改该节点名。

### 2. 启动 SLAM 与可视化

在已加载相同 ROS 环境的另一个终端，进入本仓库目录：

```bash
ros2 launch slam_toolbox online_async_launch.py \
  use_sim_time:=false \
  slam_params_file:="$(pwd)/scripts/go2_real_slam_params.yaml"
```

再开一个终端运行：

```bash
rviz2 -d scripts/go2_real_slam.rviz
```

RViz 配置默认固定坐标系为 `map`。只运行桥接节点、尚未建图时，可改为 `base_footprint` 查看点云。三维点云显示项 `Real_3D_Lidar_PointCloud` 默认关闭，需要手动勾选。

### 3. 在原项目中使用完整启动脚本

`launch_go2_real_slam.sh` 保留原项目的启动方式，依赖相邻的 `go2w_ws/scripts/competition_env.sh`、已安装的 `go2w_driver/real_slam_bridge` 入口与 `go2_edu_description` 模型包。

将这里的 `scripts/` 文件放入原项目的 `scripts/` 目录后，从原项目根目录运行：

```bash
bash scripts/launch_go2_real_slam.sh
```

完整启动脚本执行的是已安装的 ROS 包入口。若要直接运行本仓库这份 Python 源码，请使用前面的“单独运行点云桥接脚本”命令。本仓库只发布桥接脚本和配套配置，不包含原项目的完整 ROS 工作区与机器人模型资产。

## 关键参数

除 `lidar_mount_rpy` 外，下表为 Python 脚本的默认值；可通过 `--ros-args -p 参数名:=值` 覆盖。

| 参数 | 默认值 / 配置值 | 含义 |
| --- | --- | --- |
| `robot_model` | `go2_edu` | Go2 EDU 使用腿部关节和 Sport 里程计；轮速兜底仅用于兼容的 Go2-W 模式 |
| `min_intensity` | `1.0` | 强度过滤阈值，需输入包含有效强度信息 |
| `enable_deskew` | `true` | 启用扫描内去畸变，需有效的每点 `time` |
| `imu_leveling` | `true` | 启用 roll/pitch 调平 |
| `window_frames` / `turn_window_frames` | `15` / `5` | 稳态与转向时的滑窗帧数 |
| `raw_beams` / `upsample_factor` | `540` / `2` | 原始扇区数与超采样倍数 |
| `range_min` / `range_max` | `0.35` / `8.0` m | 输出二维扫描距离范围 |
| `wall_z_min` / `wall_z_max` | `0.20` / `1.30` m | 相对追踪地板的高度切片范围 |
| `body_box_x` / `body_box_y` | `0.44` / `0.30` m | 机身包络半尺寸 |
| `cloud_voxel_size` | `0.05` m | 三维点云体素尺寸 |
| `max_gap_bins` / `gap_fill_thresh` | `2` / `0.25` m | 最多修补的连续空扇区数与两端距离差阈值 |
| `lidar_mount_rpy` | 见 YAML，单位 rad | 当前实机安装旋转，需要重新标定 |
| `slam_toolbox.resolution` | `0.02` m | YAML 中的地图栅格分辨率 |

YAML 中的 `lidar_mount_rpy` 来自既有实机标定。换机、拆装雷达或改变安装方向后，应重新用地面和正对墙面校准，再检查点云方向、地板高度及地图重合情况。

## ROS 2 输入与输出

| 方向 | 话题 | 类型 | 用途 |
| --- | --- | --- | --- |
| 输入 | `/utlidar/cloud` | `sensor_msgs/msg/PointCloud2` | L1 原始点云 |
| 输入 | `/lowstate` | `unitree_go/msg/LowState` | IMU 与关节状态 |
| 输入 | `/lf/sportmodestate` | `unitree_go/msg/SportModeState` | 位置、速度与运动状态 |
| 输出 | `/scan` | `sensor_msgs/msg/LaserScan` | 二维建图扫描，坐标系 `base_footprint` |
| 输出 | `/utlidar/cloud_synced` | `sensor_msgs/msg/PointCloud2` | 调平、机身过滤及降采样后的 XYZ 点云 |
| 输出 | `/odom` | `nav_msgs/msg/Odometry` | 供建图或导航使用的里程计 |
| 输出 | `/joint_states` | `sensor_msgs/msg/JointState` | 机器人模型关节状态 |
| 输出 | `/tf`、`/tf_static` | TF 消息 | 里程计、机身与雷达坐标变换 |

可先检查话题是否存在以及输出频率：

```bash
ros2 topic list
ros2 topic hz /scan
ros2 topic hz /odom
```

启动日志会报告 `deskew`、`intensity_flt`、有效射线数量和地板高度。参数开关为 `true` 不等于相应处理已经生效，应结合字段信息与日志核对。原始点云订阅与三维点云发布使用 Best Effort QoS，外部查看工具需使用兼容 QoS。
