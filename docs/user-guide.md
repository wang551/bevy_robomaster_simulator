# Daedalus 仿真器使用说明（视觉考核配套文档）

> **适用对象**：参加 RoboMaster 视觉组仿真考核的队员。
> **适用形态**：预编译发行包（Ubuntu 22.04 + Humble / 24.04 + Jazzy，x86_64）或源码编译，两者行为一致。
> 考核任务书中提到的「配套仿真器文档」即本文。安装、接口、坐标系、操作按键、命中判定均以本文为准。

---

## 1. 概述与使用规范

### 1.1 工作方式

仿真器渲染战场画面并模拟车辆物理，你的程序通过 ROS2 话题与它交互：

```
┌────────────────┐   图像 / 相机内参 / 自车 TF 与里程计    ┌──────────────────┐
│    仿真器      │ ────────────────────────────────────▶ │  你的视觉自瞄程序  │
│  (Daedalus)    │                                        │ （自行实现）      │
│                │ ◀──────────────────────────────────── │                  │
└────────────────┘        云台控制指令 GimbalCmd          └──────────────────┘
```

你用键盘操控仿真器里的机器人摆好测试工况，然后运行自己的程序：程序订阅图像与自车信息，
解算目标位置，再发布云台控制指令驱动云台瞄准与开火。命中结果由仿真器统计并显示在窗口左下角 HUD 上。

### 1.2 使用规范（与考核任务书同源，务必遵守）

1. **信息白名单**：只允许通过本文第 4 节列出的 ROS2 话题获取信息。使用任何未列出的话题、
   或从仿真器源码 / 模型资产中提取目标位置信息的做法均视为作弊。
2. **不得硬编码**：相机内参必须从 `/camera_info` 读取，相机外参必须从 `/tf` 读取；
   目标位置只能来自图像算法。
3. **不得改仿真器**：不修改仿真器源码、模型资产；`config.toml` 只允许按第 8 节列出的键修改。
4. **云台控制只走 `/rm_gimbal/cmd`**，语义见第 6 节。

### 1.3 队伍与颜色约定

- **己方固定为红方**（一辆 3 号步兵，即你操作的车）；**敌方 / 靶车固定为蓝方**（一辆 3 号步兵 + 一辆 1 号英雄）。
- 视觉算法的敌方颜色参数应设为 **蓝色**；红方装甲（含你自己车的）一律要过滤掉。

---

## 2. 安装与启动

### 2.1 环境要求

| 组件 | 要求 |
|---|---|
| 系统 | Ubuntu 22.04（配 Humble）或 24.04（配 Jazzy），x86_64，**桌面会话**（X11 或 Wayland） |
| ROS 2 | `ros-<distro>-ros-base`（预编译包运行期必需；源码编译另需开发库，见 2.3） |
| GPU | 支持 Vulkan 的驱动：AMD/Intel 装 `mesa-vulkan-drivers`，NVIDIA 装专有驱动 |
| 音频（可选） | `libasound2`；无声卡只影响提示音，不影响运行 |

> ⚠️ **推荐双系统 / 原生 Ubuntu**。虚拟机缺 GPU/Vulkan 加速时会黑屏或帧率极低；
> WSL2 依赖宿主 GPU 驱动配置，可用但排障复杂。考核录屏对画面流畅度有要求，环境请提前到位。

辅助工具（可选但推荐）：RViz2 与 rqt_image_view 不在 ros-base 里，需另装：

```sh
sudo apt install ros-<distro>-rviz2 ros-<distro>-rqt-image-view
```

### 2.2 方式一：预编译包（推荐，免装 Rust）

```sh
# 1. 安装 ROS 2（已装可跳过；22.04 用 humble，24.04 用 jazzy）
sudo apt update
sudo apt install ros-humble-ros-base     # 或 ros-jazzy-ros-base

# 2. 解压组织方发放的包
tar xzf daedalus-*-ubuntu*-x86_64.tar.gz
cd daedalus-*-ubuntu*-x86_64

# 3. 启动
./run.sh
```

`run.sh` 会自动 source ROS 2 环境、挂载包内消息包，然后启动仿真器；可在任意目录执行。

包内目录结构：

| 路径 | 说明 |
|---|---|
| `daedalus` | 仿真器主程序（独立可执行文件） |
| `run.sh` | 启动脚本（source ROS 环境 + 挂载消息包） |
| `assets/` | 场景模型与音效（勿改名/挪动） |
| `config.toml` | 运行配置（见第 8 节） |
| `install/` | `rm_interfaces` 消息包（你的程序要用，勿删） |
| `docs/user-guide.md` | 本文档 |
| `README.md` / `LICENSE` | 包说明与开源协议 |

### 2.3 方式二：源码编译

需要 Rust ≥ 1.95（rustup 安装）、`build-essential`、`pkg-config`、`cmake`、`libclang-dev`、
`libudev-dev`、`libasound2-dev`、`python3-colcon-common-extensions`。完整步骤（含依赖安装命令）见
仓库 `docs/build.md` 第三节，核心命令：

```sh
source /opt/ros/<distro>/setup.bash
cd /path/to/bevy_robomaster_simulator
colcon build --packages-select rm_interfaces --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/setup.bash
cargo run --no-default-features --features ros2 --release
```

> 考核环境建议直接用预编译包，省去 Rust 工具链的维护成本。

### 2.4 让自己的终端认识 `rm_interfaces`

自写程序（以及 `ros2 topic pub` 等命令行工具）要发出 `rm_interfaces/msg/GimbalCmd` 消息，
必须先叠加仿真器的消息包。**每个新开的终端都要执行**：

```sh
source /opt/ros/<distro>/setup.bash
source <仿真器目录>/install/setup.bash    # 预编译包根目录 / 源码仓库的 install/
```

验证：`ros2 interface show rm_interfaces/msg/GimbalCmd` 能打印出消息字段即成功。

### 2.5 首次启动自检清单

启动仿真器后逐项确认（考核阶段 0 要求录屏呈现这些内容）：

1. 仿真器窗口出现，左下角 HUD 显示 `auto-aim=ON  total=0 accurate=0 pct=...`；
   启动终端出现 `ROS2 integration enabled` 与 `scene loaded` 字样。
2. 另开终端（完成 2.4 的两步 source）：

   ```sh
   ros2 topic list
   # 应看到 /camera_info /image_raw /tf /odom /imu /gimbal_pose ... /rm_gimbal/cmd 等

   ros2 topic hz /camera_info     # ≈ 60
   ros2 topic hz /odom            # ≈ 30
   ros2 topic echo /camera_info --once --field k    # 打印 3×3 内参矩阵
   ```

3. `ros2 run rqt_image_view rqt_image_view`，选择 `/image_raw` 应看到第一人称画面。
   **初始画面朝天属正常**：枪管默认上仰 25°（见 3.3）。
4. RViz2（若已装）：Fixed Frame 设为 `odom`，添加 TF 显示，能看到
   `base_link → gimbal_link → {muzzle, camera_link → camera_optical_frame}` 一串坐标系。

> ⚠️ 不要 `ros2 topic echo /image_raw`：一帧约 4.7 MB，会把终端刷爆（见 4.3）。

---

## 3. 操作与场景布设

### 3.1 窗口 HUD

窗口左下角常驻三行文本：

```
auto-aim=ON  total=12 accurate=9 pct=0.75
controller=keyboard mode=auto-aim gyro=OFF remote-gyro=OFF
F5 AutoAim Off | WASD Move | Q Gyro | ...（当前模式下的按键速查）
```

| 字段 | 含义 |
|---|---|
| `auto-aim` | 云台控制来源：`ON` = 接收外部 GimbalCmd（默认），`OFF` = 方向键手动 |
| `total` | 累计发弹数（17 mm 弹丸与飞镖合计） |
| `accurate` | 有效命中数（判定规则见 7.2） |
| `pct` | 命中率 = accurate / total（0～1，**不是百分数**） |
| `mode` | `auto-aim` / `manual`，与 auto-aim 状态对应 |
| `gyro` / `remote-gyro` | 己方 / 靶车小陀螺开关状态 |

> 统计没有清零快捷键：**每个工况录屏前重启一次仿真器**即可从零开始。

### 3.2 键位

**己方（红方步兵）**

| 功能 | 按键 |
|---|---|
| 移动 | `W` `A` `S` `D` |
| 加速（×2） | 左 `Shift` |
| 小陀螺开关 | `Q` |
| 手动云台（仅 `auto-aim=OFF` 时生效） | `↑` `↓` `←` `→` |
| 手动开火（按住连发） | `Space` |
| 发射飞镖 | `G`（仅 RMUC 地图有效，考核用不到） |
| 自瞄订阅开关 | `F5` |
| 切换视角 | `F3` |
| 截图 | `F2` |

**蓝方靶车**（先按 `Tab` 选中要控制的靶车）

| 功能 | 按键 |
|---|---|
| 移动 | `I` `J` `K` `L` |
| 加速（×2） | 右 `Shift` |
| 小陀螺开关 | `U` |
| 底盘横滚（摆姿态用，±20°） | `[` `]` |
| 底盘俯仰（摆姿态用，±20°） | `;` `'` |
| 云台偏航 | `C` `B` |
| 云台俯仰 | `F` `V` |
| 切换全部靶车贴纸图案 | 左 `Shift` + `C` |

**通用**

| 按键 | 功能 |
|---|---|
| `Tab` | 在蓝方靶车（步兵 ↔ 英雄）之间循环切换控制权 |
| `F3` | 视角循环：第一人称 → 第三人称 → 自由视角 |
| `F5` | 自瞄订阅开关（默认开启） |
| `F2` | 截图，保存为启动目录下的 `screenshot-<序号>.png` |

自由视角下：`W A S D` 平移、`N` 上升、`J` 下降、鼠标拖动旋转——**此时 `WASD` 控制的是相机，
不再控制己方车辆**，摆完工况记得 `F3` 切回来。

> 手柄完全等效支持：插上手柄后 HUD 第二行 `controller=` 变为 `xbox`，按键见 HUD 第三行提示。

**贴纸切换说明**：每按一次 `左Shift+C`，两台靶车的全部装甲板图案同时切换到下一种，
顺序为 哨兵 → 1 → 2 → 3 → 4 → 前哨 → 基地 → 5 循环。步兵是 3 号小装甲，8 种图案全可用；
英雄是 1 号大装甲，只准备了 1 / 3 / 4 / 5 / 基地 五种图案，切到其余图案时英雄装甲板
不显示贴纸（灯条仍亮），属仿真器当前行为，以画面实际显示为准。

### 3.3 初始场景

- 场地为 RMUL 简化场地（`[scene] map = "rmul"`），己方红方 3 号步兵位于场地原点附近。
- 两台蓝方靶车初始摆在自车**右后方**约 1.4 m（步兵）与 2.2 m（英雄）处；
  需要 `config.toml` 里 `[scene] spawn_opponents = true` 才会生成（见第 8 节）。
- 场内固定放着两块高对比标定板（约在世界坐标 (1, 2.5, 1) 与 (2, 0.5, 2)，单位米），
  可当作灯光/背景干扰源，算法应能排除它们。
- 第一人称初始画面朝天：枪管装配默认上仰 25°，属正常，不是 bug。

**靶车没有任何自主行为**：不受键盘控制时完全静止，不会躲避或反击，可以安心摆位。

### 3.4 摆放考核工况

推荐流程：

1. `F3` 切自由视角，全局观察场地；
2. `Tab` 选中要移动的靶车，用 `I J K L` 开到目标位置；
3. 靶车**车身朝向**通过行驶转弯调整；也可短按 `U` 小陀螺（约 7.4 rad/s）后立即再按 `U`
   停住来近似转过角度；`[ ]` `; '` 可让底盘小幅倾斜模拟斜面姿态；
4. 云台朝向与命中无关（判定看装甲板），可不调整；
5. 摆位完成后 `F3` 切回第一人称，按各工况要求运行你的程序。

典型工况（对应考核任务书）：

| 工况 | 摆法 |
|---|---|
| 正面 3 / 5 / 6.5 m | 靶车正对自车，装甲板正对你的镜头 |
| 斜视 4 m 约 25°、6～7 m 25°～35° | 靶车车身相对视线偏转对应角度 |
| 双靶干扰 | 步兵与英雄同框（间隔 1～2 m 即可） |
| 丢锁重捕 | `Tab` 选中被锁定靶车，开出视野再开回 |
| 移动靶（进阶 A） | 按住 `J` / `L` 横向往返，或 `U` 开小陀螺 |
| 行进间打靶（进阶 B） | 自车 `A` / `D` 横向移动；键盘无法精确控制在 1.5～2.5 m/s，只能点动逼近 |

> 摆位没有距离仪表。**用你自己程序的检测框 / 位姿解算距离读数来核对摆位**是最省事的做法
> （这也正是阶段 2 的训练内容）；粗摆时用自由视角目测即可。

---

## 4. ROS2 接口

### 4.1 话题总表

**仿真器发布**（发布端均为 Reliable / 队列 10；订阅端推荐 BestEffort + 小队列，见 4.3）：

| 话题 | 类型 | 频率 | 内容 |
|---|---|---|---|
| `/image_raw` | `sensor_msgs/Image`（rgb8） | ≤ 60 Hz（`[ros2] publish_hz`） | 1440×1080 彩色图像，约 4.7 MB/帧 |
| `/image_raw/compressed` | `sensor_msgs/CompressedImage`（JPEG） | 同上 | 与 `/image_raw` 二选一，由 `[ros2] publish_compressed` 决定 |
| `/camera_info` | `sensor_msgs/CameraInfo` | 与图像同拍 | 内参，frame `camera_optical_frame`，无畸变（见 4.2） |
| `/tf` | `tf2_msgs/TFMessage` | 每渲染帧 | 自车坐标系树（见 5.2） |
| `/odom` | `nav_msgs/Odometry` | 30 Hz | `odom → base_link` 里程计；twist 为 base_link 机体系速度（x 前 y 左，angular.z 偏航角速度） |
| `/imu` | `sensor_msgs/Imu` | ≤ 200 Hz | base_link 机体系角速度 / 加速度（加速度含 +g，符合加速度计约定） |
| `/gimbal_pose` | `geometry_msgs/PoseStamped` | 每渲染帧 | 云台在 `odom` 系的位姿（世界朝向 + 位置） |
| `/odom_pose` | `geometry_msgs/PoseStamped` | 每渲染帧 | `base_link` 在 `odom` 系的位姿（与 `/tf` 对应边一致） |
| `/camera_pose` | `geometry_msgs/PoseStamped` | 每渲染帧 | `camera_link` 相对 `gimbal_link`（相机外参） |
| `/muzzle_pose` | `geometry_msgs/PoseStamped` | 每渲染帧 | 恒零占位（枪口与枪口参考系重合），一般用不到 |

**仿真器订阅**：

| 话题 | 类型 | QoS | 内容 |
|---|---|---|---|
| `/rm_gimbal/cmd` | `rm_interfaces/GimbalCmd` | BestEffort（`sensor_data`） | 云台控制，见第 6 节 |

> 仿真器还可能发布少量与考核无关的内部话题；接口白名单以本表为准（见 1.2）。
> 所有位姿时间戳为系统墙钟，与图像同源，可直接做时间同步。

### 4.2 图像与相机内参

- 分辨率 1440×1080（4:3），像素格式 rgb8（注意 OpenCV 默认 BGR，`cv_bridge` 转换时写明 `"bgr8"`）。
- 无畸变（`distortion_model = plumb_bob`，`d = [0,0,0,0,0]`），`/camera_info` 直接可用，**不要自己假设内参**。
- 推导公式（供离线验算，`[camera] fov` 为垂直视场角，默认 45°）：

  ```
  fov_x = 2·atan(tan(fov_y/2) · width/height)
  fx = width  / (2·tan(fov_x/2))
  fy = height / (2·tan(fov_y/2))
  cx = width/2,  cy = height/2
  ```

  默认配置下 **fx = fy ≈ 1303.7 px，cx = 720，cy = 540，水平视场角 ≈ 57.8°**。
  改了分辨率或视场角后数值会变，始终以 `/camera_info` 实时值为准。

### 4.3 带宽与订阅注意（重要）

1440×1080 原始图一帧约 **4.7 MB**，60 Hz 时约 **280 MB/s**。订阅端消费不及时时，
DDS 会在仿真器进程内堆积未发送数据，**最终内存耗尽崩溃**（症状：运行一两分钟后
`memory allocation ... failed` 崩溃退出）。

- 同一台机器上订阅：默认配置（raw, 60 Hz）没问题。
- 跨机 / WiFi / 虚拟机网络：在 `config.toml` 设 `[ros2] publish_compressed = true`
  （改发 JPEG，约 20–40 MB/s），必要时配 `publish_hz = 30`，**改完重启仿真器**。
- 订阅端建议：BestEffort + 队列深度 ≤ 5；不要整帧 `echo` 图像话题；
  只认 raw 的工具（如 rqt_image_view）在压缩模式下需消费端转回：
  `ros2 run image_transport republish compressed in:=/image_raw raw out:=/image_raw`。

---

## 5. 坐标系与姿态

### 5.1 轴向约定

自车相关话题遵循 **REP-103**：X 向前、Y 向左、Z 向上，单位米 / 弧度，四元数 x y z w；
正 yaw 绕 +Z（俯视逆时针 / 向左转）。相机图像对应标准光学系 `camera_optical_frame`：
Z 前、X 右、Y 下（PnP 解算的常用约定）。

### 5.2 自车 TF 树（`/tf`）

```
odom                                    # 世界固定系（原点 = 场地原点）
└── base_link                           # 底盘
    └── gimbal_link                     # 云台（X 轴沿枪管方向）
        ├── muzzle → muzzle_link        # 枪口（弹丸出发点）
        └── camera_link                 # 相机外参（勿硬编码，运行时查）
            └── camera_optical_frame    # 光学系（PnP 用）
```

- 全部变换动态发布在 `/tf`（没有 /tf_static），每渲染帧整树更新，频率可达 100+ Hz。
- **相机外参动态查**：解算时用 tf2 查询 `odom → camera_optical_frame`（或 `camera_optical_frame → 相机系目标`），
  不要把相机-枪口的偏移写死在代码里。

### 5.3 云台角度读取与回读符号

云台当前朝向从 `/gimbal_pose`（或 `/tf` 的 `odom → gimbal_link`）读取，四元数按
**ZYX 欧拉角**分解：

- `euler_yaw`：与常规一致，正 = 向左（俯视逆时针），±180° 自然回绕；
- `euler_pitch`：**与物理仰角反号**，换算 `当前仰角 = −euler_pitch`。

仰角定义：0 = 水平，正 = 抬头；云台俯仰限位 ±45°。中性装配枪管上仰 25°，
所以开机时读数约为 `euler_pitch = −25°`。

> 这是仿真器的固定约定（回读的是云台 link 姿态而非枪管指向）。阶段 1 会要求你实测核验这个符号。

### 5.4 RViz2 自检

- Fixed Frame 设为 **`odom`**（仿真器不发布 map 系，设成 map 会报 No transform）；
- 添加 TF 显示，检查自车坐标系链随车辆运动正确变化；
- 命令行快速查看单条变换：`ros2 run tf2_ros tf2_echo odom gimbal_link`。

---

## 6. 云台控制协议（`/rm_gimbal/cmd`）

### 6.1 消息定义（`rm_interfaces/msg/GimbalCmd`）

```
std_msgs/Header header
float64 pitch              # 信息字段，仿真器只打日志，恒可 0
float64 yaw                # 信息字段，同上
float64 yaw_diff           # 偏航增量（度），正 = 向左
float64 pitch_diff         # 俯仰增量（度），正 = 抬头
float64 distance           # 目标距离（米）；-1.0 = 放弃目标 / 停止跟踪
bool   fire_advice         # true = 触发开火一次（仿真器限频 10 发/秒）
```

### 6.2 语义逐条

| 项 | 约定 |
|---|---|
| **增量基准** | 每条消息以**云台当前实际朝向**为基准累加（下位机习惯 `current += diff`）；同一仿真器帧内到达的多条消息会求和后一次应用 |
| **推荐闭环写法** | 反馈取 `/gimbal_pose` 或 `/tf`，发 `yaw_diff = wrap±180(目标yaw − 当前yaw)`、`pitch_diff = 目标仰角 − 当前仰角`（当前仰角 = −euler_pitch，见 5.3）；控制频率建议 ≥ 50 Hz |
| 丢包友好 | BestEffort + 增量语义天然兼容丢帧：丢一条，下一条基于新反馈自动纠正 |
| **无目标** | 必须显式发 `distance = -1.0` 释放跟踪（云台停在原地）；**不要发全零消息**——`yaw_diff=0/pitch_diff=0` 是「保持当前姿态」的合法指令 |
| 开火 | `fire_advice = true` 触发一次发射，限频 10 Hz（超频静默丢弃），并与 `Space` 手动开火共用 0.05 s 弹丸冷却；自瞄开启时 `Space` 仍可用 |
| 云台行为 | 双轴独立 PID 闭环跟踪（参数 `[vehicle.gimbal_pid]`，默认 kp=50、kd=0.1、速率饱和 100 rad/s）；pitch 钳在 ±45°，yaw 无机械限位（自动走最短方向） |
| F5 总开关 | 自瞄订阅**默认开启**；HUD 显示 `auto-aim=OFF` 时消息被静默忽略——「发了没反应」先看 HUD |
| 对拍日志 | 仿真器终端以 2 Hz 打印收到的指令：`[ROS2] GimbalCmd yaw=.. pitch=.. yaw_diff=.. pitch_diff=.. distance=.. fire=..`，原样回显字段值，用于核对符号与数值（`yaw`/`pitch` 只进日志不进控制） |

### 6.3 命令行冒烟测试

```sh
source /opt/ros/<distro>/setup.bash
source <仿真器目录>/install/setup.bash

# 云台向左转 30°（单发一条增量）
ros2 topic pub --once /rm_gimbal/cmd rm_interfaces/msg/GimbalCmd \
  "{yaw_diff: 30.0, pitch_diff: 0.0, distance: 3.0}" --qos-reliability best_effort
```

预期：仿真器窗口内云台平滑左转约 30° 后停住，启动终端出现一行 `[ROS2] GimbalCmd ...` 日志。
再发一条 `"{yaw_diff: 0.0, pitch_diff: 10.0, distance: 3.0}"` 应抬头 10°（贴近 ±45° 限位时会被钳住）。

> ⚠️ `ros2 topic pub` 不加 `--once` 默认 1 Hz 连发，增量语义下会持续累加；验证单次转动务必 `--once`。
> 若转动方向与你预期相反，先复核 5.3 / 6.2 的符号约定再写解算代码。

### 6.4 在自己的工程里引用 `GimbalCmd`

C++（`package.xml` 加 `<depend>rm_interfaces</depend>`，`CMakeLists.txt` 加
`find_package(rm_interfaces REQUIRED)` 并加入 `ament_target_dependencies`）：

```cpp
#include "rm_interfaces/msg/gimbal_cmd.hpp"
auto pub = create_publisher<rm_interfaces::msg::GimbalCmd>(
    "/rm_gimbal/cmd", rclcpp::SensorDataQoS());
```

Python（rclpy）：

```python
from rclpy.qos import qos_profile_sensor_data
from rm_interfaces.msg import GimbalCmd

pub = self.create_publisher(GimbalCmd, '/rm_gimbal/cmd', qos_profile_sensor_data)
```

构建自己的 colcon 工作区前，先按 2.4 叠加仿真器消息包，再 `colcon build`。

---

## 7. 弹道物理与命中判定

### 7.1 弹丸与车辆参数（默认配置）

| 参数 | 值 |
|---|---|
| 弹丸直径 / 质量 | 17 mm / 3.2 g |
| 初速 | 25 m/s，沿枪管方向，**叠加发射瞬间底盘线速度** |
| 重力 | 9.81 m/s²，方向竖直向下 |
| 空气阻力 | 关闭（纯抛物线弹道） |
| 弹丸寿命 / 发射冷却 | 5 s / 0.05 s |
| 底盘极速 | 6 m/s（左/右 `Shift` 加速 ×2） |
| 云台俯仰限位 / 小陀螺转速 | ±45° / 约 7.4 rad/s |

弹道补偿速算（平抛近似，距离 d 米）：

```
t    = d / 25              # 飞行时间（秒）
drop = 0.5 · 9.81 · t²     # 下坠量（米）
抬角修正 ≈ degrees(atan(drop / d))
```

例：5 m 目标 → t = 0.2 s，drop ≈ 0.196 m，约需**抬高** 2.2°。距离越远补偿越不可省。

### 7.2 命中判定规则

HUD 的 `accurate` 只在满足以下全部条件时 +1：

1. 击中**敌方**（蓝方）装甲板——己方装甲接触不计；
2. 弹着点落在装甲板**正面受击面矩形**内（打在底盘外壳、云台塔上会被实体吸弹，不计）；
3. 入射方向与装甲板外法线的夹角 ≤ **75°**（`[armor] hit_angle_max`）——贴着板面掠过不算；
4. 同一瞬间同时接触外壳与装甲板时，按装甲板判定。

### 7.3 统计口径

- `total` = 所有发射（17 mm 弹丸 + 飞镖）；`accurate` = 有效命中次数（同一弹丸只计一次）；
- `pct` = accurate / total，范围 0～1；考核命中率以 HUD 为准，录屏时确保 HUD 清晰可见；
- 统计无清零键，**每个工况前重启仿真器**归零。

### 7.4 装甲板参考尺寸（模型实测值）

供选择 PnP 解算方案时对齐几何，不必盲猜。注意：大小装甲是旧赛季（≤2026）的样式，
2027 赛季官方制作规范已取消大小之分，重装 / 步兵 / 哨兵统一安装同一种点阵式"小装甲模块"；
本仿真器沿用旧赛季模型，下表为模型实测值，不代表 2027 官方规格：

| 部件 | 小装甲（步兵） | 大装甲（英雄） |
|---|---|---|
| 贴纸图案面（宽 × 高） | 133.8 × 52.1 mm | 228.8 × 53.9 mm |
| 灯条单根（宽 × 高） | 12.0 × 59.6 mm | 12.0 × 59.6 mm |
| 两根灯条中心距 | 125.8 mm | 221.2 mm |
| 受击面矩形（判定用，宽 × 高） | 134.9 × 124.9 mm | 230.0 × 127.2 mm |

> 受击面比贴纸高很多（判定覆盖整个模块区域）；视觉定位请以灯条 / 贴纸的真实几何为基准。

---

## 8. 配置文件 `config.toml`

### 8.1 读取规则

- 优先读**启动时当前工作目录**下的 `config.toml`，找不到再用程序同目录（预编译包）自带的那份；
  想定制就在自己启动 `run.sh` 的目录放一份，包内文件不动。
- 文件改动会被监听热重载，但**只有 `[physics]` 两项即时生效**，其余改动需重启仿真器。

### 8.2 考核推荐配置

| 键 | 考核值 | 随包当前值 | 说明 |
|---|---|---|---|
| `[scene] spawn_opponents` | `true` | `false` | **必须改**：否则没有靶车 |
| `[scene] map` | `"rmul"` | `"rmul"` | 保持不变 |
| `[livox_ros] enabled` | `false` | `true` | 点云与视觉考核无关，关掉省算力 |
| `[ros2] publish_hz` | `60`（默认） | `60` | 跨机 / 虚拟机网络吃紧可降到 30 |
| `[ros2] publish_compressed` | `false`（同机） | `false` | 跨机 / WiFi 改 `true` 并重启（见 4.3） |

**其余所有键保持随包默认值**（分辨率、物理参数、渲染等）。若包内文件与上表「随包当前值」不符，以包内文件为准。

### 8.3 修改生效时机

| 改动 | 生效方式 |
|---|---|
| `[physics] fixed_hz / substep_count` | 热重载，保存即生效 |
| `[scene]`、`[ros2]`、`[capture]`、`[camera] fov`、`[livox_ros]`、`[window]`、`[render]` | 重启仿真器 |

---

## 9. 常见问题（FAQ）

| 症状 | 处理 |
|---|---|
| 启动黑屏 / wgpu 报无可用 Adapter | 没装 Vulkan 用户态：AMD/Intel `sudo apt install mesa-vulkan-drivers`，NVIDIA 用专有驱动；虚拟机开启 3D 加速，仍不行建议双系统 |
| 画面能出但帧率个位数 | 同上（软件渲染）；考核录屏要求流畅，务必用带 GPU 的环境 |
| `error while loading shared libraries: librcl.so` | 终端没 source ROS 环境；用 `./run.sh` 启动，或先 `source /opt/ros/<distro>/setup.bash` |
| `ros2` 命令报找不到 `rm_interfaces` 包 / 类型 | 没 source 仿真器消息包：`source <仿真器目录>/install/setup.bash`（见 2.4） |
| `ros2 topic list` 为空或时有时无 | 两端 `ROS_DOMAIN_ID` 不一致、或 discovery 未完成：确认同一网络同一域；`ros2 daemon stop` 后重试 |
| 发了 `/rm_gimbal/cmd` 云台不动 | ① HUD 是 `auto-aim=OFF`（按 `F5` 打开）；② 忘了 `--once` 导致连发累加；③ 仿真器终端无 `GimbalCmd` 日志 = 消息没到达，查话题名 / 类型 / source |
| 云台方向与预期相反 | 先跑 6.3 冒烟命令核对：`yaw_diff` 正 = 向左，`pitch_diff` 正 = 抬头；回读仰角 = −euler_pitch（5.3） |
| 运行约 1 分钟后仿真器内存暴涨崩溃 | 有慢速订阅者在拉原始图：`publish_compressed = true` 并重启，或提升消费端速度（见 4.3） |
| RViz2 报 No transform from ... [map] | Fixed Frame 改成 `odom` |
| 靶车不见了 / `Tab` 无效 | `config.toml` 设 `[scene] spawn_opponents = true` 后重启 |
| 切贴纸后英雄装甲没图案 | 英雄只有 1 / 3 / 4 / 5 / 基地 五种图案（见 3.2），以画面为准 |
| 方向键转不动云台 | 自瞄订阅开启期间方向键被禁用（默认开启）：`F5` 关掉后再手动，或用程序发指令 |
| `echo /image_raw` 卡死终端 | 一帧 4.7 MB：用 `--field header` 只看头，或改用 rqt_image_view |
