# energy_vision（蓝色大肥鱼算法 ROS 2 包）

对接 [robomini_sim](https://github.com/tianze-dev/robomini_sim)（Gazebo Harmonic + ROS 2 Jazzy）。
本包实现中期考核第 1–3 部分，第四部分只需在第 3 部分基础上加开火与提前量。

## 节点与话题

| 节点 | 作用 | 输入 | 输出 |
| --- | --- | --- | --- |
| `camera_node` | 取流/实时显示（帧率/截图/录制，第二部分） | `/camera/image_raw` | — |
| `light_detector` | **方案 A**：HSV 灯条 + 标注 + 位姿（第一、三部分） | `/camera/image_raw` | `/vision/pending_target_pose`、`/vision/rune_states` |
| `yolo_target_node` | **方案 B**：YOLO 检测靶板 + 位姿（第一、三部分） | `/camera/image_raw` | `/vision/pending_target_pose`、`/vision/rune_states` |
| `pose_aim_node` | 位姿 → 瞄准角 + 开火（第三、四部分） | `/vision/pending_target_pose`、`/gimbal_to_vision` | `/vision_to_gimbal` |
| `aim_node` / `aim_follower` / `joint_state_adapter` | 旧版像素伺服链路（**legacy，勿用**） | — | — |

**检测方案二选一**（不要同时开）：

| 方案 | 启动 | 适用 |
| --- | --- | --- |
| A. HSV 灯条 | `ros2 run energy_vision light_detector` | 灯条分离清晰时 |
| B. YOLO | `ros2 run energy_vision yolo_target_node --ros-args -p model:=<best.pt>` | 遮挡/灯条合并、追求稳定 |

两种方案输出**同一个话题格式**，`pose_aim_node` 不用改。

`pose_aim_node` 直接消费 `/vision/pending_target_pose`
（`geometry_msgs/PoseStamped`，`position.x/y/z` 即靶心在相机光轴系的 右/下/前 坐标，米），
内部完成 相机系→云台系 变换、枪口偏移修正、重力补偿、旋转靶提前量，再按仿真接口发 `/vision_to_gimbal`。

## 实机相机接入（MaixCAM2 / USB）

仿真用的是 `/camera/image_raw`，实机只要把真实相机也发到这个话题，**下游全部不用改**：

```bash
# A. MaixCAM2 推流（未标定：按视场角自动估算内参）
ros2 launch energy_vision camera_real.launch.py \
  source:=rtsp://<MaixCAM2-IP>:8554/live hfov_deg:=70.0

# B. 已标定
ros2 launch energy_vision camera_real.launch.py \
  source:=rtsp://<MaixCAM2-IP>:8554/live calib_file:=$HOME/ost.yaml

# C. USB 摄像头 / MaixCAM2 的 UVC 模式
ros2 launch energy_vision camera_real.launch.py source:=0

# 连检测+瞄准一起起
ros2 launch energy_vision camera_real.launch.py source:=0 use_detector:=true
```

**标定**（想要准确角度才需要；只做第 2 部分演示可以不标）：

```bash
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 \
  image:=/camera/image_raw camera:=/camera
# 窗口里点 CALIBRATE -> SAVE，得到 ost.yaml，再用 -p calib_file:=<路径>
```

不标定时 `camera_bridge` 会按 `fx = (w/2)/tan(hfov/2)` 生成内参，
角度可能有几个百分点误差，但足以让检测和显示先跑起来。

> ⚠️ 注意：`yolo_target_node` 在 `camera_info` 里 `fx<=0` 时会**静默不工作**，
> 所以一定要用 `camera_bridge`（它总会发有效内参），不要直接订阅没内参的裸相机。

## 考核四部分的“显示”在哪

跑 `ros2 launch energy_vision energy_vision.launch.py` 后，**一个窗口就能看到四部分的证据**：

```bash
ros2 run rqt_image_view rqt_image_view /vision/yolo_debug
```

窗口里会叠加四行：

| 标记 | 对应部分 | 内容 |
| --- | --- | --- |
| `[P2]` | 第 2 部分 相机 | 实时帧率 + 分辨率 |
| `[P1]` | 第 1 部分 识别 | `pending=N active=M` + 检测框（YOLO 画的） |
| `[P3]` | 第 3 部分 位姿/转角 | 距离 `d`、目标相对角 `rel(yaw,pitch)` |
| `[P3/P4]` | 第 3/4 部分 指令 | 云台指令 `yaw/pitch` + `mode`（1=TRACK 2=FIRE） |

如果还想单独看原始相机画面（第 2 部分原样输出）：

```bash
ros2 launch energy_vision energy_vision.launch.py show_camera:=true
# 或
ros2 run rqt_image_view rqt_image_view /camera/image_raw
```

用 HSV 方案（`use_hsv:=true`）时，`light_detector` 自己的窗口会画 `Pending/Active`、`Pose valid`、
`Reprojection RMSE`、`Target Center`，那是第 1、3 部分的另一套显示。

## 一键启动（推荐）

```bash
# 编译一次
cd ~/projects/robomini_sim/ros2_ws
colcon build --symlink-install --packages-select energy_vision && source install/setup.bash
```

仿真跑起来后，**一条命令启动“检测 + 瞄准 + 开火”**：

```bash
ros2 launch energy_vision energy_vision.launch.py
```

- 默认用**包内自带的 YOLO 模型**（`share/energy_vision/models/rune_best.pt`），不用另外指定；
- 可选参数：`use_hsv:=true`（改用 HSV 灯条方案）、`fire_mode:=2`（对准才射）、`show_camera:=true`（另开相机窗口）；
- 注意 `use_yolo` 和 `use_hsv` **只能开一个**。

## 构建（在 Ubuntu 24.04 上）

```bash
# 1) 把本包软链进仿真工作区（不改仿真仓库本身）
ln -s "$(pwd)/algorithm/energy_vision" algorithm/robomini_sim/ros2_ws/src/energy_vision

# 2) 构建仿真（含接口）+ 本包
cd algorithm/robomini_sim && ./scripts/build.sh

# 3) 只构建本包
cd algorithm/robomini_sim/ros2_ws
source install/setup.bash
colcon build --packages-select energy_vision
```

## 运行

```bash
source /opt/ros/jazzy/setup.bash
source algorithm/robomini_sim/ros2_ws/install/setup.bash

ros2 launch robomini_sim sim.launch.py side:=blue control_mode:=auto gui:=true
ros2 run energy_vision camera_node
ros2 run energy_vision light_detector
ros2 run energy_vision pose_aim_node
```

`pose_aim_node` 参数（`ros2 run energy_vision pose_aim_node --ros-args -p ...`）：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `cam_fwd_m` / `cam_up_m` | 0.036 / 0.075 | 相机光心相对俯仰轴的 前向/向上 偏移（m） |
| `muzzle_fwd_m` | 0.095 | 枪口相对俯仰轴的 前向 偏移（m） |
| `fire_mode` | 1 | 0=只跟不射；1=识别到就射；2=对准才射 |
| `fire_align_deg` | 1.5 | 锁定开火：云台追平“带提前量的指令角”的阈值（度） |
| `gravity` | 9.81 | 重力补偿（m/s²），球下坠抬高仰角；0 关闭 |
| `pitch_offset_deg` | 0.0 | 实测标定的固定仰角偏置（度） |
| `latency_s` | 0.03 | 图像→出弹总延迟，用于旋转靶提前量 |
| `stale_timeout_s` | 0.40 | 目标丢失超过该时长后发 `mode=0` 停控 |
| `dead_reckon_s` | 0.50 | 丢失后按角速度航位推算、保持扫动的时长 |
| `smooth_alpha` | 0.3 | （已由 alpha-beta 取代，保留兼容） |
| `ab_alpha` / `ab_beta` | 0.45 / 0.08 | alpha-beta 滤波的位置/速度增益：越小越平滑，越大越跟手 |
| `jump_reset_deg` | 15 | 目标跳变超过该角度（换靶 72°）时滤波直接复位，不拖影 |
| `lock_deg` / `unlock_deg` | 0.5 / 2.0 | 静止靶锁定：误差连续小于 lock_deg 就冻结指令（云台停住），超过 unlock_deg 才解锁 |
| `max_cmd_rate_radps` | 1.0 | 指令限速（rad/s ≈ 57°/s）：越小修正越柔、越大越跟得上旋转靶 |
| `lock_frames` | 0 | 0=不锁定（默认，连续跟踪）；>0 才启用“静止靶冻结” |
| `input_alpha` | 0.35 | 输入位置低通（抑制检测框抖动，防相机乱晃） |
| `lead_gain` | 1.0 | 提前量增益：用**目标角速度**估计（由 alpha-beta 给出）×(延迟+飞行时间) 往前瞄；静止靶自动为 0，限幅 ±10° |
| `deadband_deg` | 0.2 | 死区：指令变化小于该值就不动，抑制靶心附近反复微调 |
| `yaw_sign` / `pitch_sign` | 1 / 1 | 云台方向符号；**“越追越远”就设 -1** |
| `nominal_distance_m` | 1.9 | YOLO 节点用固定距离代替框宽估算（0=用框宽，会抖） |
| `center_alpha` | 0.5 | YOLO 框中心低通 |

## 第一、二部分验证

- 第二部分：`camera_node` 窗口应稳定显示画面并叠加帧率；按 `s` 存图、`r` 录一段演示视频即可作为“实时显示”证据。
- 第一部分：`light_detector` 画面里每个靶的框与 `Pending/Active` 文字就是识别标注结果；
  识别出的灯态数量会发到 `/vision/rune_states`（形如 `pending=1 active=4`），
  可和裁判真值 `/rune/state` 的 `targets` 字段逐帧比对：

  ```bash
  ros2 topic echo /vision/rune_states
  ros2 topic echo /rune/state --field targets   # 真值，仅调试对照，不要进提交逻辑
  ```

## 第 1 部分：待激活 / 已激活（active 类）

仿真里两种灯态是**物理区分**的（`RobominiSim.cc` 里 `radialOn = pending`、`tangentialOn = pending || active`）：

| 灯态 | 亮几根 | 对应类别 |
| --- | --- | --- |
| 待激活 pending | 4 根（径向 2 + 切向 2） | `pending` (0) |
| 已激活 active | 2 根（只切向） | `active` (1) |

**当前包内模型只训了 1 类（pending）**，所以 `[P1]` 里 `active=` 恒为 0。要交第 1 部分有两条路：

**A. 补标 + 重训（推荐，能交满分）**

1. labelImg 打开 `dataset/images/train`，在**亮 2 根灯条**的靶上画框，类别 `active`（原 `pending` 框别动）；
2. `dataset/data.yaml` 已经是两类配置；
3. `python3 scripts/train_yolo.py --data dataset/data.yaml --epochs 60`；
4. 用新 `best.pt` 替换 `models/rune_best.pt`。

**B. 用 HSV 链路演示第 1 部分（不用标注）**

`light_detector` 按“4 根=待激活 / 2 根=已激活”直接区分，画面里标 `Pending`/`Active`：

```bash
ros2 run energy_vision light_detector
```

> 注意 `light_detector` 与 `yolo_target_node` 都会发 `/vision/pending_target_pose`，**不要同时开**。

## YOLO 方案（可选，替换灯条检测）

当 HSV + 几何配对在遮挡/合并灯条下不稳时，可用一个小 YOLO 直接检测“待激活/已激活”靶板。
**下游 `pose_aim_node` 完全不用改**——YOLO 节点输出同样的 `/vision/pending_target_pose`。

**包里已带数据集和权重，可直接复现**：

| 内容 | 位置 |
| --- | --- |
| 数据集（264 训练 / 66 验证，YOLO 格式） | `dataset/` |
| 训练好的权重（mAP50 ≈ 1.0） | `models/rune_best.pt`（节点默认加载） |

直接重训：

```bash
cd algorithm/energy_vision
python3 scripts/train_yolo.py --data dataset/data.yaml --epochs 60
```

重新采集/标注（想扩充数据时）：

```bash
# 0) 只装一次
pip install ultralytics

# 1) 采帧（仿真跑着、多角度多阶段各采一轮；每类建议 150~300 张）
ros2 run energy_vision collect_frames --ros-args -p out_dir:=yolo_frames -p every:=10

# 2) 用 labelImg 标框，两类：pending(0) / active(1)，导出 YOLO 格式到 yolo/
#    yolo/images/train/*.jpg  yolo/labels/train/*.txt  （val 同理，留 20%）

# 3) 训练（scripts/data.yaml 是配置模板，复制到 yolo/data.yaml 后改 path）
python3 scripts/train_yolo.py --data yolo/data.yaml --epochs 80
#   产物：yolo/runs/rune/weights/best.pt

# 4) 推理运行（与 light_detector 二选一，别同时开）
ros2 run energy_vision yolo_target_node --ros-args \
  -p model:=yolo/runs/rune/weights/best.pt -p conf:=0.35
```

原理：框中心 → 角度，框宽 → 距离（`d = fx·靶板宽/框宽`），再交给 `pose_aim_node` 做瞄准与重力补偿。
调试画面：`/vision/yolo_debug`。

## 第四部分（击打各阶段）

开火不需要额外代码：`pose_aim_node` 默认 `fire_mode=2`（锁定后开火），对准且追平指令角时自动发
`mode=2`，仿真 `launcher_node` 按 3 发/s 节流发射并自己判定命中。球速固定 12 m/s（`launcher_node`
的 `default_speed`），且**已内置重力补偿**（`gravity` 参数，默认 9.81）：球飞行中下坠，仰角自动抬高。

- 看命中：`ros2 topic echo /rune/hit`（`valid=true` 且 `score>0` 才算有效命中）；
- 看总分：`ros2 topic echo /score`（`total`、`mode_hits[0..3]`、`penalty`、`balls_fired`）；
- 分值（人工/自主）：fixed 15/30、random_fixed 20/40、small 25/50、big 30/60；
- **注意罚分**：`/score` 的 `penalty` 是“超发”扣分（每超 1 球 +20），所以务必用 `fire_mode=2`
  锁定开火，别边扫边射浪费弹药。

打各阶段的建议顺序：`fixed`（调稳对准）→ `small`（慢转，调 `dead_reckon_s`/`smooth_alpha`）
→ `random_fixed` → `big`（快转，调 `latency_s` 提前量）。

`/rune/state` 里 `stage`（0=FIXED 1=RANDOM_FIXED 2=SMALL 3=BIG）与 `speed`（机关角速度）
给旋转靶提前量提供了真值；但正式考核中第 1、3 部分必须从图像自己解，`/rune/state` 只用于调试对照，
不要在提交逻辑里直接读它当作识别结果。
