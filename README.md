# 算法 / 视觉方向

对接 [robomini_sim](https://github.com/tianze-dev/robomini_sim)（Gazebo Harmonic + ROS 2 Jazzy）。

代码分两块：

- **ROS 2 算法包** [`energy_vision/`](energy_vision/README.md)：直接对接仿真，负责识别、位姿、瞄准、开火；
- **纯 C++ 核心** [`cpp/`](cpp/README.md)：不依赖 ROS，可单独编译 + `ctest` 自检数学与误差。

## 目录

```text
algorithm/
├── README.md                              # 本文件
├── docs/
│   ├── 03-靶位姿解算与瞄准转角.md           # 第三部分：坐标/公式/误差推导
│   ├── 04-中期考核算法技术文档.md           # 中期验收总文档
│   └── records/                           # 实测记录表（第一、第三部分）
├── energy_vision/                         # ★ ROS 2 算法包（可直接拷进仿真工作区）
│   ├── src/                               # C++ 节点
│   │   ├── pose_aim_node.cpp              #   ★ 第三/四部分：位姿→转角、重力、开火
│   │   ├── light_detector.cpp             #   第一部分方案 A（HSV）
│   │   ├── camera_node.cpp                #   第二部分：实时显示/截图/录制
│   │   └── legacy 节点（aim_node 等）
│   ├── scripts/                           # Python 节点与工具
│   │   ├── yolo_target_node.py            #   ★ 第一部分方案 B + 第三部分位姿
│   │   ├── camera_bridge.py               #   实机相机（MaixCAM2/USB）桥接
│   │   ├── train_yolo.py / collect_frames.py
│   │   └── data.yaml
│   ├── models/rune_best.pt                # 两类 YOLO 权重（pending/active）
│   ├── dataset/                           # 330 张标注数据（264 训练 / 66 验证）
│   ├── launch/                            # energy_vision / camera_real / camera_fk
│   └── src/third_party/json_lite.hh       # 自带依赖，不引用仿真源码树
├── cpp/                                   # 纯 C++17 核心 + 自检
│   ├── include/bff/aim.hpp                # ★ 瞄准数学（角度解算）
│   ├── include/bff/pnp.hpp / camera.hpp   # 位姿解算
│   ├── include/bff/rune_detector.hpp      # HSV 灯效识别
│   ├── apps/live_view.cpp                 # 单机实时显示
│   ├── apps/pose_selftest.cpp             # 第三部分蒙特卡洛
│   └── apps/rune_selftest.cpp             # 第一部分合成评估
└── robomini_sim/                          # 第三方仿真平台（单独 clone，不入库）
```

## 考核任务与实现位置

| # | 任务 | 实现文件 | 运行证据 |
| --- | --- | --- | --- |
| 1 | 识别待激活/已激活并标注 | `energy_vision/scripts/yolo_target_node.py`（YOLO，两类）<br>`energy_vision/src/light_detector.cpp`（HSV 备用） | `/vision/rune_states`、`/vision/yolo_debug` 的 `[P1]` |
| 2 | 相机调用与实时显示 | `energy_vision/src/camera_node.cpp`<br>`energy_vision/scripts/camera_bridge.py`（实机） | `/camera/image_raw` 窗口 |
| 3 | **位姿解算 + 瞄准转角** | **`energy_vision/src/pose_aim_node.cpp`**<br>`energy_vision/scripts/yolo_target_node.py`（出位姿）<br>`cpp/include/bff/aim.hpp`（核心数学）<br>`docs/03-靶位姿解算与瞄准转角.md`（推导） | `/vision_to_gimbal` 的 yaw/pitch；`/vision/yolo_debug` 的 `[P3]` |
| 4 | 各阶段击打 | `pose_aim_node.cpp` 的 `fire_mode` | `/rune/hit`、`/score` |

> “算角度”不是单独一个节点，而是分三段：
> **检测出像素** → `yolo_target_node` 转成相机系坐标 → **`pose_aim_node` 解算 yaw/pitch**（含相机-枪口视差、重力补偿、旋转靶前馈）。

## 拷进仿真环境即可用

包是**自包含**的：只依赖 ROS 2 本身的包 + 仿真工作区的 `robomini_interfaces`，
**不引用仿真源码树的任何路径**（`json_lite.hh` 已随包附带）。

```bash
# 1) 软链进仿真工作区（或直接复制整个 energy_vision 目录）
ln -sfn "$(pwd)/algorithm/energy_vision" algorithm/robomini_sim/ros2_ws/src/energy_vision

# 2) 编译（会自动构建接口包 + 算法包）
cd algorithm/robomini_sim/ros2_ws
colcon build --symlink-install --packages-select robomini_interfaces energy_vision
source install/setup.bash

# 3) 跑
ros2 launch energy_vision energy_vision.launch.py
```

Python 节点额外需要：

```bash
pip install ultralytics     # 推理/训练；不要装在会覆盖系统 ROS 的 venv 里
```

编译依赖（Ubuntu）：

```bash
sudo apt install -y ros-jazzy-cv-bridge ros-jazzy-tf2 ros-jazzy-tf2-ros \
  ros-jazzy-tf2-geometry-msgs libopencv-dev
```

## 快速开始

```bash
# 纯 C++ 核心（无需 ROS）
sudo apt install -y build-essential cmake libopencv-dev
cmake -S algorithm/cpp -B build && cmake --build build -j
ctest --test-dir build --output-on-failure

# 仿真 + 算法
ros2 launch robomini_sim sim.launch.py side:=blue control_mode:=auto gui:=true
ros2 launch energy_vision energy_vision.launch.py        # 检测+瞄准+开火 一条命令
ros2 run rqt_image_view rqt_image_view /vision/yolo_debug
```

完整操作手册见 [`energy_vision/README.md`](energy_vision/README.md)，
端到端测试步骤见 [`energy_vision/TESTING.md`](energy_vision/TESTING.md)。

## 设计要点

- **相机与枪管同向**，外参只剩固定平移；`pose_aim_node` 按真实安装几何解算
  （相机在俯仰轴上方 7.5 cm、前方 3.6 cm），并做重力下坠补偿与旋转靶前馈。
- **检测有两条路**：HSV 灯条法（无依赖、易调）与 YOLO（鲁棒、需训练）。
  两者输出同一话题格式，下游完全复用。
- **稳定性是主要工作量**：输入低通 + alpha-beta 滤波 + 限速 + 死区 + 目标连续性锁定，
  详见技术文档第 6 章。
- **纯 C++ 核心**可脱离 ROS 单独验证数学与误差，`ctest` 覆盖 PnP、瞄准闭环与灯效识别。
