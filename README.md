# 蓝胖鱼 · 算法（视觉）方向

ROBOMINI 2027 机甲杯 · 中期考核　｜　仓库：<https://github.com/crion99/blue_fat_fish_robot>

本仓库是**算法（视觉）方向**的独立仓库，包含：能量机关灯效识别、靶位姿解算与瞄准转角、射击控制、仿真击打，以及技术文档与提交材料。

## 四部分任务与实现

| # | 任务 | 实现 | 运行证据 |
| --- | --- | --- | --- |
| 1 | 识别待激活 / 已激活灯效并标注 | `algorithm/energy_vision/scripts/yolo_target_node.py`（YOLOv8n 两类）<br>`algorithm/energy_vision/src/light_detector.cpp`（HSV 备用） | `/vision/rune_states`、`/vision/yolo_debug` 的 `[P1]` |
| 2 | 调用相机并实时显示 | `algorithm/energy_vision/src/camera_node.cpp`<br>`algorithm/energy_vision/scripts/camera_bridge.py`（实机相机） | `/camera/image_raw` 窗口 |
| 3 | 靶位姿与瞄准转角 | `algorithm/energy_vision/src/pose_aim_node.cpp`（核心解算）<br>`algorithm/cpp/include/bff/aim.hpp`（纯数学） | `/vision_to_gimbal`、`/vision/yolo_debug` 的 `[P3]` |
| 4 | 各阶段击打 | `pose_aim_node` 的 `fire_mode` | `/rune/hit`、`/score` |

## 目录

```text
.
├── algorithm/
│   ├── README.md                 # 算法方向总览（文件↔任务对照）
│   ├── energy_vision/            # ★ ROS 2 算法包（可直接拷进仿真工作区）
│   ├── cpp/                      # 纯 C++17 核心 + ctest 自检（无 ROS 依赖）
│   └── docs/
│       ├── 03-靶位姿解算与瞄准转角.md
│       ├── 04-中期考核算法技术文档.md
│       └── records/              # 第一、第三部分实测记录
├── submission/algorithm/         # 中期提交材料（技术文档 PDF、清单、执行清单）
├── .editorconfig / .gitattributes / .gitignore
└── README.md
```

## 快速开始

```bash
# 1) ROS 2 算法包 → 仿真工作区（软链或复制均可）
ln -sfn "$(pwd)/algorithm/energy_vision" <sim_ws>/src/energy_vision
cd <sim_ws>
colcon build --symlink-install --packages-select robomini_interfaces energy_vision
source install/setup.bash

# 2) Python 依赖（YOLO 推理/训练）
pip install ultralytics

# 3) 仿真 + 算法
ros2 launch robomini_sim sim.launch.py side:=blue control_mode:=auto gui:=true
ros2 launch energy_vision energy_vision.launch.py      # 检测+瞄准+开火
ros2 run rqt_image_view rqt_image_view /vision/yolo_debug

# 4) 纯 C++ 核心自检（无需 ROS）
cmake -S algorithm/cpp -B build && cmake --build build -j
ctest --test-dir build --output-on-failure
```

## 文档索引

| 文档 | 内容 |
| --- | --- |
| [`algorithm/README.md`](algorithm/README.md) | 算法方向总览、考核任务与实现对照 |
| [`algorithm/energy_vision/README.md`](algorithm/energy_vision/README.md) | 算法包操作手册（节点、话题、参数、YOLO、实机相机） |
| [`algorithm/energy_vision/TESTING.md`](algorithm/energy_vision/TESTING.md) | 端到端测试步骤 |
| [`algorithm/docs/03-靶位姿解算与瞄准转角.md`](algorithm/docs/03-靶位姿解算与瞄准转角.md) | 第三部分技术推导 |
| [`algorithm/docs/04-中期考核算法技术文档.md`](algorithm/docs/04-中期考核算法技术文档.md) | 中期验收技术文档 |
| [`submission/algorithm/README.md`](submission/algorithm/README.md) | 提交清单与视频脚本 |
| [`submission/algorithm/执行清单.md`](submission/algorithm/执行清单.md) | 中期验收执行步骤 |

## 关键指标（实测）

| 指标 | 值 |
| --- | --- |
| 识别类别 | pending / active 两类，mAP50 = 0.999 |
| 位姿距离 | 固定 1.90 m（消除框宽抖动） |
| 稳态角度误差 | < 2°（1.9 m 处约 6.6 cm） |
| 仿真得分 | small 模式累计 3200 分 |

## 时间节点

中期考核材料提交：**2026-12-20 23:59** 前（逾期取消正赛资格）。
