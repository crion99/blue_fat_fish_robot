# 中期考核 · 算法方向提交清单

提交窗口：**2026-11-16 ~ 2026-12-20 23:59**（机甲杯网站，组长统一提交）

## 必交四项

| # | 材料 | 状态 | 位置 / 说明 |
| --- | --- | --- | --- |
| 1 | 展示视频 | ☐ 待录 | 按四部分各录一段，见下方“视频脚本” |
| 2 | 技术文档 | ☑ 初稿 | [`algorithm/docs/04-中期考核算法技术文档.md`](../../algorithm/docs/04-中期考核算法技术文档.md)（导出 PDF 后提交） |
| 3 | 相关代码 | ☑ | `algorithm/energy_vision/`（ROS 2 包）+ `algorithm/cpp/`（纯 C++ 核心） |
| 4 | Git 仓库地址 | ☑ | 见下方「仓库说明」 |

## 仓库说明（电控与视觉分开建仓）

按组长要求，**电控和视觉分开放**。本方向的做法：

| 仓库 | 用途 | 地址 |
| --- | --- | --- |
| 团队主仓 | 三个方向的协作与完整历史 | <https://github.com/crion99/blue_fat_fish_robot> |
| **视觉独立仓** | 只含算法内容（根目录即 `README.md` / `energy_vision/` / `cpp/` / `docs/`） | 待创建，内容为主仓的 `algorithm-standalone` 分支 |

**首次创建**（GitHub 上先建空仓库，不要勾选 README）：

```bash
cd ~/blue_fat_fish_robot
git fetch origin algorithm-standalone
git push https://github.com/<账号>/<视觉仓名>.git algorithm-standalone:main
```

**后续同步**（主仓改完后执行一次）：

```bash
cd ~/blue_fat_fish_robot
git subtree split --prefix=algorithm -b algorithm-standalone
git push https://github.com/<账号>/<视觉仓名>.git algorithm-standalone:main
```

> 视觉仓是由 `algorithm/` 子树生成的快照，**开发仍在主仓进行**，
> 每次提交前同步一次即可；这样电控代码与视觉代码互不可见。

## 配套证据（不单独提交，供文档引用）

| 材料 | 位置 |
| --- | --- |
| 第一部分 实测记录 | [`algorithm/docs/records/2026-11-29_算法_第一部分_灯效识别实测记录.md`](../../algorithm/docs/records/2026-11-29_算法_第一部分_灯效识别实测记录.md) |
| 第三部分 实测记录 | [`algorithm/docs/records/2026-11-29_算法_第三部分_位姿与瞄准实测记录.md`](../../algorithm/docs/records/2026-11-29_算法_第三部分_位姿与瞄准实测记录.md) |
| 第三部分 技术推导 | [`algorithm/docs/03-靶位姿解算与瞄准转角.md`](../../algorithm/docs/03-靶位姿解算与瞄准转角.md) |
| 操作手册 | [`algorithm/energy_vision/README.md`](../../algorithm/energy_vision/README.md) |

## 视频脚本（建议 4 段，每段 20~40 s）

| 段 | 画面内容 | 启动命令 |
| --- | --- | --- |
| 1 识别标注 | `/vision/yolo_debug`：两类框 + `[P1] pending=1 active=N` | `ros2 run rqt_image_view rqt_image_view /vision/yolo_debug` |
| 2 相机显示 | `/camera/image_raw` + 帧率；演示 `s` 截图、`r` 录制 | `ros2 launch energy_vision energy_vision.launch.py show_camera:=true` |
| 3 位姿转角 | `[P3] d=1.90m rel(...)`、`[P3/P4] cmd yaw/pitch mode`，同框拍 Gazebo 云台转动 | 同上 |
| 4 击打得分 | Gazebo 发射 + `/rune/hit`（`valid=true`）+ `/score` 上涨；fixed 与 small 各一段 | `ros2 topic echo /rune/hit`、`ros2 topic echo /score` |

## 提交前检查

- [ ] 视频为 MP4，能正常播放，文件名统一：`2026-12-xx_算法_第N部分_xxx.mp4`
- [ ] 文档导出 PDF，能正常打开
- [ ] 仓库为**公开**，评委可直接访问
- [ ] `models/rune_best.pt`（30.3 MB）与 `dataset/`（330 张）在仓库内，可复现
- [ ] 组长确认文件命名与上传状态，保存提交凭证
