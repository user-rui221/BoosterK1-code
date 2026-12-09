# 浏览器视觉检测与状态查看器

只读订阅相机、`/booster_soccer/detection`、`/booster_soccer/player_decision`、`/booster_soccer/game_controller`、`/LocoApiTopicReq`、`/booster_soccer/robot_pose` 与 `/booster_soccer/visualization_obstacle_grid`，不发布任何 ROS 消息、不控制机器人。无需 DISPLAY、X11 或额外 pip 安装。

## 启动

### 1. 在仿真容器中启动
两个宿主机终端分别运行：

```bash
docker exec -it vdc76-k1 bash -lc 'cd /root/workspace/robocup_demo; bash tools/vision_viewer/run.sh'
```

```bash
python3 tools/vision_viewer/local_proxy.py --container vdc76-k1
```

### 2. 在 K1 实机上启动（NV12 原始相机）
在 K1 `/home/booster/workspace/BoosterK1-code` 下运行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 tools/vision_viewer/viewer.py \
  --host 127.0.0.1 --port 18081 \
  --image-topic /boostercamera/head/rgb --raw
```

宿主机建立 SSH 端口转发后打开 `http://127.0.0.1:18081`：

```bash
ssh -N -L 18081:127.0.0.1:18081 booster@192.168.10.102
```

> 若使用隔离机器人名（如 `robot_name:=bt_avoid_check`），可追加 `--robot-name bt_avoid_check`，查看器会自动拼接 `/booster_soccer/detection/bt_avoid_check`、`/LocoApiTopic/bt_avoid_checkReq` 与 `/booster_soccer/robot_pose/bt_avoid_check`。

## 端口已被占用

如果之前已启动服务，直接打开 `http://127.0.0.1:18081`，不要再次启动同一服务。

## 新增功能：有效障碍物标记与机器人状态时间线

- **有效障碍判定与高亮**（与 `DribbleAvoidDecide` 规则一致）：
  - **视觉障碍**（`Opponent` 及默认启用的 `Person`）：置信度 `>= 35`、`x > 0.15 m`、`hypot(x, y) <= 2.5 m` 视为**有效障碍**（橙框 `[障碍]`）；若落在正前阻挡走廊 `x ∈ [0.20, 2.0] m` 且 `|y| <= 0.55 m` 内，升级标为**正前阻挡**（粗红框 `[阻挡]`）。
  - 未达置信度或超出范围的 `Person`/`Opponent` 框会以灰色虚线标出并提示原因（`置信度低`、`超出范围`、`后方/过近`），方便排查为何未触发避障。
  - **深度栅格障碍**：订阅 `/booster_soccer/visualization_obstacle_grid`，按 `--depth-min-points`（默认 `5.0`）与球周边排除半径（默认 `0.25 m`）过滤，并同步绘制到右侧俯视走廊雷达图。
- **机器人实时状态与画面 HUD**：
  - 实时显示裁判状态（`INITIAL/READY/SET/PLAY/END`）、当前决策（中文 + 英文）、避障方向（左绕/右绕/无）、速度指令（`vx, vy, vyaw`）、头角与位姿；
  - 相机画面左上角可选叠加半透明 HUD（保存截图时会一并保留）。
- **每时刻状态时间线**：
  - 在状态变更或每 `0.5 s` 记录一条带本地时间戳的快照（比赛状态、决策/避障、速度、视觉/深度有效与阻挡计数），支持点击“暂停画面”逐步回看及“导出状态记录(JSON)”。
- **原有功能保留**：
  - 90 帧图像缓冲按时间戳匹配检测框（默认 `100 ms` 容差），超时/中断超过 `2 s` 隐藏旧框；支持只看定位地标、暂停、保存带框截图。

## 常用参数

- `--vision-min-conf 35.0` / `--depth-min-points 5.0` / `--detect-dist 2.0` / `--corridor-half-width 0.55` / `--ball-exclude-radius 0.25`
- `--no-include-person`：视觉障碍中忽略 `Person`（仅看 `Opponent`）
- `--image-topic` / `--detection-topic` / `--decision-topic` / `--game-controller-topic` / `--loco-topic` / `--pose-topic` / `--obstacle-grid-topic`

## 验证

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s tools/vision_viewer -v
bash -n tools/vision_viewer/run.sh
```
