# 将 Booster Studio K1 仿真相机改为 640×480

本指南适用于 Linux 版 Booster Studio 的本地 K1 仿真。脚本从当前安装生成修改后的机器人资产，并保留原始种子文件供恢复。已在使用 K1 内置资产版本 2026.08.2 的 Studio 上验证种子加载。其他版本的文件结构可能不同。

## 安装

需要 Python 3.8 或更新版本，以及修改 Studio 安装目录的权限。解压工具包，在解压后的目录打开终端。

1. 完全退出 Booster Studio，再检查安装种子当前的分辨率。

   ```bash
   python3 set_k1_resolution.py status
   ```

2. 将默认分辨率改为 640×480。保留当前目录生成的 `k1-original-seed.zip`，回滚时需要它。

   ```bash
   sudo python3 set_k1_resolution.py install
   python3 set_k1_resolution.py status
   ```

3. 重新启动 Studio，打开 K1 仿真。Studio 启动时会把种子更新同步到用户资产库。引用默认 K1 资产的场景会使用新分辨率。

脚本从 `PATH` 中的 `booster-studio` 定位安装目录。如果自动定位失败，给命令加上 `--studio-root`，例如 `--studio-root ../booster-studio`。备份默认写入当前目录，也可以用 `--backup` 指定文件。若检查已显示 640×480，脚本会跳过写入，原始备份需要从此前的安装中保留。

## 脚本如何修改资产

- 在 Studio 安装目录中找到 `resources/app/booster-native/statics/virtual-robot/library-seed`。种子目录包含 `assets/robot_k1.basset` 和 `seed-manifest.json`。
- `robot_k1.basset` 是 ZIP，内含 `manifest.json`、缩略图和 `model.mjspec.zip`。脚本把内层 ZIP 根目录的 `K1.xml` 中，`rgbd_camera` 的 `resolution` 改为 `640 480`，保留视场角、相机姿态、网格资源和内置资产身份。
- 脚本重新打包两层 ZIP，计算整个 `robot_k1.basset` 的 SHA-256 和字节数，更新 `seed-manifest.json` 中 `preferred_key` 为 `robot_k1` 的条目。安装前会备份这两个文件。
- 用户资产库的默认 K1 会与安装种子同步。直接替换用户库文件可能在重启时被覆盖。用「添加物体 → 导入对象」挂载用户资产适合临时测试，但在已验证的 Studio 版本中，v2 场景另存会拒绝缺少内置资产来源的机器人，并报 `robot provenance is unavailable`。

## 验证相机输出

在仿真 ROS 2 终端执行以下命令。多机器人场景先运行 `ros2 topic list`，再用目标机器人带命名空间的话题名。

```bash
ros2 topic echo /rgbd_camera/rgb/camera_info --once
ros2 topic echo /rgbd_camera/depth/camera_info --once
ros2 topic echo /rgbd_camera/depth/image_raw --once --no-arr
```

预期 `width: 640`、`height: 480`。如果仍是旧尺寸，先确认整个 Studio 已重启，再检查当前场景上的机器人是否来自默认 K1 资产。

## 恢复原始分辨率

完全退出 Studio。在同一个解压目录执行：

```bash
sudo python3 set_k1_resolution.py restore
python3 set_k1_resolution.py status
```

如果安装时用了 `--backup`，回滚时也使用同一个备份文件。重启 Studio，再从 `CameraInfo` 确认相机已回到原始尺寸。K1 内置资产版本 2026.08.2 的原始尺寸为 320×240。

Studio 升级或重装可能会重置分辨率。先运行 `status` 检查新版本，再为新版本使用新的备份文件。脚本检测到安装文件与备份不匹配时会停止。
