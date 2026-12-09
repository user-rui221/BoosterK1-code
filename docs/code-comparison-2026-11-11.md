# 当前代码与初始目录对比（2026-11-11）

## 比较口径与结论

- 指定基准：容器 /root/robocup_demo，Git HEAD为 fa4f31c（fix: readme）。
- 当前目录：容器 /root/workspace/robocup_demo，对应宿主机当前工作区；HEAD为 bb2ac08。
- 比较当前磁盘内容，包含未提交修改，不仅比较Git提交。
- 基准目录不是干净的官方检出：4个受跟踪文件已有本地修改，另有ONNX Runtime解压目录。下文单独说明其与官方HEAD的差异。
- SHA-256逐文件比较，符号链接比较目标；排除.git、build、install、log、__pycache__、.venv、venv目录以及.log/.pyc文件；不比较权限/时间戳。
- 在本报告生成前的快照中：21个已有文件不同，346个文件/链接新增，0个删除。新增项中307个位于裁判盒dist发布目录，39个位于发布目录之外（含源码、文档、编辑器设置、许可证、1个运行库）。
- 本次只读分析代码并新增报告/维护日志，没有构建、运行仿真、修改功能代码或提交Git。

## 相对指定基准目录的21个修改文件

| 文件 | 内容 |
| --- | --- |
| [scripts/sim_start.sh](../scripts/sim_start.sh) | 接收 GC_PORT 环境变量，传给裁判接收节点，默认3838。 |
| [scripts/sim_start_multi.sh](../scripts/sim_start_multi.sh) | 同上，多机器人启动支持独立裁判端口。 |
| [src/brain/behavior_trees/game.xml](../src/brain/behavior_trees/game.xml) | INITIAL分支增加SetVelocity零速。 |
| [src/brain/config/config.yaml](../src/brain/config/config.yaml) | 队号29改为1；增加6项localization参数，默认vision。 |
| [src/brain/include/brain.h](../src/brain/include/brain.h) | 真值订阅与校验接口、状态互斥锁、重置请求/回执/代次、可重置计时状态。 |
| [src/brain/include/brain_config.h](../src/brain/include/brain_config.h) | 增加启动时缓存的定位来源、话题、超时和坐标变换。 |
| [src/brain/include/brain_data.h](../src/brain/include/brain_data.h) | 增加真值是否接收、接收时间、动作阻止及踢球状态。 |
| [src/brain/include/brain_tree.h](../src/brain/include/brain_tree.h) | 行为树halt/reset接口、动作中断处理、将部分static状态改为成员。 |
| [src/brain/include/robot_client.h](../src/brain/include/robot_client.h) | resetRound接口，速度及避障/导航状态改为可初始化和重置的成员。 |
| [src/brain/launch/launch.py](../src/brain/launch/launch.py) | 暴露6个localization_*启动参数，支持覆盖YAML。 |
| [src/brain/src/brain.cpp](../src/brain/src/brain.cpp) | 真值独占场地位姿、同步odomToField、断流停止/恢复；INITIAL边沿触发重置、新定位门控、旧感知过滤、裁判消息校验、回调/决策互斥；修复校准后地标与球门柱副本未写回。 |
| [src/brain/src/brain_communication.cpp](../src/brain/src/brain_communication.cpp) | 队友消息收发/策略状态访问加锁，避免与行为树重建并发。 |
| [src/brain/src/brain_config.cpp](../src/brain/src/brain_config.cpp) | 定位配置解析、合法性检查及实际配置日志。 |
| [src/brain/src/brain_tree.cpp](../src/brain/src/brain_tree.cpp) | 真值模式隔离手动校准；重建行为树/黑板；踢球、找球、转身、任意球动作中断发零速；移除未用于输出的平滑计算。 |
| [src/brain/src/locator.cpp](../src/brain/src/locator.cpp) | 8类视觉定位节点增加真值模式分支，原视觉求解算法未重写。 |
| [src/brain/src/robot_client.cpp](../src/brain/src/robot_client.cpp) | VisualKick显式V1/version=0；INITIAL/未定位/无真值时禁止非零速度及相关踢球启动；避障与导航状态可重置。 |
| [src/game_controller/CMakeLists.txt](../src/game_controller/CMakeLists.txt) | 目标依赖加入std_msgs。 |
| [src/game_controller/include/game_controller_node.h](../src/game_controller/include/game_controller_node.h) | 重置请求地址表、互斥锁、退出标志、ROS请求和状态接口。 |
| [src/game_controller/launch/launch.py](../src/game_controller/launch/launch.py) | 新增port和enable_test_reset参数，默认3838及true。 |
| [src/game_controller/src/game_controller_node.cpp](../src/game_controller/src/game_controller_node.cpp) | 增加RBR1/RBA1定向重置/回执桥接、字段校验、有界超时表、UDP接收超时及线程退出；保留已有v19兼容。 |
| [src/vision/src/vision_node.cpp](../src/vision/src/vision_node.cpp) | save_data=false时data_logger_为空，增加非空判断避免崩溃。 |

## 新增功能与文件

- src/brain/src/round_reset.cpp：定向本轮重置，匹配队号/球员，32位ID去重，回调排队、tick执行；停止动作、请求WALK、清理感知/协作/计时/定位缓存，等待新定位；完成后回执。不会摆回仿真中的机器人或球。
- tools/localization：真值定位8项集成测试、本轮重置6项集成测试。
- tools/referee_box：网页和Qt桌面裁判盒、状态包发送、连接设置导入导出、可选容器地址发现、指定球员重置及同ID重试、反馈/超时、测试、打包脚本、运行依赖与许可证。
- tools/vision_viewer：相机与检测只读订阅，浏览器叠加显示，时间戳匹配、编号/列表对应、地标过滤、暂停截图、宿主机代理与测试。
- AGENTS.md与docs：进度记录、历史日志、定位切换及本轮重置说明。
- .vscode/settings.json：Markdown编辑器相关自动锁定组设置，不影响机器人运行。

发布目录之外新增文件完整列表（本次生成的报告不计入快照）：

- .vscode/settings.json
- AGENTS.md
- docs/2026-11-06.md
- docs/2026-11-07.md
- docs/2026-11-10.md
- docs/2026-11-11.md
- docs/README.md
- docs/round-reset.md
- docs/simulation-localization.md
- src/brain/src/round_reset.cpp
- tools/localization/test_ground_truth.py
- tools/localization/test_round_reset.py
- tools/referee_box/.gitignore
- tools/referee_box/DESKTOP_README.md
- tools/referee_box/LICENSE
- tools/referee_box/README.md
- tools/referee_box/build_linux.sh
- tools/referee_box/desktop.py
- tools/referee_box/desktop_core.py
- tools/referee_box/linux-libs/COPYRIGHT-libxcb-cursor
- tools/referee_box/linux-libs/libxcb-cursor.so.0
- tools/referee_box/prepare_linux_libs.sh
- tools/referee_box/referee_box.py
- tools/referee_box/requirements-build.txt
- tools/referee_box/requirements-desktop.txt
- tools/referee_box/run_desktop.sh
- tools/referee_box/setup_linux.sh
- tools/referee_box/test_desktop.py
- tools/referee_box/test_referee_box.py
- tools/referee_box/test_reset.py
- tools/referee_box/third_party_licenses/NOTICE.txt
- tools/referee_box/third_party_licenses/Qt-GPL-3.txt
- tools/referee_box/third_party_licenses/Qt-LGPL-3.txt
- tools/vision_viewer/README.md
- tools/vision_viewer/index.html
- tools/vision_viewer/local_proxy.py
- tools/vision_viewer/run.sh
- tools/vision_viewer/test_viewer.py
- tools/vision_viewer/viewer.py

## 基准目录和当前目录共有、相对官方fa4f31c的修改

这些改动不会出现在上面的目录对比中，但属于相对最初官方提交的变更：

| 文件 | 相对官方提交的修改 |
| --- | --- |
| scripts/build.sh | 加入容器SDK的CPATH/LIBRARY_PATH；colcon失败时返回失败码，不再继续报告构建完成。 |
| src/brain/config/config.yaml | 相机内参、深度及深度内参话题从StereoNetNode改为rgbd_camera。 |
| src/vision/config/vision.yaml | 相机话题改为仿真rgbd_camera；检测模型从best_digua_second_10.3.engine改为sim_data_det_0126.onnx；分割模型从best_seg_orin_10.3.engine改为sim_data_seg_0126.onnx。 |
| src/game_controller/src/game_controller_node.cpp | 兼容平台198字节RoboCup v19数据包，转换比赛阶段/任意球状态、队伍/球员信息，补齐替补槽位及判罚映射；保留原Humanoid格式接收。 |

因此，相对官方提交，受跟踪的源码/配置/脚本文本修改范围为上述21个文件再加scripts/build.sh和src/vision/config/vision.yaml，共23个文件；新增文件另计。

## 模型与依赖

- 两目录现有模型和第三方二进制没有内容差异。
- 核验官方Git LFS记录：8个模型、4个Ceres库文件、2个ONNX Runtime压缩包，共14个文件的SHA-256与官方LFS oid完全一致。Git状态中的M不能据此解释为重新训练、模型替换或库内容被修改。
- 检测/分割模型“选择配置”发生了变化，模型文件本身未变化。
- 两边均存在third_party/onnxruntime-linux-x64-1.23.2解压目录，内容相同；当前新增的Qt/Python等依赖主要来自裁判盒打包。

## 保持原实现的部分与验证边界

- 前锋、守门员、任意球等子树XML与指定基准相同；game.xml仅增加INITIAL零速节点。
- 视觉识别/投影算法主体未修改，vision_node.cpp仅增加日志对象非空判断。
- 视觉定位求解主体未重写；新增真值模式旁路。找球/追球/调整/踢球框架保留，增加中断停车及状态清理。
- 球场坐标、运动及踢球底层SDK/平台源码不在本次目录改造范围。
- 原工作日志记录8项真值定位、6项重置、10项裁判盒及4项查看器测试通过；本次未重跑。真实停车、完整比赛效果和换边仍未验证。
- HEAD仅比官方多bb2ac08本地提交；本轮重置等后续功能仍包含大量未提交修改，不能只看git log判断当前完整功能。

## 附件

- [21个已有文本文件的完整差异](code-comparison-2026-11-11.diff)
- [所有差异文件清单（含发布包）](code-comparison-2026-11-11.json)

diff方向为baseline到current，不包含新增文件的正文；JSON列出新增/删除项。报告与附件是本次比较快照，后续修改不会自动同步。
