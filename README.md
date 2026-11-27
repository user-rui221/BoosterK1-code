本仓库是在[https://github.com/BoosterRobotics/robocup_demo]()基础上进行的改进。
相关说明文档在[https://github.com/user-rui221/BoosterK1]()仓库中。

## 编译
`./scripts/build_no_cuda.sh`
## 运行自定义裁判盒+启动机器人
（1）启动裁判盒
[https://github.com/user-rui221/BoosterK1]()有介绍如何安装和启动自定义裁判盒

（2）在仓库根目录启动机器人

```bash
./scripts/sim_start.sh
```

默认监听 UDP `38380`，使用仿真平台提供的位姿。可在 [configs/sim_start.conf](configs/sim_start.conf) 修改 `SIM_GC_PORT` 和 `SIM_LOCALIZATION_SOURCE`，下次启动时生效，无需重新编译。将 `SIM_LOCALIZATION_SOURCE` 设为 `vision` 即可使用视觉定位。

单次启动仍可用 `GC_PORT` 环境变量和 `localization_source:=...` 命令行参数覆盖配置。
