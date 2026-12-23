# DayoTag 固件 15.50 源码包

双板固件源码, 支持 V1 (`sf32lb52-micband-v1`) 和 V2 (`sf32lb52-micband-v2`), 当前版本分别为 `1.15.50` 和 `2.15.50`. 包内只有 `firmware/ziyan/` 源码, 不包含 SDK, 工具链和 Python 环境. 固件行为和功能说明见 [firmware/ziyan/README.md](firmware/ziyan/README.md).

在 Linux/macOS 解压后执行:

```bash
make build
```

常用目标:

```bash
make dev          # 只下载依赖并准备两板 SDK, 不编译
make firmware-v1  # 只编译 V1 1.15.50
make firmware-v2  # 只编译 V2 2.15.50
make rebuild      # 清理后重新编译
make clean        # 删除 dist 和构建工作目录, 保留依赖缓存
```

脚本会自动下载并管理以下依赖到缓存目录 (`FW_DEPS` 可覆盖, 默认在用户缓存目录下的 `micband-firmware-15.50`):

- uv 和 Python 3.13
- SiFli SDK 固定提交 `72f76763bc4176b54d054b6acd84a558aa7ee7f3` 及子模块
- 对应板型的 SDK 补丁和 GNU Arm 工具链 / SCons

产物输出到:

- `dist/V1-1.15.50-NON-OTA/main.bin`
- `dist/V2-2.15.50-NON-OTA/main.bin`

两台设备的镜像不能混刷. 需要联网, 并安装 GNU make.

平台会自动识别, 所有 `make` 目标都转给对应脚本:

- Linux/macOS: `scripts/build_firmware.sh`, 需要 `bash`, `tar`, `curl` (或 `wget`), 以及 `git` (或 `patch`).
- Windows: `scripts/build_firmware.ps1`, 需要 PowerShell 7 (`pwsh`), `tar` 和 `git`.

`make dev` 会打印检测到的平台和依赖目录.

也可以直接双击一键脚本构建: Windows 用根目录的 `build.cmd`, macOS 用根目录的 `build.command`. 它们只负责调用对应平台脚本执行 `build`, 命令行仍推荐 `make build`.

## 第三方组件

固件构建使用 SDK 自带的 Opus 1.4 和本仓库的 RNNoise 预编译静态库, 并包含 FlashDB 及其他第三方组件. 完整声明和许可证见 [firmware/ziyan/THIRD-PARTY-NOTICES.txt](firmware/ziyan/THIRD-PARTY-NOTICES.txt). 分发固件二进制时必须随附该文件和对应许可证.
