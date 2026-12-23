<div align="center">

# DayoTag 固件

**DayoTag 记忆配饰的设备固件源码, 一份代码编出 V1 圆屏和 V2 墨水屏两块板的主程序镜像.**

跑在思澈 SF32LB525UC6 上: 16 kHz 单声道录音编码成 Ogg Opus, 存到板载存储, 再经蓝牙同步给手机.<br/>
构建基于 SiFli SDK 的一个固定提交加本仓库的板级补丁, 依赖由构建脚本自己下载.

[![firmware](https://github.com/ai-maker-lab/DayoTag/actions/workflows/firmware.yml/badge.svg?branch=firmware)](https://github.com/ai-maker-lab/DayoTag/actions/workflows/firmware.yml)

</div>

```console
$ make build JOBS=4
[build-15.50] 平台: linux
...
[build-15.50] V1 产物: <仓库目录>/dist/V1-1.15.50-NON-OTA/main.bin (956396 bytes)
[build-15.50] V2 产物: <仓库目录>/dist/V2-2.15.50-NON-OTA/main.bin (932412 bytes)
```

<sub>Arch Linux x86_64 上的实际输出, 中间的下载和编译日志省略.</sub>

> [!WARNING]
> V1 和 V2 的镜像不能混刷. 两块板的屏, 充电电路和部分引脚不同.

> [!NOTE]
> 这个分支只放固件源码, 构建只产出主程序镜像 `main.bin`, 不产出串口完整烧录包. 安装包, 官方固件包和使用说明在 [`main` 分支](https://github.com/ai-maker-lab/DayoTag/tree/main) 和 [Releases](https://github.com/ai-maker-lab/DayoTag/releases).

## 两块板

| | V1 | V2 |
| --- | --- | --- |
| 屏 | 圆形 JDI 屏 | GDEH0154E01, 1.54 英寸 240x240 六色墨水屏 |
| 板级目标 | `sf32lb52-micband-v1` | `sf32lb52-micband-v2` |
| 固件版本 | `1.15.50` | `2.15.50` |
| SDK 补丁 | [`sifli-dayotag-v1.patch`](firmware/ziyan/sdk/sifli-dayotag-v1.patch) | [`sifli-dayotag-v2.patch`](firmware/ziyan/sdk/sifli-dayotag-v2.patch) |
| 板级说明 | [boards/sf32lb52-micband-v1](firmware/ziyan/boards/sf32lb52-micband-v1/) | [boards/sf32lb52-micband-v2](firmware/ziyan/boards/sf32lb52-micband-v2/) |

版本号的首位是板型, 后两段两块板共用, 定义在 [`micband_version.h`](firmware/ziyan/src/micband_version.h).

录音分段, 写入恢复, 同步, 空间回收, 显示和升级这些行为的细节写在 [firmware/ziyan/README.md](firmware/ziyan/README.md).

## 构建

下面是 Linux 上的做法 (macOS 用同一套命令, Windows 见后面的系统表). 需要联网, 以及 `bash`, GNU `make`, `git`, `tar`, `curl` (或 `wget`). SDK, Arm 工具链, uv 和 Python 3.13 不用自己装, 脚本会下载到单独的目录里.

```bash
# 只取固件分支
git clone --branch firmware --single-branch https://github.com/ai-maker-lab/DayoTag.git
cd DayoTag

# 下载依赖并编译两块板; JOBS 是并行编译数, 默认 1
make build JOBS=4

# 看产物
sha256sum dist/*/main.bin
```

成功时最后两行是上面那样的 `V1 产物` 和 `V2 产物`, `dist/` 下出现两个目录:

```text
dist/
├── V1-1.15.50-NON-OTA/
│   ├── main.bin                  V1 主程序镜像
│   └── THIRD-PARTY-NOTICES.txt   分发镜像时必须带上
└── V2-2.15.50-NON-OTA/
    ├── main.bin                  V2 主程序镜像
    └── THIRD-PARTY-NOTICES.txt
```

其它目标:

```bash
make dev           # 只下载依赖, 准备两块板的 SDK, 不编译
make firmware-v1   # 只编译 V1
make firmware-v2   # 只编译 V2
make rebuild       # 清理后重新编译
make clean         # 删除 dist 和构建工作目录, 保留下载好的依赖
```

依赖下载到 `FW_DEPS` 指的目录, 默认是用户缓存目录下的 `micband-firmware-15.50`, 可以改:

```bash
make build FW_DEPS=/data/dayotag-deps JOBS=8
```

实测磁盘占用: 只编一块板约 3.7 GB, 两块板约 5.2 GB. 其中下载的压缩包 0.7 GB, 工具链 1.3 GB, 每块板解压出的 SDK 约 1.5 GB, 剩下是 Python 和编译的中间文件.

实测耗时: 在限制为 6 核, 8 GB 内存的 Ubuntu 24.04 容器里, 从空目录开始下载并编好一块板用了约 2 分钟, 下载速度不同会差很多.

仓库目录和 `FW_DEPS` 的路径里都不要有中文或空格.

<details>
<summary><b>脚本下载了什么</b></summary>

| 内容 | 版本 |
| --- | --- |
| [SiFli SDK](https://github.com/OpenSiFli/SiFli-SDK/tree/72f76763bc4176b54d054b6acd84a558aa7ee7f3) | 提交 `72f76763bc4176b54d054b6acd84a558aa7ee7f3` |
| SiFli-Bluetooth | 提交 `12858e151fbc6bb4dab7f6bdb8d951f2e3589340` |
| SiliconSchema | 提交 `304658c6edd5497211b7d152932327ce6e4450ff` |
| Arm GNU Toolchain | 14.2.rel1 (GCC 14.2.1), 由 SDK 的安装脚本下载 |
| uv, Python 3.13, SCons | 装在 `FW_DEPS` 里, 不动系统环境 |

每块板各自从同一个 SDK 提交解压出一份, 只打自己那一份补丁, 再把 [`boards/`](firmware/ziyan/boards/) 和 [FlashDB](firmware/ziyan/third_party/sifli_external/FlashDB/) 装进去. Opus 1.4 用的是 SDK 自带的 `external/opus-1.4`.

SDK 的三个压缩包固定从 GitHub 下载. Arm 工具链和 sftool 由 SDK 的安装脚本下载, 默认走思澈的国内镜像; 在访问 GitHub 更快的网络里可以改成直接从 GitHub 下载:

```bash
SIFLI_SDK_MIRROR_CHINA=0 make build
```

</details>

<details>
<summary><b>在哪些系统上跑过</b></summary>

| 系统 | 状态 |
| --- | --- |
| Linux x86_64 | 跑过: Arch Linux, 以及干净的 Ubuntu 24.04 容器. CI 用 `ubuntu-latest` |
| macOS | 有脚本 (`scripts/build_firmware.sh`, 双击入口 `build.command`), CI 不覆盖 |
| Windows | 有脚本 (`scripts/build_firmware.ps1`, 双击入口 `build.cmd`; 需要 PowerShell 7, `tar`, `git`), CI 不覆盖 |

</details>

## 写进设备

设备的 Type-C 口只引出 3.3 V 串口, 要配外置 USB 转串口. 接线, 进下载模式和官方完整烧录包的用法见 `main` 分支的[固件串口烧录指南](https://github.com/ai-maker-lab/DayoTag/blob/main/docs/FIRMWARE_FLASHING.md).

日常使用请用官方发布的固件: App 里升级, 或者用 Releases 里的串口完整烧录包. 自己编的 `main.bin` 没有经过发布前的真机验证.

<details>
<summary><b>开发时只换主程序镜像</b></summary>

两块板的分区表相同 ([`ptab.json`](firmware/ziyan/boards/sf32lb52-micband-v2/ptab.json)): 主程序从 `0x12020000` 开始, 分区大小 7 MiB. 用思澈开源的串口工具 sftool 可以只写这一个分区. 它的可执行文件在 [sftool 的 Releases](https://github.com/OpenSiFli/sftool/releases) 里; 构建时 SDK 也会下载一份到 `FW_DEPS` 下的 `sifli-tools/tools/sftool/`.

串口按烧录指南接好, 设备正常开着机. 先把原来的主程序读出来留底, 再写新的:

```bash
# 备份现有主程序 (整个分区, 7 MiB)
sftool -c SF32LB52 -p /dev/ttyUSB0 read_flash backup-main.bin@0x12020000:7340032

# 写入并校验 (V1 换成 dist/V1-1.15.50-NON-OTA/main.bin)
sftool -c SF32LB52 -p /dev/ttyUSB0 write_flash --verify dist/V2-2.15.50-NON-OTA/main.bin@0x12020000

# 要退回去时, 把备份写回同一个地址
sftool -c SF32LB52 -p /dev/ttyUSB0 write_flash --verify backup-main.bin@0x12020000
```

写完设备会自己重启. 串口日志是 1000000 波特, 开机能看到 `fw 2.15.50` 这一行.

读出, 写入加校验这两步在 V2, Linux, sftool 0.2.8 上实际跑过, 过程中没有手动复位设备. V1 的地址相同, 但没有在 V1 上这样写过. 不要整片擦除, 那会清掉设备身份和校准数据.

</details>

## 目录

```text
.
├── Makefile                      所有构建目标的入口, 按系统转给下面的脚本
├── scripts/
│   ├── build_firmware.sh         Linux 和 macOS 的构建脚本
│   └── build_firmware.ps1        Windows 的构建脚本
├── release-notes/                各版本 Release 的说明, 发布时由 CI 读取
└── firmware/ziyan/
    ├── src/                      固件源码
    ├── boards/                   两块板的板级文件和分区表
    ├── sdk/                      两块板各自的 SDK 补丁
    ├── project/                  SCons 工程
    ├── third_party/              随源码带的第三方库 (FlashDB)
    ├── tests/, scripts/          主机测试和辅助脚本
    └── THIRD-PARTY-NOTICES.txt   第三方组件的声明和许可证全文
```

## 测试

主机测试不需要设备, 也不需要先构建, 用的是系统自己的工具: Python 3, Node.js, `cc` 和 `c++`, 以及带 ASan/UBSan 运行库的 `clang`. 在 Ubuntu 24.04 上用 GCC 13.3, Clang 18, Python 3.12 和 Node.js 18 跑通过:

```bash
cd firmware/ziyan
export TMPDIR="$(mktemp -d)"
sh scripts/run_policy_tests.sh
```

其余几组测试, 以及要用到已打补丁 SDK 的文件系统和 OTA 元数据测试, 命令列在 [firmware/ziyan/README.md](firmware/ziyan/README.md#回归). 主机测试替不了两块板上的真机验证.

## CI

[`.github/workflows/firmware.yml`](.github/workflows/firmware.yml) 在推送到 `firmware` 分支和针对它的 Pull Request 上运行:

| 任务 | 做什么 |
| --- | --- |
| `host tests` | 跑全部主机测试 |
| `build v1`, `build v2` | 下载依赖, 编译对应板型, 再对打好补丁的 SDK 跑文件系统和 OTA 元数据测试. 镜像, SHA-256 和符号表 (`symbols-v1`, `symbols-v2`) 作为构建附件保留 30 天. 链接顺序随机器变化, 镜像不是逐字节可复现的, 比较两次构建用符号表 |
| `release` | 只在推送标签时运行. `firmware-v15.50` 对应 V1 `1.15.50` 和 V2 `2.15.50`, 发一个 Release; 带后缀的 `firmware-v15.50-rc1` 发成 Pre-release. 它先核对标签和版本头一致, 附件是两块板的 `main.bin`, 声明文件和 SHA-256. Release 的说明取自 [`release-notes/`](release-notes/) 下同版本号的文件, 末尾自动附上校验值. 都不标成 Latest |

## 第三方组件

| 组件 | 许可证 | 用在哪 |
| --- | --- | --- |
| SiFli SDK 的板级支持和示例代码 | Apache-2.0 | 板级文件和 SDK 补丁的基础 |
| Opus 1.4 | BSD-3-Clause | 录音编码, 用 SDK 自带的源码 |
| RNNoise v0.1.1 | BSD-3-Clause | 降噪, 以预编译静态库 [`librnnoise.a`](firmware/ziyan/src/rnnoise/) 的形式链接 |
| FlashDB 2.1.1 | Apache-2.0 | 随源码携带, 构建时装进 SDK 的 `external/` |
| Arm GNU Toolchain 14.2.rel1 的运行库 | 见声明文件 | Newlib 和 libgcc 链接进镜像 |

完整的声明和许可证全文在 [THIRD-PARTY-NOTICES.txt](firmware/ziyan/THIRD-PARTY-NOTICES.txt). 分发编出来的固件镜像时必须带上这个文件.

## 许可证

第三方组件按上表各自的许可证. 本分支里 DayoTag 自有的源码还没有附带许可证文件; 在它加入之前, 这部分源码保留所有权利.

## 反馈

问题和建议提到 [Issues](https://github.com/ai-maker-lab/DayoTag/issues), 请写明板型 (V1 或 V2), 固件版本和构建用的系统. 产品使用上的问题先看 `main` 分支的[使用指南](https://github.com/ai-maker-lab/DayoTag/blob/main/docs/USER_GUIDE.md).
