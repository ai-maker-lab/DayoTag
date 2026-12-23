# DayoTag 固件

SF32LB525UC6 双板固件源码, 支持 V1 圆屏 JDI 和 V2 六色墨水屏. 当前版本: V1 `1.15.50`, V2 `2.15.50`.

| 硬件 | 板级目标 | 版本 | SDK 补丁 |
| --- | --- | --- | --- |
| [V1 圆屏 JDI](boards/sf32lb52-micband-v1/) | `sf32lb52-micband-v1` | `1.15.50` | [`sifli-dayotag-v1.patch`](sdk/sifli-dayotag-v1.patch) |
| [V2 墨水屏](boards/sf32lb52-micband-v2/) | `sf32lb52-micband-v2` | `2.15.50` | [`sifli-dayotag-v2.patch`](sdk/sifli-dayotag-v2.patch) |

两板的镜像不能混刷. 版本号位于 `src/micband_version.h`, 首位由板型选择, 后两段共用.

## 当前源码行为

### 绑定和麦克风

- 配对使用六位码或按键确认, 具体取决于板型和连接能力. 新配对流程无需六位码时, 设备在能力表上报 `button_pair`, 仅接受配对窗口内物理按下并松开的单击. USB 和蓝牙命令不能模拟物理确认. V1 等待时显示 `Click once / to pair`, 取消后清除提示并恢复待配对画面.
- 已绑定时可接收壁纸, 录音和文件同步. 设备号和蓝牙名称保持一致; 未绑定配对画面只在 240x240 屏幕上按编号一致条件绘制二维码, 普通断连不会触发二维码.

### 录音和小时分段

- 两板均采集 16 kHz 单声道音频, 编码为 Ogg Opus. 小时录音按 UTC 整点分段. 校时或跨整点时, 根据采样位置和当时的时钟为积压和预滚音频选择小时段. 已发布的段不再追加, 同一小时可另开 `_001.opus` 等续段. 文件名按 UTC+8 生成, 与手机当地时间可能不同.
- 单击开始标记后, 速记副本与小时录音共享编码输出. 从速记文件头写入成功起算, 60 秒内手动结束且封存成功时优先同步速记. 超时后尝试删除副本, 小时录音继续. V2 用于确认配对或隐藏设备号的单击不切换标记.
- 空小时通告是带 Opus 头的文件, `duration_ms=0`, 仍需传输和确认. 缺件不能判为静音, 有通告也不能排除语音门控误判或间歇采样漏录.

### 写入和恢复

- 新建录音先写 `.opus.wip` 标记, 标记仍在时不能发送或自动回收. 小时录音在 `.wip` 和 `.start` 间交替保存音频长度, CRC 和时间映射等进度. 正常封段时须同步并关闭音频, 写好正式 `.start` 和 `.crc`, 移除 `.wip` 后才可发送.
- 异常中断后先用写入该段的固件或兼容新版冷启动, 留出空闲时间复核, 再主动同步. 恢复带 `.wip` 的录音时, 进度记录, 文件名, 时段, 长度和音频 CRC 须相符, Ogg 页须完整.
- 校验不符或读写结果不明时保留待查. 不要手工删除 `.wip` 来强行发送. 回退旧固件前先核对已同步录音.

### 同步和空间回收

- 主动同步会尝试封存有音频的当前小时段, 没有新声音也会查找旧件. 扫描排除在写的小时段和速记副本. 优先文件和主动批次不受此限制, `file_spans` 按 BLE 通知可用容量分片.
- 批次请求的 `draining` 只表示已受理. 仅当完整扫描确认没有待传文件且本批未因写入退避跳过封段时, `sync_now_done` 才返回 `ok`. `files` 只计收到手机 `done` 且成功写入 `ACKED.txt` 的文件.
- 连续 120 秒无确认进展会暂时跳过该文件, 不因此删除. 满 3 份后暂停扫描, 录音标记仍可重试. 用新请求号发起 `sync_now` 可解除停滞限制.
- 空间低于 24 MiB 时先回收已确认件, 仍不足才回收未确认件. 回收会避开正在写入, 恢复读取, 传输或等待确认的文件. 尚未传到手机的旧段也可能被删除.

### 手动清空设备录音

- 手动清空包括尚未确认同步的录音及未完成的录音文件. 先用 `storage_info` 预查总段数, 未确认段数和总字节数. 用户确认后, `storage_clear` 须在同一连接代次带回原请求号和这三项值.
- 暂停采集, 排空缓冲并封段后复核清单. 只允许预查时正在写入的同一段增长. 清单不全或同名换段都不执行清空. 清理完成且采集已恢复才返回 `ok`.

### 显示和升级

- 已绑定的 V2 在存储就绪后, 从首次检测到断连或当前连接未认证起计时; 状态持续 10 秒才请求显示 `W`, 重连后须通过认证才请求清除. OTA 期间保持原提示, 尚未触发的告警在 OTA 结束后重新计时.
- V2 的 `W` 和不带二维码的普通设备号可局刷. 二维码和兼容旧客户端的六位配对码画在底图上, 切换二维码画面时可能触发整刷. 刷新受限或失败时实屏可能保留旧画面.
- BLE OTA 下载期间暂停录音文件同步, 仍可录音. 安装前等待显示空闲并封存录音. 重启后由手机重连并核对固件版本. BLE OTA 只更新对应板型的 HCPU 主镜像, 不替换串口 DFU.
- 定时开关机使用单独保存的配置和一次 RTC 唤醒, 详见[当地时间说明](docs/phone-local-time.md). 两板插电时也能定时关机.

## 构建

在仓库根目录执行:

```bash
make build
```

脚本会自动下载并准备以下依赖到缓存目录 (由 `FW_DEPS` 覆盖, 默认位于用户缓存目录下的 `micband-firmware-15.50`): uv, Python 3.13, [SiFli SDK 固定提交 `72f76763`](https://github.com/OpenSiFli/SiFli-SDK/tree/72f76763bc4176b54d054b6acd84a558aa7ee7f3), 对应子模块, GNU Arm GCC 14.2.1, SCons 和本板 SDK 补丁. 产物输出到 `dist/`.

其他目标:

```bash
make dev           # 只准备 SDK, 补丁和工具链, 不编译
make firmware-v1   # 只编译 V1 1.15.50
make firmware-v2   # 只编译 V2 2.15.50
make rebuild       # 清理后重新编译
make clean         # 删除 dist 和构建工作目录, 保留依赖缓存
```

Windows 使用 PowerShell 7 (`pwsh`), `tar` 和 `git`; Linux/macOS 使用 bash, `tar`, `curl` 或 `wget`, 以及 `git` 或 `patch`. 根目录的 `build.cmd` 和 `build.command` 是双击一键构建入口.

两板各自从固定 SDK 提交和对应子模块开始, 只应用上表中本板的完整补丁. 更新补丁时不要在旧补丁上叠加. 补丁还包含 FAT32/DFU 相关文件系统修正: `f_getfree` 扫描失败不会缓存或回写部分计数, 短写只补未写部分; 历史 `FSInfo` 余量错误不会自动修正. 板级安装脚本将 `third_party/sifli_external/FlashDB` 安装到 SDK `external/`, 并更新外部库的 Kconfig/SCons 入口; Opus 1.4 由固定 SDK 提交自带 (`external/opus-1.4`), 本包不重复携带. 建议使用纯 ASCII 路径.

手动构建时, 将对应 `sdk/sifli-dayotag-v*.patch` 应用到同一 SDK 提交, 运行 `scripts/install_custom_board.py` (或 Windows 的 `.ps1`), 加载 SDK 的 export 环境; V1 额外运行 `scripts/check_panel_config.py --panel jdi`, 然后在 `project/` 执行 `scons --board=<board> --board_search_path=../boards`. 产物位于 `project/build_<board>_hcpu/`. 默认串口下载清单 `ImgBurnList.ini` 使用构建目录内现编的 `dfu/dfu.bin`; 发布前须按实际下载清单核对文件来源和 SHA-256.

## 回归

第三方组件及对应许可和声明见 [THIRD-PARTY-NOTICES](THIRD-PARTY-NOTICES.txt). 分发固件二进制时必须随附该文件.

主机测试从 `firmware/ziyan` 执行, 需要 Python 3, Node.js 和支持 ASan/UBSan 的 C/C++ 编译器. 请先将 `TMPDIR` 指向可写的临时目录. 主机回归不能代替两板硬件验证(慢卡, 掉电恢复和低电收尾).

```bash
sh scripts/run_policy_tests.sh
# 写入与小时分段测试默认测 V1. 加 --v2 或预定义 MICBAND_HW_V2 可测 V2 行为.
python3 tests/test_record_write.py --v2
python3 tests/test_recording_hour.py --v2
sh tests/run_wallpaper_store_host.sh
node tests/run_buzzer_host.mjs
python3 scripts/test_serial_runtime.py
python3 tests/test_buzzer_production.py
python3 tests/test_epd_adaptive_id_size.py
python3 tests/test_epd_fast_ui_masks.py
python3 tests/test_epd_fast_wave.py
cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer \
  tests/test_epd_status_patch.c src/micband_epd_status_patch.c \
  -o "${TMPDIR:?}/test_epd_status_patch" && "$TMPDIR/test_epd_status_patch"
```

将 `sdk_v1` 和 `sdk_v2` 分别设为已打好对应补丁的两板 SDK 根目录, 可运行 `sh scripts/run_policy_tests.sh "$sdk_v1" "$sdk_v2"` 额外测试 FAT32 内存卷. 也可单独运行文件系统和 OTA 元数据测试:

```bash
python3 tests/test_fatfs_space.py "$sdk_dir"
python3 tests/test_ota_metadata_production.py "$sdk_dir"
```

## 串口工具

Windows 可使用 `scripts/flash.ps1`: 传入 `-SifliSdk` 或设置 `SIFLI_SDK`, 脚本读取对应板型的构建目录并通过 SDK 的 `ImgDownUart` 写入, 输出 `FINAL_PASS` 或失败信息. 正式固件刷机请使用已发布的对应板型串口包.
