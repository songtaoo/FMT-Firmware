# Droneer X6 使用手册（审核稿）

适用于 Droneer X6 主控、兼容 PX4IO 引导器的 F103 小板，以及 Windows 11 + WSL2 Ubuntu 22.04 开发环境。默认目标是 **X 型四旋翼、CF INS 互补滤波、自动检查并按需更新 FMTIO**。以下步骤以 F450、SBUS 接收机和普通 PWM 电调为例。


| 你的情况 | 从哪里开始 |
|---|---|
| 第一次拿到源码 | 第 1、2 节，编译默认固件 |
| 飞控原来运行 PX4 | 第 3 节，优先用 QGC 自定义固件 |
| 飞控已经运行 FMT，QGC 再刷失败 | 第 3 节，直接等引导器或用 USB DFU |
| 已经刷好，准备装机 | 第 4～7 节，确认 IO、配置、校准和动力输出 |

## 1. 获取源码与准备工具

### 1.1 在 WSL 中操作

使用包含本次适配的仓库和分支。请在 Linux 文件系统中检出，保留符号链接。以下第一条命令中的地址和分支需要换成团队实际值，已有仓库可从 `cd` 开始。

```bash
git clone --recurse-submodules -b <适配分支> <团队仓库地址> ~/FMT-Firmware
cd ~/FMT-Firmware
git submodule sync --recursive
git submodule update --init --recursive
git submodule status --recursive
git rev-parse HEAD
git status --short
```

子模块状态行首的 `-` 表示还未初始化，`+` 表示版本与主仓库记录不一致。若 WSL 无法联网，可在能访问仓库的环境同步子模块后再迁移，保留隐藏文件和链接。不要只复制单个板级目录。X6 复用 `target/pixhawk/fmu-v6c` 的芯片库和 USB 库，同时依赖 `target/pixhawk/fmt-io`、`rtos/rt-thread` 和 `docs/X6/build.sh`。

```bash
sudo apt update
sudo apt install -y git build-essential python3 scons gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib
python3 --version
scons --version
arm-none-eabi-gcc --version
test -f rtos/rt-thread/tools/building.py && echo "RT-Thread OK"
test -f target/droneer/x6/board/io_auto.c && echo "Droneer X6 OK"
```

本机参考环境为 Python 3.10、SCons 4.0.1、Arm GCC 10.3.1。编译已有代码无需 MATLAB、FMT-Model 或另一个 PX4 仓库。只有修改 Simulink 算法才需要重新生成对应的 C 代码。用 Windows 资源管理器打开当前 WSL 目录可以执行 `explorer.exe .`。

### 1.2 关键文件

| 文件或目录 | 用途 |
|---|---|
| [SConstruct](../../target/droneer/x6/SConstruct) 和 [config/model.py](../../target/droneer/x6/config/model.py) | 选择平台、机型、估计器和 IO 构建方式 |
| [board/board.c](../../target/droneer/x6/board/board.c) | 板级初始化、设备和诊断 |
| [board/default_config.h](../../target/droneer/x6/board/default_config.h) | 实际使用的串口、模式开关、PWM 及输出映射 |
| [board/io_auto.c](../../target/droneer/x6/board/io_auto.c) | F103 识别、更新与校验 |
| [FMTIO 工程](../../target/pixhawk/fmt-io/project/) | F103 应用源码 |
| [多旋翼控制器](../../src/model/control/mc_controller/lib/Controller.c) | 控制算法、不同机架的混控 |
| [构建脚本](build.sh) | 构建、打包及校验 |

## 2. 编译与选择机型

### 2.1 常用命令

在 WSL 的仓库根目录运行。一般只需第一条构建命令。各目标共用中间目录，请依次执行。

```bash
cd ~/FMT-Firmware
bash docs/X6/build.sh droneer
# 可选，检查默认包中的 IO 镜像，并模拟 15 种 IO 交互场景
python3 docs/X6/test_autoio.py
# 可选，同一机架切换为 ECL EKF
bash docs/X6/build.sh droneer-ecl
# 可选，第二个参数是机架编号。例如十字四旋翼
bash docs/X6/build.sh droneer 2
# 可选，X 六旋翼搭配 ECL
bash docs/X6/build.sh droneer-ecl 4
```

脚本先编译 F103 偏移应用，生成镜像头文件，再编译 FMU，最后校验板号、镜像长度、初始栈地址、复位入口及解压结果。看到 `verified 5801` 和本次输出路径后再取文件。若编译中途失败，目录可能仍有上次的旧包。

| 参数 | 选择 | 使用建议 |
|---|---|---|
| `droneer` | `cf_ins` 互补滤波 | 当前实板联调基础。F450 自稳先用此版 |
| `droneer-ecl` | `px4_ecl` 扩展卡尔曼滤波 | 同样内嵌 IO。需另验传感器输入、估计器健康和无 GPS 表现。切换后不会自动获得完整 PX4 功能或双 IMU 故障切换 |
| 机架编号 | 默认 1 | 改动会改变控制分配，必须重新编译、烧录并复核各电机 |

| 编号 | 多旋翼机架 | 编号 | 多旋翼机架 |
|---|---|---|---|
| 1 | X 四旋翼 | 2 | 十字四旋翼 |
| 3 | 同轴四旋翼 X（模型名 Coxial_Quadcopter_x） | 4 | X 六旋翼 |
| 5 | 十字六旋翼 | 6 | 同轴六旋翼 X（模型名 Coxial_Hexacopter_x） |
| 7 | X 八旋翼 | 8 | 十字八旋翼 |

以上来自控制器的编译分支。编号存在只说明有对应算法，未逐一验证物理输出。机型、机架和估计器在编译时确定，不能通过 QGC 的 PX4 机架菜单切换。

### 2.2 直接使用 SCons

需要调试源码或只取裸镜像时使用。直接调用 SCons 不会刷新已有的 `.px4` 文件。

```bash
export RTT_EXEC_PATH="$(dirname "$(command -v arm-none-eabi-gcc)")"
scons -C target/droneer/x6 -j8 --vehicle=Multicopter --airframe=1 --ins=cf_ins
scons -C target/droneer/x6 -j8 --vehicle=Multicopter --airframe=1 --ins=px4_ecl
```

`--vehicle` 另有 `Fixwing`（固定翼，注意拼写）、`VTOL`（垂直起降）、`Boat`、`Car` 和 `Template` 模型分支。例如 `scons -C target/droneer/x6 -j8 --vehicle=Fixwing --airframe=1`。这些分支尚未完成本板的舵面、控制分配和安全验证。显式 `--ins` 仅支持非 HIL 多旋翼。当前自动嵌入 IO 仅用于实机多旋翼。其他机型与仿真可能共用默认文件名，切换后务必重新执行所需的实机打包命令。

### 2.3 选择烧录文件

输出目录为 `target/droneer/x6/build/`。默认文件名为 `fmt_droneer-x6`，ECL 版追加 `-ecl`，非默认机架追加 `-af编号`，例如 `fmt_droneer-x6-af4-ecl.px4`。

| 扩展名 | 用法 |
|---|---|
| `.px4` | QGC 或 PX4 上传器识别的封装包，内部应用是 FMT |
| `.bin` | STM32CubeProgrammer 写入 FMU 应用区的裸镜像 |
| `.elf`、`.map` | 调试符号和内存布局，正常升级不用再烧一次 |

如需从 Windows 选择文件，可在 WSL 中执行 `explorer.exe target/droneer/x6/build`，将本次生成的文件复制到本地短路径。勿选历史归档。

## 3. 烧录 FMU 主控

**烧录前拆桨、断开动力电池、电调及舵机供电，只留 USB。** 备份主控固件、参数和 SD 卡。首次启动可能自动改写 F103 应用，FMU 备份不包含小板程序。确认板号为 **5801**，且现有引导器按 **128 KiB** 预留应用偏移。5803、CUAV V6X 或引导布局不明时停下核对。禁止强刷。

| 对象 | 起始地址 | 何时使用 |
|---|---|---|
| FMU 的 Droneer X6 PX4 Bootloader | `0x08000000` | 空板或修复引导器，需要另备匹配的引导器 BIN |
| FMU 的 FMT 应用 | `0x08020000` | 使用 CubeProgrammer 写本工程的主控 BIN |
| F103 的 FMTIO 偏移应用 | `0x08001000` | 另一颗芯片，由兼容的小板引导器更新 |

### 方式 A · 当前运行 PX4，使用 QGroundControl

这条流程在本项目从 PX4 切换至 FMT 时使用过。正常保留原有匹配的 PX4 Bootloader，已有引导器无需再烧一次。

1. 拔掉 USB，关闭占用端口的软件。打开 QGC → Vehicle Configuration → Firmware。
2. 按界面提示接入 USB，**不按主板 BOOT**，让 QGC 捕获短暂出现的 PX4 Bootloader。
3. 识别成功后进入高级选项，选择 Custom firmware file，选本次生成的 `fmt_droneer-x6.px4` 或对应机型的包。不要选在线 PX4 固件。
4. 等待写入、校验、重启完成。核对启动信息和 IO 状态后再接外设。识别出的板号与包不一致时停止。

### 方式 B · 当前运行 FMT，使用 PX4 上传器

本项目在已经运行 FMT 的板子上再次用 QGC Daily 升级时，优先使用本方式或方式 C，无需格式化 SD 卡。

1. 完全退出 QGC 和 CubeProgrammer，拔掉飞控。记录重新插入时短暂出现的引导器端口。
2. 本方式额外需要 Windows Python、pyserial 和 PX4 仓库的 `Tools/px_uploader.py`。将固件包复制到 `C:\FMTBuild` 后，在 Windows PowerShell 中运行以下示例，按实际修改端口和路径。

```powershell
py -m pip install pyserial
$uploader = '\\wsl.localhost\Ubuntu-22.04-bak\home\zhimukeji\PX4-Autopilot\Tools\px_uploader.py'
py $uploader --port COM14 C:\FMTBuild\fmt_droneer-x6.px4
```

3. 上传器等待时接入 USB，不按 BOOT。确认识别到目标引导器和板号，等待擦写、校验、重启完成。若一直未找到引导器，检查端口和占用，或改用 DFU。不要加 `--force`。

### 方式 C · STM32CubeProgrammer 通过 USB DFU 直接写入

1. 关闭其他串口工具，拔 USB。按住主控 BOOT 接入 USB 后松开，右上选择 **USB**，刷新并 Connect。确认是目标 STM32H7 主控和预期 Flash 容量。
2. 若主板已有匹配引导器，直接进入下一步。仅空板或引导器确认损坏时，先将专用的 Droneer X6 PX4 Bootloader BIN 写入 `0x08000000` 并校验。构建脚本没有生成这个引导器。
3. 在 Erasing & Programming 选择 **FMU 的 `fmt_droneer-x6.bin`**，Start address 填 **`0x08020000`**。勾选 Verify programming，保留自动扇区擦除，不勾 Skip flash erase、Full chip erase 或 Run after programming，不修改 Option Bytes。
4. 点击 Start Programming，等到 `Download verified successfully`。只有 Download complete 或 Data read successfully 不能代表写入校验成功。
5. Disconnect，拔 USB，不按 BOOT 重新上电。引导器仍在原位，正常进入 FMT。校验失败则保留日志并停止，不要尝试换地址覆盖引导区。

操作界面参考 [QGC 固件加载说明](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/setup_view/firmware.html) 和 [STM32CubeProgrammer 手册](https://www.st.com/resource/en/user_manual/dm00403500-stm32cubeprogrammer-stmicroelectronics.pdf)。板号、偏移和文件名以本工程为准。

## 4. 首次启动、F103 和存储

1. 断电插入 FAT32 卡，根目录准备 `sys` 和 `log` 文件夹，普通 USB 上电。首次 IO 更新期间保持供电。
2. 进入 QGC → Analyze Tools → MAVLink Console，回车确认有 FMT 的 `msh` 提示符。若界面无入口，可用 FMU 调试串口，3.3 V TTL、57600、8N1，TX/RX 交叉、GND 共地，USB 供电时不接转换器电源脚。
3. 在 **FMT 控制台**运行以下命令。不要在 WSL 终端执行。

```text
x6_diag
mcn list
ls /sys
ls /log
param list CALIB
param list CONTROL
param list -c
```

检查 SD 初始化、读取及 FAT 挂载，确认 IMU、磁罗盘和预期气压计有实际数据更新。设备注册成功只完成了第一步。CF INS 不能据两颗 IMU 都有数据就认定已具备自动切换能力。

### 4.1 F103 是否还要单独刷

默认实机多旋翼包已包含 FMTIO。主控启动时识别已有应用或兼容引导器，检查安全状态和 CRC。支持的 IO 引导器板号为 10，版本 3～5，应用容量 61440 字节。它与 FMU 的 5801 是两个编号。

| `x6_diag` 中 AutoIO 的结果 | 处理 |
|---|---|
| `updated and verified` | 已更新并校验，重启再查一次 |
| `already current` | 已匹配，无需另刷 |
| `unknown IO application, skipped` 或 `incompatible BL, skipped` | 未识别或布局不符，停下核对小板 |
| `IO outputs not safe, skipped` | 断开负载，检查安全状态 |
| 找不到引导器、写入失败或校验失败 | 不继续动力测试，排查供电、板间串口与引导器 |

只在排查小板时单独构建。输出位于 `target/pixhawk/fmt-io/project/build/`。

```bash
bash docs/X6/build.sh io-offset
bash docs/X6/build.sh io-swd
```

前者是保留 F103 引导器的 `fmt_io_droneer_x6.bin`。后者为 `fmt_io_droneer_x6_swd_08000000.bin`，仅供单独连接 F103 的 SWD 恢复。写入 F103 的 `0x08000000` 会覆盖小板引导器，后续自动升级路径可能失效。正常装机不用它。两者都不能写入 FMU。

### 4.2 SD 卡与参数持久化

本板的 `bsp_post_initialize()` 直接解析内置 `default_conf`。**把 `sysconfig.toml` 放进 SD 卡不会切换本板的输出映射。** `config/sysconfig.toml` 可供对照，修改内置映射后要重新编译。实机参数默认保存到 `/sys/param.xml`，日志目录为 `/log`。空目录不能单独证明日志故障。

```text
param list -a
param save /sys/before01.xml
param get CONTROL MC_ROLL_P
param get SYSTEM TIMEZONE_OFT
```

备份文件每次换新名字。以下示例只演示修改时区，已配置好可以跳过。每次修改后都要重新上电回读，确认参数确实保存。

```text
param set SYSTEM TIMEZONE_OFT 8
param get SYSTEM TIMEZONE_OFT
param save
```

断电重启，再执行 `param get SYSTEM TIMEZONE_OFT`。确需回退时，核对备份与板型、机型及版本匹配后执行 `param load /sys/before01.xml`，确认后再 `param save`。QGC 部分 PX4 参数为兼容项，优先核对 FMT 原生组名和实际读数。

## 5. 遥控器、姿态和校准

先拆桨、断开动力。已在同一块板完成校准的项目，先重启回读和检查方向。换板、换接收机、换安装方向或发现偏差时重新校准。

1. 飞控箭头朝机头，机身水平固定。接收机 SBUS 输出接本板对应的 RC IN，按接收机规格供电并共地。确认 FMTIO 在线、接收机已对频且通道持续更新。
2. 需要重新校准遥控时，在 FMT 控制台执行 `calib rc`，按提示完成各通道行程和中位采集，再执行 `param save`。重启复核通道，关注回中、方向和端点。
3. 需要传感器校准时，在可用的地面站校准界面依次完成静置陀螺仪、六面加速度计、远离磁干扰的磁罗盘和水平校准。等待每项成功反馈。若 QGC Daily 只显示标题，换用已验证可用的校准客户端；绿色状态点不足以证明成功。固件使用 MAVLink `MAV_CMD_PREFLIGHT_CALIBRATION`，控制台没有 `calib gyro` 这类命令。
4. 在实际安装位置检查水平静置、左右轻倾、抬头低头和转向，姿态应连续、方向正确，轻微倾斜不能跳到 ±180°。核对 `param list CALIB`，保存并重启复查。主传感器校准不能替代第二颗 IMU 的独立检查。

| 输入 | 内置功能 | 验收 |
|---|---|---|
| CH1、CH2、CH3、CH4 | 横滚、俯仰、油门、偏航 | 单独打杆，对应轴变化，油门最低正确 |
| CH5 1000～1300 | 定点 | 无有效定位时不使用 |
| CH5 1400～1600 | 定高 | 高度估计验证前不使用 |
| CH5 1700～2000 | Stabilize 自稳 | 本次使用，核对实际模式回报，避开档位空隙 |
| CH6 1800～2000 | 触发上锁事件 | 先在无桨条件下确认能上锁，退出高位后不意外解锁 |

自稳模式下由操作者控制油门与高度。未接 GPS 时不依赖定点、任务或返航。不要直接照搬 PX4 的模式名称和开关位置。

### 5.1 遥控器解锁与上锁（关锁）

按默认 X 四旋翼、自稳模式、美式手（Mode 2）说明。其他手型按油门和偏航功能操作。**首次验证拆掉全部螺旋桨，断开电调动力，只用 USB 观察 FMT 状态。**

| 步骤 | 遥控器操作 | 应确认的状态 |
|---|---|---|
| 1 · 准备 | CH5 切自稳，CH6 退出高位，油门最低，其他杆回中 | Disarm，已上锁 |
| 2 · 预解锁 | 左杆右下角，即最低油门、偏航最右，保持约 2 秒 | Standby，待机 |
| 3 · 解锁 | 保持最低油门，先让偏航回中。待机期间再缓慢抬油门 | Arm，电机可能立即转动 |
| 4 · 上锁 | 无桨测试结束或确认落地后，油门最低，将 CH6 从区间外拨入 1800～2000 | Disarm，确认全部电机停转后断动力 |

只想取消待机时，在 Standby 保持最低油门、偏航最左约 2 秒，或保持低油门等待约 10 秒超时。**已经进入 Arm 后不要依赖左下角停机。** 自稳模式下连续约 2 秒被判定在地面，也可能自动上锁。以 FMT 日志中的 `[Status] Disarm` 和实际停转为准。

自稳模式进入 Arm 的油门阈值为归一化值大于 `-0.7`，约为从最低点起 15% 的行程。该数值不代表安全怠速。若未进入 Standby，检查模式、CH3 和 CH4 的端点及方向、估计器状态和错误提示，切勿通过加大油门尝试解锁。

**CH6 只在进入高位时发一次上锁命令。** 持续留在高位不能禁止下一次解锁。再次触发需先退出高位再拨入。空中误拨可能直接停机，请使用防误触开关。

### 5.2 用辅助通道控制上锁

默认已有 CH6 上锁。只想换遥控器上的物理开关时，在发射机通道分配中把新开关绑定到 CH6，取消原开关的混控，核实低位退出、高位进入触发区间即可，无需刷机。

如果 CH6 已占用，可将上锁功能改到空闲的 CH7。先确认接收机实际输出 CH7，再在 `target/droneer/x6/board/default_config.h` 找到下列配置，**只把原来的 channel = 6 改成 channel = 7**，保留行末的换行转义。

```text
[[pilot-cmd.command]]\n
type = 1\n
cmd = 1002\n
channel = 7\n
range = [1800,2000]\n
```

这是替换示例，当前固件仍使用 CH6。按第 2、3 节重新编译和烧录后，按第 5.1 节用 CH7 代替 CH6，检查旧通道不再触发，新通道只在进入高位时触发。断电重启后重复验证。

新增独立功能可追加命令映射，前提是 FMS 已实现对应命令。遥控器 CH7 是输入，AUX7 是物理输出，两者不会自动直通。当前没有启用辅助开关解锁。若需要一个开关同时负责解锁和持续锁止，还要处理开机开关位置、最低油门、失联恢复和防误解锁，不能只修改命令编号。

## 6. 电机接线和无桨检查

### 6.1 默认映射

| 接口 | 信号来源 | 当前用途 |
|---|---|---|
| AUX1～AUX4 | FMU 直接输出，400 Hz PWM | X 四旋翼控制器的输出 1～4 |
| AUX5～AUX8 | FMU 直接输出，同组频率 | 取决于机架和控制分配 |
| MAIN1～MAIN8 | F103，50 Hz PWM | 已注册，默认无电机映射。此前 MAIN1 舵机测试使用此路径 |

查看 `board/default_config.h` 中的 `[[actuator.mappings]]`。当前 `from = "control_out"`、`to = "aux_out"`，`chan-map` 第一行是控制器通道，第二行是对应物理输出，默认按 1～8 顺序。若交换物理接口，修改第二行并重新编译，逐路复核。不要仅改 QGC 的 PX4 电机参数。F103 的通信超时保护不覆盖 AUX。

### 6.2 逐路验收

1. **四只桨全部拆下**，固定机架，拔掉测试舵机。确认电调支持普通 PWM 和 400 Hz，确认信号地、信号线、电源极性。多路 BEC 输出不要未经核对直接并联。
2. 先只用 USB 检查模式、油门最低、上锁状态和输出。再通过示波器或逻辑分析仪确认 AUX 各路频率、脉宽、上电和上锁时行为。电调需要油门行程校准时按其厂家流程操作。
3. 断电接线，确保能随时切断动力。无桨逐路确认输出编号、实际机臂位置及旋向。可用已验证的单通道输出工具并核对波形；不能可靠分辨通道时停止。**下表是验收记录，位置和旋向尚未实板确认。** 按本机架控制分配复核，不能直接套用 PX4 或 APM 电机图。
4. 无桨验证解锁、怠速、一致起转、低油门响应和上锁停转。检查机体倾斜时控制修正是否抵消倾斜。任意电机误转、顺序不明、补偿方向错误或上锁不停转都要断电排查。

| 控制输出 | 接口 | 实际位置（机头向前） | 旋向（俯视） | 上锁停转 |
|---|---|---|---|---|
| 1 | AUX1 | 待填 | 待填 | □ |
| 2 | AUX2 | 待填 | 待填 | □ |
| 3 | AUX3 | 待填 | 待填 | □ |
| 4 | AUX4 | 待填 | 待填 | □ |

## 7. 装桨前放行清单

本阶段保留默认 PID，暂不接 GPS。

- [ ] 核对板号、固件文件、机架编号、INS 类型和 IO 状态，记录源码提交及工作区改动。
- [ ] 使用实际装机供电冷启动，拔掉 USB 后也能稳定启动，无重启、欠压和传感器异常。
- [ ] SD 卡可写，校准值断电后保留，测试日志能够生成并读回。
- [ ] 遥控方向、模式、油门最低、解锁和上锁均验证，姿态与实际机体方向一致。
- [ ] 四路编号、位置、旋向、输出范围和姿态补偿方向均确认，上锁后电机停止。
- [ ] 无桨验证遥控失联、地面站断开及恢复后的实际动作，确认无 GPS 时不会依赖不可用的返航功能，恢复连接不会自行解锁。
- [ ] 电池监测与低电量处置已落实。未接入或未校准电源模块时不能依赖地面站电压和低电量保护。
- [ ] 检查机架紧固、重心、线束、桨型与旋向。默认 PID 尚未在这架 F450 上验证，完成风险评估后再安排受控试飞。

保留构建命令、固件 SHA-256、参数快照和测试记录。以下命令可用于归档默认包的身份信息。

```bash
git rev-parse HEAD
git status --short
sha256sum target/droneer/x6/build/fmt_droneer-x6.{bin,px4}
```
