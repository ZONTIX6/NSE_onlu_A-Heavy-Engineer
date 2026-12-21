# J-Link 烧录与调试

当前工程已经配置本机实际存在的程序路径：

- ARM GCC / GDB：`D:/Compilers/arm-none-eabi/xpack-arm-none-eabi-gcc-15.2.1-1.1/bin`
- J-Link：`D:/Program Files/SEGGER/JLink_V948`
- SEGGER 设备名称：`STM32F427II`（MCU 完整型号为 STM32F427IIH，SEGGER 设备列表不使用封装后缀 H）。

这些路径只适用于本机；换电脑后修改 `.vscode/settings.json`、`launch.json`、`tasks.json`。

## 使用方式

调试：VS Code“运行和调试”选择 **Debug-Jlink**，按 F5。
会先编译，再烧录并停在 `main`；点击继续运行才执行后续初始化。
若仍显示旧路径，执行命令 `Developer: Reload Window` 后重试。

仅烧录：命令面板执行 **Tasks: Run Task → download jlink**。
这个任务会先编译，再调用 J-Link Commander，通过 `jlink_download.jlink` 下载 HEX，
逐字节校验 BIN，复位并运行。此任务不依赖 GDB 或 J-Flash 工程文件。

两个入口均使用 SWD、1000kHz，并指定绝对可执行文件路径，避免依赖 VS Code 启动时的 PATH。
新的 `download jlink` 任务替代旧任务里的 `mingw32-make download_jlink` 命令，
直接在命令行调用旧 Makefile 的 `download_jlink` 目标仍属于原 J-Flash 流程。

## 本次实测与剩余连接问题

GDB 可以运行并读取当前 ELF，三个 VS Code JSON 配置可解析，固件编译通过。
J-Link Commander 检测到 USB 探针，S/N 为 20090928、VTref 为 3.300V。

SWD 连接 STM32F427II 时，出现以下错误：

```text
DAP initialized successfully.
Timeout while waiting for CPU to halt.
Connecting to CPU via connect under reset failed.
```

1000kHz、100kHz 和自动复位连接均未成功，因此本次没有完成烧录。
这与原先 GDB 可执行文件找不到是两个阶段的问题，不能把配置修复当作烧录成功。
详细日志在 `build/jlink_connect.log`。

进一步绕过设备初始化脚本，曾直接通过 SWD 读取到以下寄存器：

- SWD-DP ID：`0x2BA01477`。
- Cortex-M4 CPUID：`0x410FC241`。
- STM32 DBGMCU_IDCODE：`0x20036419`。
- DHCSR 的先前读数为 `0x02010000` 或 `0x02010001`；后续复位上电后，DP ID 读取失败。此前读取采用的命令不足以判定 MCU 是否持续处于复位。

先前读到 SWD-DP ID 表明当时 SWD 信号短暂可用；后来同一 DP ID 也无法读取，说明 SWD 通信目前不稳定。不能仅据此断言 CPU 持续处于复位。
寄存器检测日志为 `build/jlink_cpu_registers.log` 和 `build/jlink_reset_probe.log`。
收到最新 GDB Server 日志后，以 100kHz 再次只读 `SWDReadDP 0`，仍然返回 `ERROR`；记录在 `build/jlink_user_error_probe.log`。失败发生在 J-Link 初始化 SWD target 时，尚未进入 GDB 加载 ELF 或下载固件阶段。
OpenOCD 交叉检测因现有驱动返回 `LIBUSB_ERROR_NOT_SUPPORTED` 未能访问探针，没有更换 USB 驱动。

A 板四针 SWD 接口只引出 `GND`、`3V3/VTref`、`SWCLK`、`SWDIO`，四线调试线不带 `NRST`；不需要寻找或拔掉一根并不存在的 NRST 线。
A 板靠近 MCU 的红灯是用户 LED，不是电源指示灯；单独亮红灯不能判断主电源或 MCU 工作状态。当前工程将 `LED_R` 映射为 PE11，并在 GPIO 初始化时拉低；如果实物板的 LED 确实接在此脚，启动后红灯亮属于软件输出状态。

请核对：

1. 确认 A 板由 XT30/BAT 主电源接口连接官方电池供电；这与 VTref 不同。
2. 按板上的 SWD 丝印逐针核对四根线：`GND` 对 `GND`、`3V3` 对 `VTref`、`CLK` 对 `SWCLK`、`DIO` 对 `SWDIO`。不要根据线色或插头方向猜线序。
3. 板子断电后检查四针插头是否完整插入、方向是否按板上丝印；上电后再以低速读取 SWD-DP ID。
4. 如果 SWD-DP ID 恢复可读，再启动 GDB Server 验证 CPU halt 和烧录；手动按开发板复位键不能替代 NRST 线。

没有执行全片擦除、读保护解除、选项字节修改或探针固件升级。
