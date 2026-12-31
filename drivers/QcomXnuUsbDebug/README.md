# QcomXnuUsbDebug

QcomXnuUsbDebug 为高通 ARM64 平台的 XNU 提供 USB 日志、Mac 双向控制、正常重启请求和按需截图。日志通过 DWC3 CDC ACM 传给主机，启动 Android 或挂载根文件系统之前也可使用，无需 ADB。

当前后端使用固件已准备好的 SM8550 USB 状态，内核补丁对应 Darwin22 / XNU 8796.141.3。适配其他 SoC 时需要核对寄存器布局与板级交接；更换 XNU 版本则需要单独维护补丁。该独立模块尚待完整内核链接和实机验收，活动设备仍使用原实现。

| 入口 | 用途 |
| --- | --- |
| [源码目录与架构](docs/architecture.md) | 文件职责、控制器交接、DMA 和输出路径 |
| [完整接入步骤](docs/integration.md) | 准备内核、检查/应用补丁、构建链接、启用、采集及回退 |
| [职责和支持边界](docs/boundaries.md) | SoC / 设备 / XNU / 主机 / 显示驱动分工及限制 |
| [双向控制与截图](docs/control-and-screenshot.md) | 命令、协议、显示 provider、PNG 与错误处理 |
| [使用和验收](docs/usage-and-validation.md) | 主机操作、检查命令、成功标准与排障 |
| [平台配置](soc/Sm8550.h) | MMIO、时钟、SID、IOVA、USB 标识及复位能力 |
| [公共 API](include/QcomXnuUsbDebug.h) | 初始化、写入、轮询、panic、状态与控制接口 |
| [补丁集](patches/darwin22) | 控制台 tee 与正常线程轮询；只调用通用 API |
| [其他 SoC 适配](docs/porting-other-socs.md) | agent 读取顺序、适配步骤和已遇到的问题 |
| [测试](docs/usage-and-validation.md) | 测试源码、检查入口与运行条件 |
| [来源记录](docs/sources-and-evidence.md) | 提取前原件身份、许可证及历史证据 |

```c
#include <QcomXnuUsbDebug.h>
/* 启动 CPU，在 arm_vm_init / ExitBootServices 之后；独占控制器。 */
qcom_usb_debug_init();
qcom_usb_debug_write("hello XNU\n", 10);
qcom_usb_debug_poll(); /* 定期调用，或应用随附 worker 补丁。 */
```

编译开关 `XNU_QCOM_USB_DEBUG=1`，运行启用参数 `qcom-usb-debug=1`；双向控制另加 `qcom-usb-ctl=1`。应用控制台补丁后自动捕获 `printf/IOLog/kprintf/panic`。默认 USB serial 为 `QcomXnuUsbDebug`，默认采集结束标记为 `QCOM PANIC END`。

主机在采集器已连接并启用 `--control-socket` 后使用：

```sh
python3 scripts/xnu_usb_control.py --socket <capture>/usb-control.sock status
python3 scripts/xnu_usb_control.py --socket <capture>/usb-control.sock reboot
python3 scripts/screenshot.py --socket <capture>/usb-control.sock --output <new-image>.png
```

以上脚本路径相对模块根目录；尖括号参数需替换为实际路径。截图仅在显示驱动已注册 provider 或固定 CPU 扫描映射时可用，默认不自动读任何显存地址。

启用前，固件需要完成 USB 供电、时钟和 PHY 初始化。模块按单例轮询运行，使用有限的静态缓冲区；断连和深度休眠的支持范围见边界文档。控制协议限于文档列出的命令，不提供 GDB/KDP、远程 shell 或任意内存访问。

驱动独立维护，设备通过 `drivers/QcomXnuUsbDebug` 子模块引用，远程仓库使用 `unixnu` topic。设备维护者负责 catalog、锁定提交和归档接入。当前代码尚未接入活动设备；原始采集证据保留在来源工作区。

## UXBK block bridge (optional, `QUD_USB_BLOCK`)

`scripts/build.py --usb-block` adds a vendor bulk function next to the CDC console. The device becomes composite:
EF/02/01 with an IAD over interfaces 0–1 and interface 2 = ff/55/42 with EP 0x03 OUT and 0x83 IN (FIFO 3). It is
offered only with the boot-arg `qcom-usb-block=1` and when the controller has the endpoints and TX FIFO 3. Otherwise
the descriptors are byte-identical to the CDC-only device.

Pieces:

* `usb/Dwc3.c` provides `dwc3_vendor_submit`, `dwc3_vendor_cancel` and `dwc3_vendor_status`. They take
  caller-owned buffers, and completions are recorded only when polled.
* `soc/QcomUsbDmaDomain.c` provides `QcomUsbDomainMapPages`, which adds runtime pages to the private L3 table
  (IOVA pages 16–511).
* `kernel/QcomXnuUsbDebug.c` provides the `qcom_usb_block_*` transport API.
* `include/UxbkProtocol.h` is the wire format.
* `iokit/QcomUsbBlock.cpp` is the IOBlockStorageDevice. It is built by the board's archive step together with a
  late-registered source `IOBlockStorageDevice`.

## Game controller for a console (optional)

`dwc3_pad` makes the port a Switch 2 controller in place of the whole debug device (`usb/Pad2.h`): the right Joy-Con 2, whose sensor is a mouse, the Pro
Controller 2, or the GameCube controller with its analog triggers. Two interfaces at full speed: HID (EP1 IN and OUT) and the vendor pair (EP2) on which the console asks for calibration, pairing, features and firmware.
The answers are those of real controllers between a recorder and a console, with a made-up serial number, address and calibration. No vibration or NFC; the motion is a Joy-Con at rest, lying flat or on its rail,
which the console wants to see before it takes the mouse. New firmware is refused, and the version is above all known ones.
The board asks with `qcom_usb_debug_pad_offer`, for as long as a console is there: the cable watch rests meanwhile, because a board that feeds the console sees no supply
on its own port and would take that for a pulled cable. Questions are logged (`QCOM USB LINK game controller asked`), those of the pairing without their data.
`tests/test_pad2.c` has recorded questions and made-up pairings; `tests/test_pad.c` plays a console's start on the register model and the way back.
A Switch 2 on 23.6.0 takes all three kinds, the triggers included (2026-12-31). The mouse works since it gets the motion data (v660), and
the console no longer asks to update the controller.

## Mouse and keyboard (optional)

`dwc3_hid_offer` adds interface 3 (HID, interrupt EP 0x84, FIFO 4) with an absolute mouse and a keyboard, next to the block bridge
and at high or full speed only. It takes effect with the next connection and is off until the board asks (`qcom_usb_debug_hid_offer`); nothing on the
bus differs before. `tests/test_hid.c` covers descriptors, requests, reports and refusals. macOS takes it
(2026-12-29). A second, relative mouse in the same interface kept the buttons from working there: macOS makes one mouse of all.

## Microphone (optional)

On a controller with a sixth IN endpoint the mouse and keyboard bring a USB Audio 1.0 microphone along (interfaces 4 and 5, isochronous EP 0x85, FIFO 5): 48 kHz, 16 bit, one channel, a packet every
millisecond. `qcom_usb_debug_mic_send` takes the sound; the host hears silence without it. `usb/MicRing.h` keeps 20 ms of distance, more after a gap, between the sender's clock and the bus's.
Three times four TRBs go round in a ring, given back by the cache line; a poll that comes more than 8 ms late costs a gap and a new start.
`tests/test_mic.c` covers descriptors, the ring, refused starts and a stopped poll. On the puck a Mac recorded a
440 Hz tone for a minute without a break, at the level that was sent (2026-12-31).

The emulated Pro Controller 2 (`usb/Pad2.h`) has the headset socket of the real one: interfaces 2 to 4, the same sound on both channels of EP 0x83, and a headset in its reports while
sound comes in. A Switch 2 takes the microphone (v679), and plays its own sound there as
long as a headset is in the reports: EP 0x03 receives it, and `qcom_usb_debug_board_sound` hands it to the board with the volume the console set. Up to v680 the port came up at high speed (DCFG 3 is no
full speed for this core, 1 is): the console then sent a packet every microframe, and one of eight was heard. Since v681 it plays right on a console.

The Mac side lives in the bring-up workspace at `tools/puck_usbdisk/`, together with the protocol description, run
procedure and risks. `tests/test_block.c` covers the descriptors, the endpoints and the codec, and `tests/check.py`
also runs the host self-test when that tool is present.
