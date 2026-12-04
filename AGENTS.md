# S5M2 模拟器使用指南

下列命令从 `s5m2-emulator` 子仓库根目录运行。安装 macOS 构建依赖参见 [README](README.md#手动启动)。

## 日常启动

```sh
./launch-camera.command
./launch-firmware.command "/path/to/S5m2_V36.bin"
```

- `launch-camera.command` 使用随仓库提供的原厂 V3.7。两种一键启动都会挂载 NAND 和本次独立的 4 GiB FAT32 空卡，首次设为简体中文并打开原厂菜单。
- `launch-firmware.command` 接受原厂 V3.6 / V3.7 更新包或包含完整启动组件的原始 NAND。双击会打开文件选择器。
- 等终端显示「已进入主菜单」再操作。冷启动有约 30 秒的 Linux 根文件系统挂载延迟，固件可能在输入就绪前绘制开机提示。带窗口启动会打开 QEMU 相机窗口和 macOS 机背输入面板。

## 使用相机

先点击相机窗口取得焦点，或直接用机背面板。确认操作后等高亮或画面变化再继续。

| 输入 | 操作 |
| --- | --- |
| Enter / 左键 | MENU/SET，打开菜单或确认当前项 |
| 方向键 / 滚轮 | 在菜单中移动和调整数值 |
| Esc / 右键 | 返回上一级 |
| Tab / D | Q 快捷菜单 / DISP. |
| 空格 / F | 半按快门 / 全按快门 |
| Backspace | 切换取景和回放 |
| P、A、S、M、V / 1、2 | 切换曝光或创意视频模式 / 单拍、连拍 |

正常关闭 QEMU 相机窗口后，一键启动器会保存 EEPROM 与 RTC。默认 V3.7 使用 `work/settings/stock-v37.eep`，指定固件的设置按固件指纹保存。时区从 EEPROM 恢复，时钟从 RTC 恢复并计入关机期间经过的时间。原有的 EEPROM 设置文件可继续加载，完成一次时钟设定并正常退出后会补写 RTC。使用 `--settings PATH` 给测试或并行实例指定独立设置文件。

## 自定义介质和手动操作

```sh
./emulator/build.sh
./emulator/run.sh --camera-ui --rear-controls
./emulator/run.sh --camera-ui --nand-raw "/path/to/nand.raw" --boot-from-nand \
  --sd-image "/path/to/slot1.raw"
```

- 修改 `emulator/qemu/` 后用 `./emulator/build.sh` 重建。默认二进制是 `work/qemu-s5m2/build/qemu-system-aarch64`。首次运行的原厂组件也可用 `python3 emulator/tools/prepare-runtime.py` 预先准备。
- 手动 `--camera-ui` 默认复用 `work/sd/slot1.raw`，内含供回放的 JPEG 样图。用 `--sd-image` 选卡槽 1、`--sd-image2` 选卡槽 2、`--no-card` 测试空槽。NAND 写回以 `--nand-writeback` 启用，实验时传入镜像副本。
- 手动开机时在时区提示按 Enter 并确认时区。如出现时钟页，用滚轮改值再保存。镜头询问选择 `No`，然后从取景页按 Enter 打开菜单。
- 手动联合启动会打印 `Rear controls QMP` 路径。面板连接其它实例时，填入目标实例的 QMP 套接字。可用 `python3 emulator/tools/observe-camera.py /path/to/qmp.sock --screen work/screen.ppm` 抓取当前画面。
- 验证原厂 Loader1、从空卡拍照或冷启动回放时，按 [Loader1 启动说明](docs/stock-loader1-boot.md) 选择验证入口。

## 验证与排错

```sh
settings_dir=$(mktemp -d /tmp/s5m2-settings.XXXXXX)
./launch-camera.command --headless --settings "$settings_dir/v37.eep"
```

`--headless` 仍启动真实固件，打开菜单后退出并保存设置。复测冷启动时再次运行同一条启动命令，沿用同一份 `.eep`。需要保留窗口给用户操作时，使用日常启动命令。

一键启动会打印 `work/launch/run-*` 下的本次运行目录。用其中的 `uart.log` 核对 `bootup done`，用 `qemu.log` 查宿主或板级报错，用 `menu.ppm` 核对菜单画面。菜单输入和 JPEG 回放的完整回归入口是 `python3 emulator/tests/camera-ui.py`，输出位于 `work/lcd-tests/run-*/`。构建目录、运行日志、截图和个人设置留在 `work/`。
