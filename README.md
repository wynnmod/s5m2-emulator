# S5M2 Emulator

在 macOS 上用 QEMU 启动 Panasonic LUMIX DC-S5M2 V3.7。原厂固件绘制 960×640 的时区设置、菜单和取景信息，接受键鼠输入，也能从虚拟 SD 卡回放已有的 JPEG。可以载入修改后的 NAND 或 RTOS，并对照界面和客户机内存验证改动。

![固件绘制的曝光模式菜单](docs/img/s5m2-exposure-menu.png)

## 从仓库根目录启动

以下步骤用于 macOS。需要 Xcode Command Line Tools（首次可用 `xcode-select --install` 安装）、Homebrew 和 Python 3.9 或更新版本。使用 Python 3.9 或 3.10 时，需要在构建用的 Python 环境中安装 `tomli`，可用 `python3 -m pip install tomli`。仓库内提供 QEMU 9.2.4 源码、所需的上游子项目与 V3.7 运行输入。安装宿主依赖后可以离线构建和启动。

```sh
brew install ninja pkg-config glib pixman dtc jpeg-turbo lz4
./emulator/build.sh
./emulator/run.sh --camera-ui
```

构建成功时，末尾的机器列表有 `s5m2`。首次运行从随库的三个普通 Git 分片还原 V3.7 更新包并准备 NAND 和 RTOS 组件，完成后打开 Cocoa 窗口。若想先单独完成这步，可执行 `python3 emulator/tools/prepare-runtime.py`。后续只需运行最后一行。默认用原版组件启动，运行时在模拟器内适配设备树、多核启动和页表。退出 QEMU 可在启动终端按 Ctrl+C。

### 走一遍相机菜单

相机模式和原厂 Loader1 启动时，卡槽 1 默认插入一张 4 GiB FAT32 SDHC 卡。首次启动会创建 `work/sd/slot1.raw` 并放入一张回放样图，下次启动复用同一镜像。使用 `--no-card` 可测试空卡槽。在 `run.sh` 中用 `--sd-image` 指定自己的卡，在 Loader1 验证器中用 `--card`。

1. 点击 QEMU 窗口取得焦点。在时区提示按 Enter，用方向键选择并确认。时钟页可滚动改值，按 Enter 保存并确认完成提示。
2. 如出现镜头信息页，选右侧的 `No` 并确认。看到曝光信息后按 Enter 打开菜单。
3. 从初始曝光 P 的取景页打开菜单，按右键移入曝光模式行，再进入候选项。向下选择 A 并确认，按空格回到取景。曝光标记应显示 A。切换页面时等高亮或文字更新，再按下一键。

| 宿主输入 | 相机操作 |
| --- | --- |
| Enter / 鼠标左键 | MENU/SET，确认当前高亮项 |
| 方向键 / 滚轮 | 上下移动或改值，左右切换列或层级。触控板支持横向滚动 |
| Esc / 鼠标右键 | 逐级返回 |
| 空格 / F | 半按快门 / 全按两个触点 |
| Tab / Backspace | 快捷菜单 / 拍摄与回放切换 |
| P、A、S、M、V | 照片程序、光圈优先、快门优先、手动、创意视频模式 |
| 1、2 | 单拍、连拍驱动选择 |

### macOS 机背输入面板

按[原厂 Loader1 启动说明](docs/stock-loader1-boot.md)构建新版 QEMU，以 `--menu --observe` 打开相机窗口。出现原厂菜单后，在另一个终端从仓库根目录运行以下命令。

```sh
./emulator/rear-controls/build.sh
open "work/S5M2 Rear Controls.app"
```

面板自动连接本工作树最近打开的 Loader1 观察窗口。多个实例同时运行时，可在面板输入指定实例 `observer.txt` 首行的 QMP 路径并点击「连接」。使用其他位置的 app 或指定的 QMP 套接字时，也可以手动连接。

点击「半按快门」会短暂闭合半按触点，点击「按快门」会同时闭合半按和全按触点。两种操作均自动释放。

回放、Q、MENU/SET、DISP.、取消/删除和四向按压都通过 QEMU 传给固件。DISP. 使用键盘 D 切换取景信息。面板的两个旋转按钮借用上下键逐项移动。独立旋转编码器、LVF、AF 模式和 AF ON 的硬件接线仍待实现。

Loader1 和下文的 `--camera-ui` 都已验证从卡槽 1 回放已有 JPEG。Loader1 的冷启动命令与 `--playback` 验证见[原厂启动说明](docs/stock-loader1-boot.md)。要让面板连接 `--camera-ui`，在相机启动命令末尾添加 `--qemu-args -qmp unix:/tmp/s5m2-rear.sock,server=on,wait=off`，再在面板中连接该路径。

### 回放一张照片

在仓库根目录创建一张带样图的 4 GiB 稀疏 FAT32 卡。生成器要求一个尚不存在的文件名，之后启动可直接复用这张卡。

```sh
mkdir -p work/nand
python3 emulator/tools/make-sd-card.py --photo emulator/tests/fixtures/P1000001.JPG work/nand/playback.raw
./emulator/run.sh --camera-ui --sd-image work/nand/playback.raw
```

进入取景后按 Backspace。固件从卡中读取 `DCIM/100_PANA/P1000001.JPG`，回放页显示山峰、`AMBER SUN`、文件号 `100-0001` 和计数 `1/1`。再按一次 Backspace 返回。可用自己的基线 JPEG 替换命令中的样图，或省略 `--photo` 生成空卡。`--sd-image2` 可以挂载独立的第二张卡。虚拟卡写入会跨进程保留，NAND 默认采用进程内写入，固件安装可对独立的镜像副本使用写回模式。 [原厂回放截图](docs/img/s5m2-card-playback.png)

### 给取景页提供固定画面

本例生成从左到右的八色色条。可替换为自己的逐行 RGB24 原始像素文件，尺寸为 960×640，长度应为 1,843,200 字节。

```sh
mkdir -p work/nand
python3 - <<'PY'
from pathlib import Path

colors = ("e0e0e0", "dddd34", "30d6d6", "31d735", "d836da", "d73636", "2f32d7", "272727")
row = b"".join(bytes.fromhex(color) * 120 for color in colors)
Path("work/nand/bars.rgb").write_bytes(row * 640)
PY
./emulator/run.sh --camera-ui --preview-rgb work/nand/bars.rgb
```

固定输入进入 LCD 合成器，固件绘制的曝光、帧率和卡槽图标在其上层。拍摄和录像写卡仍待端到端验证。 [固定输入取景截图](docs/img/s5m2-preview.png)

## 验证与开发

| 目的 | 入口 |
| --- | --- |
| 从原厂 Loader1 启动四个核心并进入相机菜单 | [原厂 Loader1 启动验证](docs/stock-loader1-boot.md) |
| 用原厂菜单安装 V3.7 并从目标 NAND 重启 | [V3.6 升级流程](emulator/README.md#用原厂菜单从-v36-升级到-v37) |
| 换 NAND 或 RTOS、观察运行状态、保存屏幕 | [固件验证与运行观测](docs/firmware-testing.md) |
| 构建、定位源码、跑硬件或菜单回归 | [模拟器开发手册](emulator/README.md) |
| 查黑屏、菜单迟滞、无法回放，接手单拍调试 | [开发经验与拍照进度](docs/development-notes.md) |

`main` 保存已验证的模拟器、运行所需材料和回归。`feat` 在这份基线上保留 ISO、白平衡、显示按键接线和传感器同步沿的开发试验。切换分支后重新运行 `./emulator/build.sh`，新启动的 QEMU 才包含所选分支的机器模型。

## 源码与固件来源

板级模型沿用源文件中的 GPL-2.0-or-later 标识，GPL 第 2 版文本见 [COPYING](COPYING)。QEMU 和三个上游子项目的版本、提交、校验和与许可出处列在 [vendor 说明](vendor/README.md)。随库的相机更新包和客户机启动镜像沿用原权利人的许可条件。镜像字节可分别用[更新包分片校验清单](firmware/SHA256SUMS)和[启动文件校验清单](artifacts/ram/SHA256SUMS)核对。
