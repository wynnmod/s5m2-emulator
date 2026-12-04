# 模拟器开发手册

以下路径和命令以仓库根目录为起点。首次使用先按[项目首页](../README.md)完成宿主依赖安装、构建和首次启动。

## 源码与运行数据

| 路径 | 用途 |
| --- | --- |
| [qemu/s5m2.c](qemu/s5m2.c) | 注册 `s5m2` 机器，建立核、内存和中断控制器，实现 UART、NAND/SD、LCD、Micon 键扫、同步及影像单元等板级行为 |
| [qemu/s5m2-jpeg.c](qemu/s5m2-jpeg.c) | 处理客户机的 JPEG 表、DMA 缓冲和编解码请求 |
| [build.sh](build.sh)、[run.sh](run.sh) | 准备并编译机器模型，按所选模式组装宿主 QEMU 参数与固件输入 |
| [tools](tools)、[tests](tests) | 准备 DTB、NAND、卡和 RTOS，观测固件，驱动 QTest、QMP 和端到端 LCD 回归 |
| [plugins](plugins) | TCG 运行观测插件的 C 源码，可按需针对当前 QEMU 编译 |
| [vendor](../vendor) | 构建用的固定版本上游源码与子项目 |
| `firmware/` | 完整 V3.7 更新包的三个 Git 分片和哈希清单，初始化后在此目录还原原包 |
| `artifacts/ram/` | 启动用的 Linux、设备树、根文件系统和 RTOS 镜像 |
| `work/` | 当前检出生成的构建目录、NAND、虚拟卡、替换后的组件、日志与截图 |

构建脚本校验并展开随库源码，向 QEMU 源码树的 `hw/arm/` 安装本仓库的机器模型，再生成 `work/qemu-s5m2/build/qemu-system-aarch64`。修改 `emulator/qemu/` 下的源文件后重复执行 `./emulator/build.sh` 即可增量编译。修改编译配置可用 `./emulator/build.sh --configure`。要使用单独的已准备源码树，设置 `QEMU_SOURCE`。更多来源信息见 [vendor 说明](../vendor/README.md)。

## 机器启动与固件布局

`--camera-ui` 中，Linux 4.19 占一个 Cortex-A53 核和 160 MiB 内存，三个核运行 T-Kernel。内核、两段根文件系统和基础 RTOS 从本地镜像装载，设备树按仿真配置生成。相机应用和五个后续模块使用 V3.7 更新组件及重建的 NAND。相机页使用 4 GiB 物理 DDR，范围 `0x400000000–0x4ffffffff`。其中 55 MiB 单独映射，余下空间对应 QEMU 的 `-m 4041M`。

排查启动或读卡时，可将 QEMU 的物理地址跟踪与板级模型中的这些位置对照。

| 组件 | 物理地址 | 可以核对的行为 |
| --- | --- | --- |
| ARM64 Linux 内核 | `0x403880000` | `--full` 的内核镜像装入点。两段 squashfs 分别装入 `0x4012a0000` 和 `0x4016a0000`，由 Linux 的 slram 驱动读取。 |
| GICv3 | `0x0d000000`、`0x0d080000` | 分别为 Distributor 和 Redistributor 的基址。 |
| USIO 串口 | `0x0e700010` | Linux 控制台 `ttyUSI0` 使用索引 1，可从串口日志确认内核已运行到 init。 |
| NAND | `0x19800000` | 原厂程序从 NAND 读模块。页写入与块擦除默认保留在当前进程，显式传入 `--nand-writeback` 时写回指定镜像。 |
| SDHCI | `0x19820000`、`0x19824000` | 分别对应卡槽 1 和 2。ADMA 描述符位于片上 SRAM，数据窗口可由原厂驱动通过 SMC 在两段 2 GiB DDR 间切换。卡镜像写入会跨进程保留。 |

图形路径中，原厂应用提交图形命令，虚拟 GC355 执行已实现的 OpenVG 操作，LCD 使用固件当前活动表面的地址、步长及图层属性做扫描输出。回放另外经过 SDHCI/ADMA、JPEG 解码、Y/C 平面及 RSZ 缩放。键鼠事件则通过模拟的 GPIO、Micon 和方向键 ADC 送入固件的键盘扫描流程。

## 启动原版 V3.6

准备本地的 DC-S5M2 原版 `S5m2_V36.bin`，用下列命令创建新的运行目录。准备工具先核对整包 SHA-256，再从同一包提取 RTOS、Linux、两段根文件系统与设备树，生成相机启动用的 NAND。硬件模型使用 V3.6 对应的 RTOS 参数块和 LCD 图层位置。相机的 Firmware Version 页面实测显示 `Ver.3.61`。

```sh
python3 emulator/tools/prepare-v36.py /path/to/S5m2_V36.bin work/v36
d=work/v36
./emulator/run.sh --kernel "$d/kernel.bin" --camera-ui --dtb "$d/camera.dtb" \
  --rootfs1 "$d/rfs1.image" --rootfs2 "$d/rfs2.image" --rtos "$d/rtos.bin" \
  --rtos-payload "$d/06_compress_pr.bin" --nand-raw "$d/nand.raw"
```

用 `--sd-image` 挂载卡槽 1 的卡镜像。该入口沿用相机模式的四核引导与设备树适配，直接装入内核与 RTOS。

## 用原厂菜单从 V3.6 升级到 V3.7

先按上节准备 V3.6，再把原版 `S5m2_V37.bin` 放到虚拟 FAT32 卡的根目录。对 NAND 副本开启写回，在原厂菜单的 Setup → Others → Firmware Version → Firmware Update 中确认更新。

```sh
d=work/v36
cp "$d/nand.raw" work/update-nand.raw
./emulator/run.sh --kernel "$d/kernel.bin" --camera-ui --dtb "$d/camera.dtb" \
  --rootfs1 "$d/rfs1.image" --rootfs2 "$d/rfs2.image" --rtos "$d/rtos.bin" \
  --rtos-payload "$d/06_compress_pr.bin" --nand-raw work/update-nand.raw \
  --nand-writeback --sd-image /path/to/v37-card.raw
```

升级画面由相机固件绘制。原厂固件写完后会请求防抖副处理器待机，再发出整机重启请求。收到重启请求后，QEMU 同步 NAND 文件，启动器从同一份镜像加载 Linux、RTOS 和根文件系统。重新进入机身版本页核对 `Ver.3.74`。

也可以从已经写好的镜像单独冷启动：

```sh
./emulator/run.sh --camera-ui --nand-raw work/update-nand.raw --boot-from-nand
```

## 回归选择

从仓库根运行 `python3 emulator/tools/prepare-runtime.py`，或启动一次原厂界面，准备好 `work/nand/v37-rebuilt.raw` 和 `work/dec/all/06_compress_pr.bin`。板级 QTest 与裸机冒烟可以在构建完成后独立运行。

| 命令 | 可观察的通过条件 |
| --- | --- |
| `./emulator/run.sh --smoke` | AArch64 裸机测试打印 `S5M2 MACHINE BOOT OK` |
| `./emulator/run.sh --uart-test` | 串口模型测试打印 `UART MODEL OK` |
| `python3 emulator/tests/sd-dma-window.py` | 两张卡的 DDR 窗口独立配置，机器复位恢复低段，标准 PSCI 调用正常 |
| `python3 emulator/tests/nand-writeback.py` | 页写入和擦除可立即读回，写回模式将两类操作保存到文件 |
| `python3 emulator/tests/lcd-pixels.py` | LCD 裁切、行距、色度、OSD 透明混合和边界像素符合预期 |
| `python3 emulator/tests/isp-registers.py` | 两条影像管线的启停、复位、广播和 SRAM 访问通过 |
| `python3 emulator/tests/jpeg-encode.py` | 输入像素能编码至指定缓冲，估长、解码颜色和完成中断通过 |
| `python3 emulator/tests/tdnr-frames.py` | 三种帧尺寸在两个平面的 DMA 数据、范围和完成事件通过 |
| `python3 emulator/tests/camera-ui.py` | 固件冷启动，鼠标滚轮改时钟、左右键确认或返回，曝光 P 改为 A，回放样图通过像素比对，最后返回取景 |
| `python3 emulator/tests/camera-ui.py --check-tdnr` | 在上述菜单流程外，用固定字节图案触发 TDNR，核对原厂任务收到所需的管线 0 完成回调 |
| `python3 emulator/tools/verify-rtos-patch.py` | 重打包后在运行中读回修改的 RTOS 字符串 |

`camera-ui.py` 使用无窗口实例，单独建临时卡，结束后释放自己的进程。分阶段截图、QEMU 输出和独立串口日志默认保存在 `work/lcd-tests/run-*/`。`--output-dir` 可把不同分支结果分开。`--boot-timeout`、`--step-timeout` 单位为秒。遇到无响应先看最后一张截图和同一次运行的日志。 [界面回归实现](tests/camera-ui.py)

需要观察 Linux 或 RTOS 时，可在终端运行 `./emulator/run.sh --camera --display none`。只看 Linux 引导可运行 `./emulator/run.sh --full --timeout 20`。默认串口追加到 `work/qemu-s5m2/run.log`，用 `S5M2_LOG` 可按运行分别记录。观察 LCD 或做菜单操作时用 `--camera-ui`。 [运行观测示例](../docs/firmware-testing.md)

## 验证静照传感器写入 DDR

原厂 V3.7 的 RAW+FINE、L 24M 模式会为一次静照配置四路 SEN.P2M 和 SEN.PWCH。地址转换器使用类别 0 的四个区域，四路共享一段 31,934,464 字节的物理 DDR。每段高 2012 行，宽度依次为 3072、3072、2952、2952。原厂给四个写通道的总线行距为 `0x6400`，给转换器的 DDR 行距为 `0x3e00`。

`S5M2_SEN_RAW_FRAME=/绝对路径/帧文件` 可指定一帧作为固定测试画面。四路写通道全部重新从 STOP 进入 START 时，可以再次拍摄该测试画面。文件从第 0 行开始，顺序保存 **2012 个已完成地址转换的 DDR 行**，每行恰好 `0x3e00` 字节，包括行内填充。输入取自传感器字节编码之后的阶段。Bayer 到该编码的转换、四路编码内部的交错方式以及它与 RW2 文件的对应关系仍待验证。

开启 `S5M2_SENSOR_SYNC=1` 后，接收器的八条 SLVS-EC 通道和 SG0 必须在帧边沿有效。此时模型检查四组 P2M 裁剪、PWCH 目的地址、BR 槽及地址转换区域。只有所有设置匹配且整个物理范围都在 DDR 内，才拷贝整帧，置四路 PWF，并按中断掩码驱动 GIC INTID 180。每次复位后的首次成功传输会消耗这份输入。没有输入、文件过短、停止接收或配置不匹配时，DDR 和完成标志保持原值。

在仓库根目录运行 `python3 emulator/tests/sen-raw-frames.py`。测试比较所有行及前后保护字节，并验证缺少通道、跨越 DDR 边界、W1C 和独立中断使能。测试文件的字节用于验证传输，不代表已解码的照片。原厂从空 SD 卡拍出 JPEG 或 RW2 仍需单独验证。
静照用的 TDNR 传输可以用 `S5M2_ISP_EXPERIMENTAL=1 S5M2_TDNR_FRAMES=/绝对路径/目录` 测试。目录中的 `2008x1344-p3584.yc` 先存 Y 平面，再存色度平面。每个平面 1344 行，每行 3584 字节，含填充。模型为该测试输入单独映射原厂请求的两个高地址。仅当固件配置匹配且传感器接收器运行时，才写入整帧和触发完成中断。真机高地址的实际内存后端和内部像素编码仍待确认。用 `python3 emulator/tests/tdnr-frames.py` 检查整个地址范围、传输字节及中断。

静照 SRO 写回可用 `S5M2_SRO_RAW_OUTPUT=/绝对路径/帧文件` 配合 `S5M2_SEN_RAW_FRAME` 验证。这个测试入口接收完成 RAW 解码和 SRO 处理后的字节。文件共 49,122,048 字节，按 2004 行排列，每行依次保存通道 0、1 各 12,256 字节，无行内填充。QEMU 先核对 PRCH 读取的编码源与配对输入完全相同，再按原厂配置把两路输出写到 DDR，保留通道和行之间的填充。两路目的地址均需有效。可执行 `python3 emulator/tests/isp-registers.py` 核对每行写回、边界和中断。原厂芯片内部的 RAW 解码和像素校正仍待还原。

同一次拍摄的第二个 SRO 窗口可通过 `S5M2_SRO_RAW_OUTPUT_WINDOW2=/绝对路径/帧文件` 提供。两轮使用同一份编码输入，第二个输出文件共 47,198,208 字节，每行依次保存两路各 11,776 字节，仍为 2004 行且不含填充。模拟器按 PRCH 和 P2M 的窗口选择各自的参考帧。

`S5M2_LTM_YC_FRAME=/绝对路径/帧文件` 为原厂静照用的 LTM 提供输出。文件为 102,604,800 字节，依次保存两个平面，每个平面 4008 行、每行 `0x3200` 字节。启用后模拟器为原厂请求的两个高地址加上实验性 RAM。原厂发起匹配的 LTM 请求且同一路 SRO 已直接读回配对 RAW 时，模拟器按窗口的起点和宽度逐行写入，保留窗口外的字节，并按原厂掩码投递 LTM 完成中断。测试输入从 LTM 输出边界开始，实际色调映射和输出像素格式仍待验证。

静照回放输入的两个平面使用小端 16 位字保存 12 位样本。R2Y 读取 LTM 实际写过的行，按原厂窗口裁剪，每三个 10 位样本打包成一个小端 32 位字，写到原厂指定的位置。离线 CNR 读取这些输出，按各分段的有效行范围写回。该实验路径验证 DMA、分段裁剪和中断，使用原始测试样本跳过实际的滤波和降噪运算。

设置 `S5M2_LDCHA_GRIDS=/绝对路径/网格目录` 可为 LDCHA 提供二进制网格供传输测试。文件名使用 `<宽>x<高>-<八位小写十六进制模式>.grid`，例如 `6008x4008-10030755.grid`（`0x3f000` 字节）和 `1284x860-10091f33.grid`（`0x1ed80` 字节）。固件同时启动 STU 传输和 LDCHA 时，QEMU 校验申请长度和 DDR 地址，把匹配文件写入 STU 目的缓冲区，再投递中断 380。该路径使用外部提供的网格数据，镜头校正计算尚待建模。

`S5M2_DCE_IDENTITY=1` 启用静照 DCE 的恒等校正测试。DCE 通过低 31 位窗口访问前一阶段的 DDR 数据，保留行内的打包 10 位亮度和色度样本，向右补齐四个样本，并按固件设置投递 IPU 中断 149。该模式模拟理想镜头的校正结果，实际网格插值仍待还原。运行 `python3 emulator/tests/isp-registers.py` 可验证两平面像素、边界填充、越界拒绝及 IPU 完成位和中断。
