# 从 S5M2 V3.7 原厂 Loader1 启动

验证器核对原厂 Loader1 分区的 SHA-256，去掉 2 KiB 容器头后，让 QEMU 从 SRAM 的 `0x08200000` 开始执行。RTOS 和 U-Boot 的目标地址由客体固件填充。虚拟机使用四颗 Cortex-A53 和 4 GiB 物理 DRAM。Boot ROM 如何把 Loader1 放入 SRAM 仍待验证。

## 复现原厂交接

在模拟器仓库根目录运行。首次构建 QEMU 后，从随库分片还原 V3.7 更新包，再用它制备 NAND 镜像和含 2 KiB 容器头的原厂 Loader1 分区。生成 NAND 时需要一个尚未使用的输出文件名。已有下述两个输出时，可直接运行验证命令。

```sh
./emulator/build.sh
python3 emulator/tools/prepare-runtime.py
mkdir -p work/stock-fidelity
S5M2_PLAIN_CACHE=work/nand/plain python3 emulator/tools/v37-nand.py --loader1-boot \
  firmware/S5m2_V37.bin work/dec/all work/stock-fidelity/v37-loader1.raw
```

生成的镜像位于 `work/stock-fidelity/v37-loader1.raw`，Loader1 位于 `work/nand/plain/loader1.bin`。验证器从随库的 4 KiB 真机 SRAM 快照读取五条副控制器应答记录及其数据。快照的起始地址为 `0x08400000`。在其他机器上复现这条 Loader1 启动链也需要同一份快照。检出这个模拟器子模块提交即可获得 `artifacts/ram/s5m2_sram_08400000.bin`，单独打包运行环境时须一并包含该文件。

```sh
MICON_SRAM=artifacts/ram/s5m2_sram_08400000.bin
python3 emulator/tests/stock-boot.py --loader1-only --loader1-control \
  --loader1-ddr --require-handoff --loader1-seconds 20 --menu --observe \
  --nand work/stock-fidelity/v37-loader1.raw \
  --loader1 work/nand/plain/loader1.bin --micon-sram "$MICON_SRAM" --micon-status 000000
```

NAND 介质采用原厂升级器的分区边界。固件从第一个分区读取应用，第二个分区用于 DDR 训练缓存。本次重建的 NAND 镜像 SHA-256 为 `55be4be485cb899425c04c7a834eaaec0c33982166137d545f0d4a5c0ca241fb`。模拟器通过私有映射处理客体对 NAND 的写入。启动前清空继承来的 S5M2 实验选项，每次运行的结果保存在 `work/stock-fidelity/run-*/loader1`。

`--menu` 通过 QEMU 按键和滚轮走完时区、时钟及镜头提示，再打开原厂菜单。`--observe` 让图形窗口保持运行，窗口名为 `S5M2 - Stock Loader1`。方向键移动，回车确认，Esc 返回。若要亲自操作首次设置，去掉 `--menu` 并保留 `--observe`。

卡槽 1 默认使用 `work/sd/slot1.raw`。这是首次启动时创建的 4 GiB FAT32 SDHC 镜像，内含 `DCIM/100_PANA/P1000001.JPG`。可用 `--card FILE` 换卡，或用 `--no-card` 空卡槽启动。Loader1 验证器使用 QEMU 快照，运行期间对卡的写入在退出时丢弃。

要测试读卡回放，在上面的验证命令中添加 `--playback`。默认卡含随库测试照片。验证器检查 SD 扇区读取、原厂回放页、照片颜色以及相机绘制的播放图标和计数，保存 `stock-card-playback.ppm`。单用 `--playback --observe` 会停在回放页，同时指定 `--menu` 会从回放返回再打开菜单。

V3.7 启动时，固件在目标 CPU 的 `GICR_NSACR` 中授权了 SGI 15。原先 QEMU 提前丢弃 Linux CPU3 发给 RTOS CPU2 的这个通知。S5M2 的 GIC 模型现按目标 CPU 的授权处理这一类中断。实测 RTOS 启动状态到达阶段 5，卡槽 1 出现 SD 初始化和扇区读取，已有 JPEG 可以回放。[Arm GIC 规范 IHI 0069E 表 9-14](https://documentation-service.arm.com/static/6012f19b4ccc190e5e681252#page=176)

在独立的可写卡上选择照片 P 档、单拍后，原厂键扫收到了半按和全按。退出 QEMU 后检查 FAT32，预置照片的卡只保留原来的一张 JPEG，空卡上没有新 JPEG。另一轮在运行中逐次读取 FAT，实测全按前只有 `DCIM`，全按后约 1.3 秒固件建出 `DCIM/100_PANA`，关机后目录里仍无照片。两张卡均有相机写入的 `PRIVATE` 数据库。快门生成新照片的测试未通过。[影像管线的测试记录](development-notes.md)

| 原厂代码的行为 | 如何核对 |
| --- | --- |
| 从 SRAM 开始，写入次核向量 | 运行前检查 `0x08400000` 为零，运行后核对完整的 16 个字节。 |
| 从 NAND 取 DDR 表，配置两路 PHY | UART 日志记录 NAND 传输和三轮 PHY 邮箱结果。PHY 识别完整的 IMEM、DMEM 和启动时序。控制器模型响应四路广播请求。 |
| 读取两份 RTOS 组件，发布入口并释放从核 | 运行前检查两个目标区均为空。在原厂释放指令 `0x08201e38` 下执行断点，核对基础镜像和压缩应用的完整 SHA-256，以及客体自己写入的入口槽 `0x08400200`。 |
| 进入 RTOS，解压后运行应用 | 依次在 `0x40f926000`、应用启动任务 `0x11d161060` 命中执行断点。核对多核握手字 `0xbeefcafe` 和全部 36,029,824 字节的原厂应用。结果存入 `handoff.txt`。 |
| 在 CPU3 启动 U-Boot 和 Linux | 独立断点记录到 CPU2 上的 RTOS 通过 PSCI 请求启动 CPU3，原厂 Loader1 释放 CPU3，CPU3 进入 U-Boot 的地址为 `0x400180000`。菜单运行的 `uart.log` 记录了原厂 U-Boot 版本和 `Starting kernel ...`，`cpu3.txt` 记录了 Linux 内核 PC。独立运行的 Linux 日志还记录了挂载 squashfs 以及执行 `/sbin/init`。 |
| 打开原厂菜单 | 用按键进入 `Image Quality 1`，在 `stock-menu.ppm` 保存经菜单特征像素核对的 960 × 640 LCD 画面，在 `result.txt` 记录验证结果。 |

五种 UART5 副控制器应答的数据来自真机运行态 SRAM 缓存。`--micon-status` 单独指定命令 `0x4e` 的三个字节。示例的全零是实验输入，这三个字节缺少真机记录。去掉该选项可观察原厂等待超时后的处理。获取有地址标注的真机 `0x400080050` 三字节记录或对应的 UART5 帧，可进一步核对。命令 `0x5a` 是启动通知，Loader1 检查四字节传输是否成功。次核的复位地址按 Loader1 写入的 SRAM 向量建模，硅片上的地址重映射尚未核实。

DDR PHY 用理想通道和近似时延响应训练流程。真实 PHY 微码执行和电气校准仍待验证。测试覆盖损坏微码、独立通道应答及确认时序。真机保留模式下的 1215 项校准记录可以用测试的 `--capture` 独立核对。

## 单独的 U-Boot 对照

`python3 emulator/tests/stock-boot.py` 单独执行从 NAND 恢复的原厂 U-Boot。此模式由宿主预置压缩内核、设备树和文件系统，检查 U-Boot 自行解压内核并进入 Linux。无卡和插卡对照在交接时均记录到零条 SD 命令。原厂整机连续启动的证据来自上面的四核 Loader1 验证。
