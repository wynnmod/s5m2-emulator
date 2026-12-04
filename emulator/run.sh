#!/bin/bash
# Scriptable launcher for the s5m2 machine.
#
#   ./emulator/run.sh                          # boot test (semihosting smoke test)
#   ./emulator/run.sh --uart-test              # UART model test
#   ./emulator/run.sh --full                   # boot the real firmware end to end
#   ./emulator/run.sh --camera                 # boot V3.7 Linux and the three RTOS cores
#   ./emulator/run.sh --camera-ui              # open the interactive camera from v37-rebuilt.raw
#   ./emulator/run.sh --camera-ui --rear-controls # also open the macOS rear input panel
#   ./emulator/run.sh --camera-ui --nand-raw FILE # open a modified NAND image
#   ./emulator/run.sh --camera-ui --nand-raw FILE --nand-writeback # retain guest NAND writes
#   ./emulator/run.sh --camera-ui --nand-raw FILE --boot-from-nand # load installed boot components
#   ./emulator/run.sh --camera-ui --rtos-from-sd # use the SD RTOS verifier to provide boot stages
#   ./emulator/run.sh --camera-ui --preview-rgb FILE # use a 960x640 RGB24 frame for preview
#   ./emulator/run.sh --camera-ui --sd-image FILE # attach a writable raw card image to slot 1
#   ./emulator/run.sh --camera-ui --sd-image2 FILE # attach a writable raw card image to slot 2
#   ./emulator/run.sh --camera-ui --no-card    # leave both slots empty
#   ./emulator/run.sh --full --display cocoa   # same, with a window (macOS)
#   ./emulator/run.sh --full --rtos-payload FILE --ram 512M
#                                              # stage the V3.7 compress_pr component
#   ./emulator/run.sh --full --rtos-lz4 FILE --ram 512M
#                                              # stage a patched raw V3.7 LZ4 block
#   ./emulator/run.sh --camera --nand-raw FILE # use an emulated NAND image
#   ./emulator/run.sh --full --fb-test         # paint a test pattern you can see
#   ./emulator/run.sh --full --patch 4.19.124=4.19.999
#                                              # inject a patch, watch the console
#   ./emulator/run.sh --kernel K --dtb D       # boot a real kernel
#   ./emulator/run.sh --kernel K --dtb D --args "console=ttyUSI0 loglevel=8"
#
# --full uses the artefacts this repo already contains:
#   artifacts/ram/kernel_13.8mb.bin     the decompressed ARM64 Image
#   artifacts/ram/rfs1.image            squashfs, 3.5 MB (mtdblock0)
#   artifacts/ram/rfs2.image            squashfs, 19 MB  (mtdblock1)
#   work/dtb/s5m2-1cpu.dtb              generated Linux-only DTB
#
# The following board settings are required for the bundled kernel:
#   * -m 256M together with mem=160M.  The DTB's memory node is 160 MiB but
#     memblock allocates one page table just past 0x4_0D700000, so QEMU must
#     physically provide more RAM than the kernel is told about.
#   * -smp 4, because the RTOS runs on cores 1-3 (PSCI returns EINVAL for CPUs
#     that do not exist, which is what "psci: failed to boot CPU1 (-22)" means).
#   * a low RAM region covering 0x4_00000000..0x4_03700000, because the slram
#     root filesystems live at 0x4_012A0000 / 0x4_016A0000, below the DTB's
#     memory node.  The machine model provides it and loads the images.
#
# Extra QEMU options can be passed with --qemu-args.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"
QEMU="${QEMU:-$REPO/work/qemu-s5m2/build/qemu-system-aarch64}"
LOG="${S5M2_LOG:-$REPO/work/qemu-s5m2/run.log}"

KERNEL=""
DTB=""
APPEND=""
CAMERA_ROOT_DELAY=""
MODE="smoke"
QEMU_EXTRA=()
RAM="160M"
TIMEOUT="${S5M2_TIMEOUT:-0}"
SMP="${S5M2_SMP:-4}"
RTOS="${S5M2_RTOS:-}"
RTOS_PAYLOAD="${S5M2_RTOS_PAYLOAD:-}"
RTOS_LZ4="${S5M2_RTOS_LZ4:-}"
NAND_RAW="${S5M2_NAND_RAW:-}"
NAND_WRITEBACK=0
BOOT_FROM_NAND=0
RTOS_SD_BOOT=0
RTOS_SD_BUNDLE=0
NAND_BOOT_TMP=""
NAND_REBOOT_TMP=""
REAR_CONTROLS=0
REAR_CONTROLS_TMP=""
REAR_CONTROLS_PID=""
PREVIEW_RGB=""
NO_CARD=0
ROOTFS1=""
ROOTFS2=""
SERIAL=""
DISPLAY_OPT=""
FB_TEST=0
PATCHES=()
BYTE_PATCHES=()

while [[ $# -gt 0 ]]; do
    case "$1" in
        --kernel) KERNEL="$2"; MODE="kernel"; shift 2 ;;
        --dtb)    DTB="$2"; shift 2 ;;
        --args)   APPEND="$2"; shift 2 ;;
        --ram)    RAM="$2"; shift 2 ;;
        --smp)    SMP="$2"; shift 2 ;;
        --rtos)   RTOS="$2"; shift 2 ;;
        --rtos-payload) RTOS_PAYLOAD="$2"; shift 2 ;;
        --rtos-lz4) RTOS_LZ4="$2"; shift 2 ;;
        --nand-raw) NAND_RAW="$2"; shift 2 ;;
        --nand-writeback) NAND_WRITEBACK=1; shift ;;
        --boot-from-nand) BOOT_FROM_NAND=1; shift ;;
        --rear-controls) REAR_CONTROLS=1; shift ;;
        --rtos-from-sd) RTOS_SD_BOOT=1; shift ;;
        --rtos-bundle) RTOS_SD_BOOT=1; RTOS_SD_BUNDLE=1; shift ;;
        --preview-rgb) PREVIEW_RGB="$2"; shift 2 ;;
        --no-card) NO_CARD=1; shift ;;
        --sd-image|--sd-image2)
            sd_image="${2:-}"
            [[ -f "$sd_image" && -r "$sd_image" && -w "$sd_image" ]] || {
                echo "ERROR: $1 requires a readable and writable local raw image file" >&2
                exit 1
            }
            sd_slot=0
            [[ "$1" != --sd-image2 ]] || sd_slot=1
            [[ "$sd_image" = /* ]] || sd_image="$PWD/$sd_image"
            QEMU_EXTRA+=(-drive "if=sd,index=$sd_slot,file=${sd_image//,/,,},format=raw")
            shift 2 ;;
        --rootfs1) ROOTFS1="$2"; shift 2 ;;
        --rootfs2) ROOTFS2="$2"; shift 2 ;;
        --serial)  SERIAL="$2"; shift 2 ;;
        --display) DISPLAY_OPT="$2"; shift 2 ;;
        --fb-test) FB_TEST=1; shift ;;
        --patch)  PATCHES+=("$2"); shift 2 ;;
        --byte-patch) BYTE_PATCHES+=("$2"); shift 2 ;;
        --full)   MODE="full"; shift ;;
        --camera) MODE="camera"; shift ;;
        --camera-ui) MODE="camera-ui"; shift ;;
        --uart-test) MODE="uart"; shift ;;
        --smoke)  MODE="smoke"; shift ;;
        --timeout) TIMEOUT="$2"; shift 2 ;;
        --qemu-args) shift; while [[ $# -gt 0 && "$1" != --* ]]; do QEMU_EXTRA+=("$1"); shift; done ;;
        -h|--help) sed -n '2,38p' "$0"; exit 0 ;;
        *) echo "unknown option: $1" >&2; exit 1 ;;
    esac
done

[[ -x "$QEMU" ]] || { echo "ERROR: $QEMU not built (run emulator/build.sh)" >&2; exit 1; }

cleanup() {
    if [[ -n "$REAR_CONTROLS_PID" ]]; then
        kill "$REAR_CONTROLS_PID" 2>/dev/null || true
        wait "$REAR_CONTROLS_PID" 2>/dev/null || true
    fi
    if [[ -n "$REAR_CONTROLS_TMP" ]]; then
        rm -rf "$REAR_CONTROLS_TMP"
    fi
    if [[ -n "$NAND_BOOT_TMP" ]]; then
        rm -rf "$NAND_BOOT_TMP"
    fi
    if [[ -n "$NAND_REBOOT_TMP" ]]; then
        rm -rf "$NAND_REBOOT_TMP"
    fi
}

if [[ "$REAR_CONTROLS" == "1" ]]; then
    [[ "$MODE" == "camera-ui" && "$(uname -s)" == "Darwin" ]] || {
        echo "ERROR: --rear-controls requires --camera-ui on macOS" >&2
        exit 1
    }
fi

sd_supplied=0
for option in ${QEMU_EXTRA[@]+"${QEMU_EXTRA[@]}"}; do
    case ",$option," in *,if=sd,*|,sd-card,*) sd_supplied=1 ;; esac
done
if [[ "$NO_CARD" == 1 && "$sd_supplied" == 1 ]]; then
    echo "ERROR: --no-card conflicts with an explicit SD image" >&2
    exit 1
fi
if [[ ( "$MODE" == camera-ui || "$MODE" == camera ) && "$NO_CARD" == 0 &&
      "$sd_supplied" == 0 && "$RTOS_SD_BOOT" == 0 ]]; then
    sd_image="$(python3 "$HERE/tools/make-sd-card.py" --ensure-default)"
    QEMU_EXTRA+=(-drive "if=sd,index=0,file=${sd_image//,/,,},format=raw")
fi

if [[ -n "$PREVIEW_RGB" ]]; then
    [[ "$MODE" == "camera-ui" && -f "$PREVIEW_RGB" ]] || {
        echo "ERROR: --preview-rgb requires --camera-ui and a local RGB24 image" >&2
        exit 1
    }
    export S5M2_PREVIEW_RGB="$PREVIEW_RGB"
fi

if [[ "$NAND_WRITEBACK" == "1" ]]; then
    [[ -n "$NAND_RAW" && -f "$NAND_RAW" && -w "$NAND_RAW" &&
       "$MODE" != "smoke" && "$MODE" != "uart" ]] || {
        echo "ERROR: --nand-writeback requires an explicit writable NAND image" >&2
        exit 1
    }
    export S5M2_NAND_WRITEBACK=1
fi

if [[ "$RTOS_SD_BUNDLE" == "1" ]]; then
    if [[ -n "$NAND_RAW" || "$NAND_WRITEBACK" == "1" ]]; then
        echo "ERROR: --rtos-bundle carries the NAND image on the SD card" >&2
        exit 1
    fi
    export S5M2_RTOS_SD_BUNDLE=1
else
    unset S5M2_RTOS_SD_BUNDLE
fi

if [[ "$RTOS_SD_BOOT" == "1" ]]; then
    if [[ "$MODE" != "camera-ui" || "$BOOT_FROM_NAND" == "1" ||
          -n "$RTOS" || -n "$RTOS_PAYLOAD" || -n "$RTOS_LZ4" ]]; then
        echo "ERROR: --rtos-from-sd requires --camera-ui and no host RTOS images" >&2
        exit 1
    fi
    export S5M2_RTOS_SD_BOOT=1
else
    unset S5M2_RTOS_SD_BOOT
fi

if [[ "$BOOT_FROM_NAND" == "1" ]]; then
    [[ "$MODE" == "camera-ui" && -n "$NAND_RAW" && -f "$NAND_RAW" &&
       -z "$KERNEL" && -z "$DTB" && -z "$ROOTFS1" && -z "$ROOTFS2" &&
       -z "$RTOS" && -z "$RTOS_PAYLOAD" && -z "$RTOS_LZ4" ]] || {
        echo "ERROR: --boot-from-nand requires --camera-ui and an explicit NAND image; omit direct boot components" >&2
        exit 1
    }
    NAND_BOOT_TMP="$(mktemp -d "${TMPDIR:-/tmp}/s5m2-nand.XXXXXX")"
    trap cleanup EXIT
    boot_dir="$NAND_BOOT_TMP/boot"
    python3 "$HERE/tools/prepare-nand-boot.py" "$NAND_RAW" "$boot_dir"
    KERNEL="$boot_dir/kernel.bin"
    DTB="$boot_dir/camera.dtb"
    ROOTFS1="$boot_dir/rfs1.image"
    ROOTFS2="$boot_dir/rfs2.image"
    RTOS="$boot_dir/rtos.bin"
    RTOS_PAYLOAD="$boot_dir/06_compress_pr.bin"
fi

if [[ "$MODE" == "camera-ui" ]]; then
    # 4 GiB physical DRAM, including the separately mapped 55 MiB boot area.
    [[ "$RAM" != "160M" ]] || RAM=4041M
    if [[ "$NAND_WRITEBACK" == "1" && "$TIMEOUT" == "0" ]]; then
        NAND_REBOOT_TMP="$(mktemp -d "${TMPDIR:-/tmp}/s5m2-power.XXXXXX")"
        trap cleanup EXIT
        export S5M2_NAND_REBOOT_OUT="$NAND_REBOOT_TMP/guest-reset"
    fi
    # Let the RTOS initialize ICC before Linux userspace sends its startup event.
    CAMERA_ROOT_DELAY=" rootdelay=30"
    MODE="camera"
    if [[ "$RTOS_SD_BUNDLE" == "0" ]]; then
        if [[ -z "$NAND_RAW" ]]; then
            NAND_RAW="$REPO/work/nand/v37-rebuilt.raw"
            [[ -f "$NAND_RAW" ]] || python3 "$HERE/tools/prepare-runtime.py"
        fi
        if [[ ! -f "$NAND_RAW" ]]; then
            echo "ERROR: --camera-ui requires a NAND image at $NAND_RAW (run emulator/tools/prepare-runtime.py for the stock image)" >&2
            exit 1
        fi
    fi
    export S5M2_DISP=1 S5M2_GPU_VG=gc355 S5M2_MICON=1 S5M2_I2C=1
    export S5M2_KEYS=1 S5M2_BIS_SPI=1 S5M2_SENSOR_SYNC=1
fi

if [[ "$MODE" == "camera" ]]; then
    MODE="full"
    # RTOS 世界的缓冲（图像/视频）落在 0x4_2Cxxxxxx–0x4_2DExxxxx，
    # 512 MB 窗口盖不住，写会静默丢失；默认给 1 GiB。
    [[ "$RAM" != "160M" ]] || RAM=1G
    if [[ "$RTOS_SD_BOOT" == "0" && -z "$RTOS_PAYLOAD" && -z "$RTOS_LZ4" ]]; then
        RTOS_PAYLOAD="$REPO/work/dec/all/06_compress_pr.bin"
        [[ -f "$RTOS_PAYLOAD" ]] || python3 "$HERE/tools/prepare-runtime.py"
    fi
    if [[ -z "$DISPLAY_OPT" ]]; then
        [[ "$(uname -s)" != "Darwin" ]] || DISPLAY_OPT=cocoa
    fi
    if [[ -z "$DTB" ]]; then
        command -v fdtput >/dev/null || { echo "ERROR: --camera requires fdtput or --dtb" >&2; exit 1; }
        DTB="$REPO/work/dtb/s5m2-camera.dtb"
        mkdir -p "$(dirname "$DTB")"
        (
            temp_dtb="$(mktemp "${DTB}.XXXXXX")"
            trap 'rm -f "$temp_dtb"' EXIT
            cp "$REPO/artifacts/ram/s5m2-real.dtb" "$temp_dtb"
            fdtput -r "$temp_dtb" /cpus/cpu@0 /cpus/cpu@1 /cpus/cpu@2
            for node in /shared_commem /soc/snrtos0@6 /soc/snrtos0@7; do
                fdtput -t s "$temp_dtb" "$node" status okay
            done
            mv -f "$temp_dtb" "$DTB"
        )
    fi
    export S5M2_BOOT_AFF3=1 S5M2_EXTRA_MEM=1 S5M2_RTOS_DELAY_MS="${S5M2_RTOS_DELAY_MS:-4000}"
    export S5M2_RTOS_MPIDR=1 S5M2_RTOS_HANDSHAKE=1 S5M2_RTOS_NOPSTART=1
    export S5M2_RTOS_HIRAM=1 S5M2_RTOS_L2FIX=1 S5M2_IPCU_SPI_QUIET=1 S5M2_NAND_CMD=1
fi
DISPLAY_OPT="${DISPLAY_OPT:-none}"

prepare_rear_controls() {
    "$HERE/rear-controls/build.sh" --if-needed
    # Keep the Unix socket below macOS's path length limit, even in a deep worktree.
    REAR_CONTROLS_TMP="$(mktemp -d /tmp/s5m2-rear.XXXXXX)"
    trap cleanup EXIT
    local qmp_socket="$REAR_CONTROLS_TMP/qmp.sock"
    QEMU_EXTRA+=(-qmp "unix:$qmp_socket,server=on,wait=off")
    printf 'Rear controls QMP: %s\n' "$qmp_socket" >&2
    (
        while [[ ! -S "$qmp_socket" ]]; do
            sleep 0.1
        done
        "$HERE/rear-controls/open.sh" "$qmp_socket"
    ) &
    REAR_CONTROLS_PID=$!
}

run_with_timeout() {
    if [[ "$TIMEOUT" != "0" ]]; then
        "$@" & local pid=$!
        sleep "$TIMEOUT"
        if kill "$pid" 2>/dev/null; then
            wait "$pid" 2>/dev/null || true
        else
            wait "$pid"
        fi
    elif [[ -n "$NAND_BOOT_TMP" || -n "$REAR_CONTROLS_TMP" || -n "$NAND_REBOOT_TMP" ]]; then
        "$@"
    else
        exec "$@"
    fi
}

restart_from_nand() {
    local rtc
    local restart=(--camera-ui --boot-from-nand --nand-raw "$NAND_RAW" --nand-writeback
                   --display "$DISPLAY_OPT" --ram "$RAM" --smp "$SMP")

    if [[ -n "$SERIAL" ]]; then
        restart+=(--serial "$SERIAL")
    fi
    if [[ -n "$APPEND" ]]; then
        restart+=(--args "$APPEND")
    fi
    if [[ -n "$PREVIEW_RGB" ]]; then
        restart+=(--preview-rgb "$PREVIEW_RGB")
    fi
    if [[ "$NO_CARD" == "1" ]]; then
        restart+=(--no-card)
    fi
    if [[ "$REAR_CONTROLS" == "1" ]]; then
        restart+=(--rear-controls)
    fi
    rtc="$(cat "$S5M2_NAND_REBOOT_OUT")"
    if [[ "$rtc" =~ ^-?[0-9]+$ ]]; then
        export S5M2_RTC_OFFSET="$rtc"
    fi
    # The next boot obtains the firmware components from the updated NAND.
    unset S5M2_NAND_REBOOT_OUT S5M2_RTOS S5M2_RTOS_PAYLOAD S5M2_RTOS_LZ4
    cleanup
    trap - EXIT
    exec "$HERE/run.sh" "${restart[@]}" --qemu-args "$@"
}

case "$MODE" in
smoke)
    BIN=/tmp/s5m2_smoke.bin
    python3 "$HERE/tests/asm_boot_test.py" "$BIN" >/dev/null
    exec "$QEMU" -M s5m2 -m "$RAM" -nographic -monitor none -serial none \
        -device loader,file="$BIN",addr=0x403880000,force-raw=on \
        -device loader,addr=0x403880000,cpu-num=0 \
        -semihosting-config enable=on,target=native ${QEMU_EXTRA[@]+"${QEMU_EXTRA[@]}"}
    ;;
uart)
    BIN=/tmp/s5m2_uart.bin
    python3 "$HERE/tests/asm_uart_test.py" "$BIN" >/dev/null
    exec "$QEMU" -M s5m2 -m "$RAM" -nographic -monitor none -serial none \
        -device loader,file="$BIN",addr=0x403880000,force-raw=on \
        -device loader,addr=0x403880000,cpu-num=0 \
        -semihosting-config enable=on,target=native ${QEMU_EXTRA[@]+"${QEMU_EXTRA[@]}"}
    ;;
full|kernel)
    if [[ "$MODE" == "full" ]]; then
        KERNEL="${KERNEL:-$REPO/artifacts/ram/kernel_13.8mb.bin}"
        if [[ -z "$DTB" ]]; then
            DTB="$REPO/work/dtb/s5m2-1cpu.dtb"
            if [[ ! -f "$DTB" && -f "$REPO/work/dtb/s5m2-256m.dtb" ]]; then
                DTB="$REPO/work/dtb/s5m2-256m.dtb"
            fi
            if [[ ! -f "$DTB" ]]; then
                mkdir -p "$REPO/work/dtb"
                (
                    temp_dtb="$(mktemp "${DTB}.XXXXXX")"
                    trap 'rm -f "$temp_dtb"' EXIT
                    python3 "$HERE/tools/prepare_dtb.py" --single-cpu \
                        "$REPO/artifacts/ram/s5m2-real.dtb" "$temp_dtb" >/dev/null
                    fdtput -t x "$temp_dtb" /memory@4,03700000 reg 4 3700000 0 10000000
                    mv -f "$temp_dtb" "$DTB"
                )
            fi
        fi
        ROOTFS1="${ROOTFS1:-$REPO/artifacts/ram/rfs1.image}"
        ROOTFS2="${ROOTFS2:-$REPO/artifacts/ram/rfs2.image}"
        RAM="${RAM:-256M}"
        [[ "$RAM" == "160M" ]] && RAM=256M     # see the header comment
        SMP="${SMP:-4}"                        # RTOS needs all four cores
        [[ "$RTOS_SD_BOOT" == "0" && -z "$RTOS" && -f "$REPO/artifacts/ram/rtos.bin" ]] && \
            RTOS="$REPO/artifacts/ram/rtos.bin"
        SERIAL="${SERIAL:-stdio}"
        if [[ -z "$APPEND" ]]; then
            APPEND="root=/dev/mtdblock0"
            APPEND+=" slram=slram0,0x4012A0000,+0x00400000,slram1,0x4016A0000,+0x02060000"
            APPEND+=" rootwait nr_cpu=1 nokaslr loglevel=7"
            APPEND+=" console=ttyUSI0,115200n8 mem=160M${CAMERA_ROOT_DELAY}"
        fi
    fi
    [[ -f "$KERNEL" ]] || { echo "ERROR: kernel not found: $KERNEL" >&2; exit 1; }

    if [[ ${#PATCHES[@]} -gt 0 || ${#BYTE_PATCHES[@]} -gt 0 ]]; then
        PATCHED=/tmp/s5m2-kernel-patched.bin
        ARGS=()
        for x in ${PATCHES[@]+"${PATCHES[@]}"};   do ARGS+=( --string "$x" ); done
        for x in ${BYTE_PATCHES[@]+"${BYTE_PATCHES[@]}"}; do ARGS+=( --patch "$x" );  done
        python3 "$REPO/tools/patch_image.py" "$KERNEL" "$PATCHED" "${ARGS[@]}"
        KERNEL="$PATCHED"
    fi
    BOOT=( -kernel "$KERNEL" )
    [[ -n "$DTB" ]] && BOOT+=( -dtb "$DTB" )
    [[ -n "$APPEND" ]] && BOOT+=( -append "$APPEND" )
    [[ -n "$ROOTFS1" && -f "$ROOTFS1" ]] && \
        BOOT+=( -device "loader,file=$ROOTFS1,addr=0x4012a0000,force-raw=on" )
    [[ -n "$ROOTFS2" && -f "$ROOTFS2" ]] && \
        BOOT+=( -device "loader,file=$ROOTFS2,addr=0x4016a0000,force-raw=on" )
    SERIAL_OPTS=(-serial "${SERIAL:-none}")
    if [[ "$SERIAL" == stdio ]]; then
        mkdir -p "$(dirname "$LOG")"
        # A doubled comma escapes a literal comma in QEMU key/value options.
        SERIAL_OPTS=(-chardev "stdio,id=s5m2-console,logfile=${LOG//,/,,},logappend=on"
                     -serial chardev:s5m2-console)
        echo "UART log: $LOG" >&2
    fi
    if [[ "$FB_TEST" == "1" ]]; then
        export S5M2_FB_TEST=1
        echo "fb: test pattern 800x600x32 at 0x420000000" >&2
    fi
    if [[ -n "$RTOS" && -f "$RTOS" ]]; then
        export S5M2_RTOS="$RTOS"
        echo "rtos: $RTOS" >&2
    else
        unset S5M2_RTOS
    fi
    if [[ -n "$RTOS_PAYLOAD" ]]; then
        if [[ -z "${S5M2_RTOS:-}" || ! -f "$RTOS_PAYLOAD" ]]; then
            echo "ERROR: --rtos-payload requires an RTOS image and a local stock compress_pr component" >&2
            exit 1
        fi
        export S5M2_RTOS_PAYLOAD="$RTOS_PAYLOAD"
    fi
    if [[ -n "$RTOS_LZ4" ]]; then
        if [[ -n "$RTOS_PAYLOAD" || -z "${S5M2_RTOS:-}" || ! -f "$RTOS_LZ4" ]]; then
            echo "ERROR: --rtos-lz4 requires an RTOS image and a raw block file, and is exclusive with --rtos-payload" >&2
            exit 1
        fi
        export S5M2_RTOS_LZ4="$RTOS_LZ4"
    fi
    if [[ -n "$NAND_RAW" ]]; then
        if [[ ( "$RTOS_SD_BOOT" == "0" && -z "${S5M2_RTOS:-}" ) || ! -f "$NAND_RAW" ]]; then
            echo "ERROR: --nand-raw requires an RTOS image and a local NAND image" >&2
            exit 1
        fi
        export S5M2_NAND_RAW="$NAND_RAW" S5M2_NAND_CMD=1
    fi
    restart_qemu_args=( ${QEMU_EXTRA[@]+"${QEMU_EXTRA[@]}"} )
    if [[ "$REAR_CONTROLS" == "1" ]]; then
        prepare_rear_controls
    fi
    RUN=( "$QEMU" -M s5m2 -m "$RAM" -smp "$SMP" -display "$DISPLAY_OPT" "${SERIAL_OPTS[@]}" \
          "${BOOT[@]}" -no-reboot ${QEMU_EXTRA[@]+"${QEMU_EXTRA[@]}"} )
    echo "qemu: ${RUN[*]}" >&2
    run_with_timeout "${RUN[@]}"
    if [[ -n "$NAND_REBOOT_TMP" && -f "$S5M2_NAND_REBOOT_OUT" ]]; then
        restart_from_nand ${restart_qemu_args[@]+"${restart_qemu_args[@]}"}
    fi
    ;;
esac
