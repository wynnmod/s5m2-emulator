#!/bin/bash
# Build qemu-system-aarch64 with the s5m2 machine.
#
# The default build uses the pinned source archives in vendor/.
# Set QEMU_SOURCE to build with an existing, fully populated QEMU source tree.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-$REPO/work/qemu-s5m2/build}"
JOBS="${S5M2_BUILD_JOBS:-8}"

if [[ -z "${QEMU_SOURCE:-}" ]]; then
    QEMU_SOURCE="$REPO/work/qemu-s5m2/qemu-9.2.4"
    if [[ ! -d "$QEMU_SOURCE" ]]; then
        echo "== preparing bundled QEMU source =="
        python3 "$REPO/vendor/unpack-qemu.py" "$QEMU_SOURCE"
    fi
fi

for required in configure subprojects/keycodemapdb/README \
                subprojects/berkeley-softfloat-3/meson.build \
                subprojects/berkeley-testfloat-3/meson.build; do
    if [[ ! -f "$QEMU_SOURCE/$required" ]]; then
        echo "ERROR: missing $QEMU_SOURCE/$required; see vendor/README.md." >&2
        exit 1
    fi
done

echo "== installing board model into QEMU source =="
for patch_file in "$HERE/qemu/arm-board-smc.patch" "$HERE/qemu/arm-gic-sgi1r.patch"; do
    (
        cd "$QEMU_SOURCE"
        if patch -p1 --forward --dry-run < "$patch_file" >/dev/null 2>&1; then
            patch -p1 --forward < "$patch_file"
        elif ! patch -p1 --reverse --dry-run < "$patch_file" >/dev/null 2>&1; then
            echo "ERROR: cannot apply $patch_file to $QEMU_SOURCE" >&2
            exit 1
        fi
    )
done
for model in s5m2.c s5m2-jpeg.c s5m2-jpeg.h s5m2-decomp.c s5m2-decomp.h \
             s5m2-griffon.c s5m2-griffon.h s5m2-loader1-cpu.h s5m2-loader1-ddr.h \
             s5m2-loader1-dramc.h s5m2-sensor-rx.h s5m2-sen-raw.h s5m2-statistics.h s5m2-image-spi.h s5m2-shutter.h; do
    if ! cmp -s "$HERE/qemu/$model" "$QEMU_SOURCE/hw/arm/$model"; then
        cp "$HERE/qemu/$model" "$QEMU_SOURCE/hw/arm/$model"
    fi
done
python3 - "$QEMU_SOURCE/hw/arm/meson.build" <<'PY'
import pathlib, sys
path = pathlib.Path(sys.argv[1])
text = path.read_text()
prefix = "arm_ss.add(when: 'CONFIG_VEXPRESS', if_true: "
old = (prefix + "files('s5m2.c'))\n",
       prefix + "[files('s5m2.c'), dependency('libturbojpeg')])\n",
       prefix + "[files('s5m2.c', 's5m2-jpeg.c'), dependency('libturbojpeg')])\n",
       prefix + "[files('s5m2.c', 's5m2-jpeg.c'), dependency('libturbojpeg'), dependency('libjpeg')])\n",
       prefix + "[files('s5m2.c', 's5m2-jpeg.c', 's5m2-decomp.c', 's5m2-griffon.c'), "
                "dependency('libturbojpeg'), dependency('libjpeg')])\n")
block = (
    "# S5M2 optional FFmpeg (libavcodec/libavutil) decode backend\n"
    "s5m2_avcodec = dependency('libavcodec', required: false)\n"
    "s5m2_avutil = dependency('libavutil', required: false)\n"
    "s5m2_ffmpeg_deps = []\n"
    "if s5m2_avcodec.found() and s5m2_avutil.found()\n"
    "  s5m2_ffmpeg_deps = [declare_dependency(compile_args: ['-DS5M2_HAVE_FFMPEG=1'], "
    "dependencies: [s5m2_avcodec, s5m2_avutil])]\n"
    "endif\n"
    + prefix + "[files('s5m2.c', 's5m2-jpeg.c', 's5m2-decomp.c', 's5m2-griffon.c'), "
               "dependency('libturbojpeg'), dependency('libjpeg')] + s5m2_ffmpeg_deps)\n"
)
if block not in text:
    for previous in old:
        text = text.replace(previous, '')
    marker = "# S5M2 optional FFmpeg (libavcodec/libavutil) decode backend\n"
    if marker in text:
        text = text[:text.index(marker)]
    path.write_text(text.rstrip() + '\n\n' + block)
    print("meson.build updated")
else:
    print("meson.build already up to date")
PY

# QEMU locates libfdt with the compiler, independently of pkg-config.
cocoa_option=--disable-cocoa
if [[ "$(uname -s)" == Darwin ]]; then
    cocoa_option=--enable-cocoa
    if command -v brew >/dev/null; then
        brew_prefix="$(brew --prefix)"
        export LIBRARY_PATH="$brew_prefix/lib${LIBRARY_PATH:+:$LIBRARY_PATH}"
        export CPATH="$brew_prefix/include${CPATH:+:$CPATH}"
    fi
fi

mkdir -p "$BUILD_DIR"
cd "$BUILD_DIR"
if [[ ! -f build.ninja || "${1:-}" == "--configure" ]]; then
    "$QEMU_SOURCE/configure" \
        --target-list=aarch64-softmmu \
        --without-default-features \
        --enable-tcg --enable-system --enable-fdt=system \
        --disable-user --disable-werror --disable-download \
        --disable-docs --disable-tools --disable-guest-agent \
        --enable-pixman "$cocoa_option" --enable-vnc \
        --enable-plugins
fi

ninja -j "$JOBS" qemu-system-aarch64
./qemu-system-aarch64 --version
echo "== machine list =="
./qemu-system-aarch64 -machine help | grep -i s5m2 || {
    echo "ERROR: s5m2 machine not registered" >&2
    exit 1
}
