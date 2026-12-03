/* Panasonic S5M2 JPEG engine. SPDX-License-Identifier: GPL-2.0-or-later */
#include "qemu/osdep.h"
#include <setjmp.h>
#include <jpeglib.h>
#include <turbojpeg.h>
#include "exec/address-spaces.h"
#include "qemu/bitops.h"
#include "qemu/rcu.h"
#include "qemu/units.h"
#include "sysemu/reset.h"
#include "s5m2-jpeg.h"

enum {
    J_MODE = 0x000, J_COMMAND = 0x004,
    J_Q_SELECT = 0x00c, J_H_SELECT = 0x010, J_RESTART = 0x014,
    J_HEIGHT = 0x018, J_WIDTH = 0x01c, J_BYTE_COUNT = 0x020,
    J_CORE_ENABLE = 0x028, J_CORE_STATUS = 0x02c,
    J_ERROR = 0x030, J_PAUSE = 0x038, J_DNL_HEIGHT = 0x03c,
    J_Q_TABLE = 0x100, J_OUTPUT = 0x400, J_INPUT = 0x404,
    J_LAYOUT = 0x408,
    J_Y_STRIDE = 0x410, J_C_STRIDE = 0x414,
    J_SOURCE_WIDTH = 0x418, J_SOURCE_HEIGHT = 0x41c,
    J_Y = 0x430, J_C = 0x434, J_STREAM = 0x440, J_STREAM_BLOCKS = 0x458,
    J_Y_LINES = 0x470, J_C_LINES = 0x474,
    J_IRQ_STATUS = 0x480, J_IRQ_ENABLE = 0x484,
};
#define JREG(j, off) ((j)->regs[(off) / 4])

/* Core status is acknowledged through +0x2c. DMA flags use W1C at +0x480. */
#define J_CORE_HEADER BIT(3)
#define J_CORE_QUANT  BIT(4)
#define J_CORE_ERROR  BIT(10)
#define J_CORE_END    BIT(31)
#define J_DMA_DONE    (BIT(15) | BIT(14))
#define J_DMA_STREAM_END BIT(12)
#define J_DMA_ERROR   BIT(18)
#define J_DMA_COMMAND (BIT(15) | BIT(14))
#define J_DMA_STATUS_MASK (J_DMA_DONE | J_DMA_STREAM_END | J_DMA_ERROR)
#define J_DMA_COUNT_ADJUSTMENT 8

static void jpeg_irq_update(S5M2Jpeg *j)
{
    uint32_t core = JREG(j, J_CORE_STATUS);
    uint32_t dma = JREG(j, J_IRQ_STATUS) & J_DMA_STATUS_MASK;
    uint32_t summary = 0;

    if (core & J_CORE_HEADER) {
        summary |= BIT(25);
    }
    if (core & J_CORE_END) {
        summary |= BIT(26);
    }
    if (core & J_CORE_ERROR) {
        summary |= BIT(24);
    }
    if (summary || (core & J_CORE_QUANT)) {
        summary |= BIT(27);
    }
    JREG(j, J_IRQ_STATUS) = dma | summary |
                            ((dma & J_DMA_ERROR) ? BIT(29) : 0);
    qemu_set_irq(j->irq, summary || (dma & JREG(j, J_IRQ_ENABLE)));
}

static void jpeg_error(S5M2Jpeg *j)
{
    j->header_ready = false;
    JREG(j, J_ERROR) = 1;
    JREG(j, J_CORE_STATUS) = J_CORE_ERROR;
    jpeg_irq_update(j);
}

/* Address registers contain a 36-bit physical address in units of 16 bytes. */
static uint8_t *jpeg_ram(uint32_t reg, hwaddr *size, bool write)
{
    hwaddr addr = (hwaddr)reg << 4;
    hwaddr offset, available = *size;
    MemoryRegion *mr;
    bool ram;

    rcu_read_lock();
    mr = address_space_translate(&address_space_memory, addr, &offset,
                                 &available, write, MEMTXATTRS_UNSPECIFIED);
    ram = memory_region_is_ram(mr) && !memory_region_is_ram_device(mr) &&
          (!write || !memory_region_is_rom(mr));
    rcu_read_unlock();
    if (!ram || !reg || !available || (write && available < *size)) {
        return NULL;
    }
    *size = MIN(*size, available);
    return address_space_map(&address_space_memory, addr, size, write,
                             MEMTXATTRS_UNSPECIFIED);
}

typedef struct S5M2Encoder {
    struct jpeg_compress_struct codec;
    struct jpeg_error_mgr error;
    struct jpeg_destination_mgr dest;
    jmp_buf failed;
    bool count_only;
    size_t counted;
    JOCTET discard[4096];
} S5M2Encoder;

static void encode_failed(j_common_ptr codec)
{
    S5M2Encoder *enc = codec->client_data;
    longjmp(enc->failed, 1);
}

static void encode_destination(j_compress_ptr codec)
{
    /* The destination is installed before jpeg_start_compress(). */
}

static boolean encode_full(j_compress_ptr codec)
{
    S5M2Encoder *enc = codec->client_data;

    if (!enc->count_only) {
        encode_failed((j_common_ptr)codec);
        return FALSE;
    }
    enc->counted += sizeof(enc->discard);
    enc->dest.next_output_byte = enc->discard;
    enc->dest.free_in_buffer = sizeof(enc->discard);
    return TRUE;
}

static bool encode_tables(S5M2Jpeg *j, j_compress_ptr codec)
{
    for (unsigned component = 0; component < 3; component++) {
        jpeg_component_info *info = &codec->comp_info[component];
        unsigned id = extract32(JREG(j, J_Q_SELECT), 2 * component, 2);
        unsigned int values[DCTSIZE2];

        for (unsigned i = 0; i < DCTSIZE2; i++) {
            uint32_t word = JREG(j, J_Q_TABLE + 64 * id + (i & ~3u));
            values[i] = extract32(word, 24 - 8 * (i % 4), 8);
            if (!values[i]) {
                return false;
            }
        }
        jpeg_add_quant_table(codec, id, values, 100, TRUE);
        info->quant_tbl_no = id;
        info->dc_tbl_no = extract32(JREG(j, J_H_SELECT), 2 * component, 1);
        info->ac_tbl_no = extract32(JREG(j, J_H_SELECT), 2 * component + 1, 1);
    }
    return true;
}

static size_t jpeg_compress_planes(S5M2Jpeg *j, const uint8_t *y,
                                   const uint8_t *c, uint8_t *stream,
                                   size_t capacity, unsigned chroma_vsub)
{
    g_autofree S5M2Encoder *enc = g_new0(S5M2Encoder, 1);
    j_compress_ptr codec = &enc->codec;
    unsigned width = JREG(j, J_WIDTH), height = JREG(j, J_HEIGHT);
    g_autofree uint8_t *row = g_malloc(width * 3);
    size_t buffer_size = stream ? capacity : sizeof(enc->discard);

    codec->err = jpeg_std_error(&enc->error);
    enc->error.error_exit = encode_failed;
    codec->client_data = enc;
    if (setjmp(enc->failed)) {
        jpeg_destroy_compress(codec);
        return 0;
    }
    jpeg_create_compress(codec);
    enc->dest.init_destination = encode_destination;
    enc->dest.term_destination = encode_destination;
    enc->dest.empty_output_buffer = encode_full;
    enc->count_only = !stream;
    enc->dest.next_output_byte = stream ? stream : enc->discard;
    enc->dest.free_in_buffer = buffer_size;
    codec->dest = &enc->dest;
    codec->image_width = width;
    codec->image_height = height;
    codec->input_components = 3;
    codec->in_color_space = JCS_YCbCr;
    jpeg_set_defaults(codec);
    codec->write_JFIF_header = FALSE;
    codec->comp_info[0].h_samp_factor = 2;
    codec->comp_info[0].v_samp_factor = chroma_vsub;
    codec->restart_interval = JREG(j, J_RESTART) & 0xffff;
    if (!encode_tables(j, codec)) {
        jpeg_destroy_compress(codec);
        return 0;
    }
    jpeg_start_compress(codec, TRUE);
    while (codec->next_scanline < height) {
        size_t line = codec->next_scanline;
        const uint8_t *luma = y + line * JREG(j, J_Y_STRIDE);
        const uint8_t *chroma = c + (line / chroma_vsub) * JREG(j, J_C_STRIDE);

        for (unsigned x = 0; x < width; x++) {
            row[x * 3] = luma[x];
            row[x * 3 + 1] = chroma[x & ~1u];
            row[x * 3 + 2] = chroma[x | 1u];
        }
        jpeg_write_scanlines(codec, &row, 1);
    }
    jpeg_finish_compress(codec);
    jpeg_destroy_compress(codec);
    return enc->counted + buffer_size - enc->dest.free_in_buffer;
}

/* edt_util.c passes the hardware output address straight to jpeg_header.c,
 * which walks DQT/DHT and SOF0 to read or fix the encoded dimensions. */
static size_t jpeg_encode_frame(S5M2Jpeg *j, unsigned chroma_vsub)
{
    uint32_t width = JREG(j, J_WIDTH), height = JREG(j, J_HEIGHT);
    uint32_t y_stride = JREG(j, J_Y_STRIDE), c_stride = JREG(j, J_C_STRIDE);
    bool count_only = JREG(j, J_INPUT) & BIT(1);
    hwaddr limit = (hwaddr)JREG(j, J_STREAM_BLOCKS) << 9;
    hwaddr y_size, c_size, y_len, c_len, dest_len;
    uint8_t *y, *c, *dest;
    g_autofree uint8_t *stream = NULL;
    size_t capacity, bytes = 0;

    /* IM_JPEG_Set_Enc_Decim programs thinning at +0x400[5:4].
     * The supported linear modes use the full source dimensions. */
    if ((JREG(j, J_MODE) != 0x31 && JREG(j, J_MODE) != 0x32) ||
        (JREG(j, J_OUTPUT) & 0x3f) != 0x0c ||
        extract32(JREG(j, J_INPUT), 2, 2) != 3 ||
        JREG(j, J_LAYOUT) != BIT(16) ||
        width != JREG(j, J_SOURCE_WIDTH) || height != JREG(j, J_SOURCE_HEIGHT) ||
        !width || !height || width > JPEG_MAX_DIMENSION ||
        height > JPEG_MAX_DIMENSION || (uint64_t)width * height > 100000000 ||
        y_stride < width || c_stride < ROUND_UP(width, 2) ||
        (!count_only && !JREG(j, J_STREAM))) {
        return 0;
    }
    y_size = (hwaddr)y_stride * (height - 1) + width;
    c_size = (hwaddr)c_stride * ((height - 1) / chroma_vsub) + ROUND_UP(width, 2);
    if (y_size > 128 * MiB || c_size > 128 * MiB) {
        return 0;
    }
    /* The stock fixed-buffer mode permits a zero block count. Never cross
     * the contiguous RAM window even when no guest limit was configured. */
    capacity = MIN(tjBufSize(width, height, chroma_vsub == 1 ? TJSAMP_422 :
                             TJSAMP_420), 128 * MiB);
    /* CE_JPEG's count-only request disables the stream DMA and its limit.
     * The stock end-of-frame ISR still reads the actual length at +0x20. */
    if (!count_only) {
        if (limit) {
            capacity = MIN(capacity, limit);
        }
        stream = g_try_malloc(capacity + 1);
        if (!stream) {
            return 0;
        }
    }
    y_len = y_size;
    c_len = c_size;
    y = jpeg_ram(JREG(j, J_Y), &y_len, false);
    c = jpeg_ram(JREG(j, J_C), &c_len, false);
    if (y && c && y_len == y_size && c_len == c_size) {
        bytes = jpeg_compress_planes(j, y, c, stream, capacity + 1, chroma_vsub);
    }
    if (y) {
        address_space_unmap(&address_space_memory, y, y_len, false, 0);
    }
    if (c) {
        address_space_unmap(&address_space_memory, c, c_len, false, 0);
    }
    if (count_only) {
        return bytes;
    }
    if (!bytes || bytes > capacity) {
        return 0;
    }
    dest_len = bytes;
    dest = jpeg_ram(JREG(j, J_STREAM), &dest_len, true);
    if (!dest) {
        return 0;
    }
    if (dest_len != bytes) {
        bytes = 0;
    } else {
        memcpy(dest, stream, bytes);
    }
    address_space_unmap(&address_space_memory, dest, dest_len, true, bytes);
    return bytes;
}

static void jpeg_encode(S5M2Jpeg *j)
{
    unsigned chroma_vsub = JREG(j, J_MODE) & 3;
    size_t bytes = jpeg_encode_frame(j, chroma_vsub);

    /* The next request reads and updates DMA configuration before issuing
     * another start. A completed command must not arm that update. */
    JREG(j, J_INPUT) &= ~J_DMA_COMMAND;
    JREG(j, J_OUTPUT) &= ~J_DMA_COMMAND;
    JREG(j, J_BYTE_COUNT) = bytes;
    if (bytes) {
        JREG(j, J_Y_LINES) = JREG(j, J_HEIGHT);
        JREG(j, J_C_LINES) = DIV_ROUND_UP(JREG(j, J_HEIGHT), chroma_vsub);
        JREG(j, J_CORE_STATUS) |= J_CORE_END;
        JREG(j, J_IRQ_STATUS) |= J_DMA_DONE;
        if (!(JREG(j, J_INPUT) & BIT(1))) {
            /* The stock stream DMA ISR subtracts eight from this count. */
            JREG(j, J_BYTE_COUNT) += J_DMA_COUNT_ADJUSTMENT;
            JREG(j, J_IRQ_STATUS) |= J_DMA_STREAM_END;
        }
    } else {
        JREG(j, J_IRQ_STATUS) |= J_DMA_ERROR;
    }
    jpeg_irq_update(j);
}

static bool jpeg_copy_planes(S5M2Jpeg *j, tjhandle handle,
                             const uint8_t *input, hwaddr input_size,
                             int width, int height, int sampling)
{
    int y_width = tjPlaneWidth(0, width, sampling);
    int y_height = tjPlaneHeight(0, height, sampling);
    int c_width = tjPlaneWidth(1, width, sampling);
    int c_height = tjPlaneHeight(1, height, sampling);
    uint32_t y_stride = JREG(j, J_Y_STRIDE), c_stride = JREG(j, J_C_STRIDE);
    int strides[3] = { y_width, c_width, c_width };
    hwaddr y_size = (hwaddr)y_stride * height;
    hwaddr c_size = (hwaddr)c_stride * c_height;
    hwaddr y_len = y_size, c_len = c_size;
    g_autofree uint8_t *buffer = NULL;
    uint8_t *planes[3], *dst_y, *dst_c;
    size_t y_bytes, c_bytes;

    if (y_width < width || y_height < height || c_width <= 0 ||
        c_height <= 0 || y_stride < width || c_stride < 2 * c_width ||
        y_size > 128 * MiB || c_size > 128 * MiB) {
        return false;
    }
    y_bytes = (size_t)y_width * y_height;
    c_bytes = (size_t)c_width * c_height;
    buffer = g_try_malloc(y_bytes + 2 * c_bytes);
    if (!buffer) {
        return false;
    }
    planes[0] = buffer;
    planes[1] = buffer + y_bytes;
    planes[2] = planes[1] + c_bytes;
    if (tjDecompressToYUVPlanes(handle, input, input_size, planes, width,
                                strides, height, TJFLAG_STOPONWARNING) < 0) {
        return false;
    }

    dst_y = jpeg_ram(JREG(j, J_Y), &y_len, true);
    dst_c = jpeg_ram(JREG(j, J_C), &c_len, true);
    bool ready = dst_y && dst_c && y_len >= y_size && c_len >= c_size;
    if (ready) {
        for (int row = 0; row < height; row++) {
            memcpy(dst_y + (size_t)row * y_stride,
                   planes[0] + (size_t)row * y_width, width);
        }
        for (int row = 0; row < c_height; row++) {
            uint8_t *dst = dst_c + (size_t)row * c_stride;
            size_t at = (size_t)row * c_width;
            for (int col = 0; col < c_width; col++) {
                dst[col * 2] = planes[1][at + col];
                dst[col * 2 + 1] = planes[2][at + col];
            }
        }
    }
    if (dst_y) {
        address_space_unmap(&address_space_memory, dst_y, y_len, true,
                            ready ? y_size : 0);
    }
    if (dst_c) {
        address_space_unmap(&address_space_memory, dst_c, c_len, true,
                            ready ? c_size : 0);
    }
    return ready;
}

static void jpeg_decode(S5M2Jpeg *j, bool header)
{
    uint32_t blocks = JREG(j, J_STREAM_BLOCKS);
    hwaddr size = blocks ? MIN((hwaddr)blocks << 9, 64 * MiB) : 64 * MiB;
    uint8_t *input = jpeg_ram(JREG(j, J_STREAM), &size, false);
    tjhandle handle = tjInitDecompress();
    int width, height, sampling, colorspace;
    bool ok = input && handle &&
              tjDecompressHeader3(handle, input, size, &width, &height,
                                  &sampling, &colorspace) == 0;

    if (ok) {
        ok = width > 0 && height > 0 && (uint64_t)width * height <= 100000000 &&
             colorspace == TJCS_YCbCr &&
             (sampling == TJSAMP_444 || sampling == TJSAMP_422 ||
              sampling == TJSAMP_420);
    }
    if (ok && header) {
        /* The stock ISR reads the header, then programs both output strides. */
        JREG(j, J_MODE) = (JREG(j, J_MODE) & ~7u) | sampling;
        JREG(j, J_WIDTH) = width;
        JREG(j, J_HEIGHT) = height;
        JREG(j, J_DNL_HEIGHT) = 0;
        JREG(j, J_PAUSE) = 1;
        JREG(j, J_ERROR) = 0;
        JREG(j, J_CORE_STATUS) = J_CORE_HEADER;
        j->header_ready = true;
    } else if (ok) {
        ok = jpeg_copy_planes(j, handle, input, size, width, height, sampling);
        if (ok) {
            j->header_ready = false;
            JREG(j, J_Y_LINES) = height;
            JREG(j, J_C_LINES) = tjPlaneHeight(1, height, sampling);
            JREG(j, J_CORE_STATUS) = J_CORE_END;
            JREG(j, J_IRQ_STATUS) |= J_DMA_DONE;
            JREG(j, J_INPUT) &= ~J_DMA_COMMAND;
            JREG(j, J_OUTPUT) &= ~J_DMA_COMMAND;
        }
    }
    if (input) {
        address_space_unmap(&address_space_memory, input, size, false, 0);
    }
    if (handle) {
        tjDestroy(handle);
    }
    if (ok) {
        jpeg_irq_update(j);
    } else {
        jpeg_error(j);
    }
}

static uint64_t jpeg_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2Jpeg *j = opaque;
    return JREG(j, off);
}

static void jpeg_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    S5M2Jpeg *j = opaque;

    if (off == J_COMMAND && (value & BIT(31))) {
        j->header_ready = false;
        j->quant_pending = false;
        JREG(j, J_BYTE_COUNT) = 0;
        JREG(j, J_Y_LINES) = JREG(j, J_C_LINES) = 0;
        JREG(j, J_COMMAND) = 0;
        JREG(j, J_CORE_STATUS) = 0;
        JREG(j, J_IRQ_STATUS) = 0;
        JREG(j, J_INPUT) &= ~J_DMA_COMMAND;
        JREG(j, J_OUTPUT) &= ~J_DMA_COMMAND;
        jpeg_irq_update(j);
        return;
    }
    if (off == J_IRQ_STATUS) {
        JREG(j, J_IRQ_STATUS) &= ~(value & J_DMA_STATUS_MASK);
        jpeg_irq_update(j);
        return;
    }
    JREG(j, off) = value;
    if (off == J_CORE_STATUS && j->quant_pending && !(value & J_CORE_QUANT)) {
        /* IM_JPEG's ISR finished loading the selected quantization tables. */
        j->quant_pending = false;
        jpeg_encode(j);
        return;
    }
    if (off == J_CORE_STATUS || off == J_IRQ_ENABLE) {
        jpeg_irq_update(j);
    }
    if ((JREG(j, J_MODE) & BIT(3)) && (JREG(j, J_COMMAND) & 1) &&
        extract32(value, 14, 2) == 1) {
        if (off == J_INPUT) {
            jpeg_decode(j, true);
        } else if (off == J_OUTPUT && j->header_ready) {
            jpeg_decode(j, false);
        }
    } else if (off == J_INPUT && !(JREG(j, J_MODE) & BIT(3)) &&
               (JREG(j, J_COMMAND) & 1) && extract32(value, 14, 2) == 1 &&
               extract32(JREG(j, J_OUTPUT), 14, 2) == 1 && !j->quant_pending) {
        JREG(j, J_BYTE_COUNT) = 0;
        JREG(j, J_Y_LINES) = JREG(j, J_C_LINES) = 0;
        if (JREG(j, J_CORE_ENABLE) & J_CORE_QUANT) {
            j->quant_pending = true;
            JREG(j, J_CORE_STATUS) |= J_CORE_QUANT;
            jpeg_irq_update(j);
        } else {
            jpeg_encode(j);
        }
    }
}

static const MemoryRegionOps jpeg_ops = {
    .read = jpeg_read, .write = jpeg_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void jpeg_reset(void *opaque)
{
    S5M2Jpeg *j = opaque;
    memset(j->regs, 0, sizeof(j->regs));
    j->header_ready = false;
    j->quant_pending = false;
    qemu_set_irq(j->irq, 0);
}

void s5m2_jpeg_init(S5M2Jpeg *j, Object *owner, MemoryRegion *sysmem,
                    hwaddr base, qemu_irq irq)
{
    j->irq = irq;
    memory_region_init_io(&j->mmio, owner, &jpeg_ops, j, "s5m2.jpeg",
                          sizeof(j->regs));
    memory_region_add_subregion_overlap(sysmem, base, &j->mmio, 1);
    qemu_register_reset(jpeg_reset, j);
}
