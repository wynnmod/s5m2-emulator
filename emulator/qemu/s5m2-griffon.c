/* Panasonic S5M2 CODEC_GRIFFON (HEVC_AVC0..2) register model,
 * Sub1/Sub0 completion state machines, and native libavcodec decoder backend.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "exec/address-spaces.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/rcu.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "sysemu/reset.h"
#include "s5m2-griffon.h"

#ifdef S5M2_HAVE_FFMPEG
#include <libavcodec/avcodec.h>
#include <libavutil/pixdesc.h>
#endif

enum {
    /* Top control & interrupt block (+0x0000..+0x02FF) */
    G_SUB0_RESET_CFG = 0x0000,
    G_SUB0_KICK_RST  = 0x0008, /* Bit 1 (0x2): auto-clear reset/flush */
    G_TOP_STATUS     = 0x000c,
    G_CLK_GATE       = 0x0018, /* Active-low clock gates */
    G_TOP_IRQ_EN     = 0x001c,
    G_SUB0_Y_LO      = 0x0020, /* Sub0 Y output plane PA[31:0] */
    G_SUB0_UV_LO     = 0x0024, /* Sub0 UV output plane PA[31:0] */
    G_SUB0_INT_LO    = 0x0028, /* Sub1->Sub0 intermediate PA[31:0] */
    G_SUB0_OUT_STRIDE = 0x0038, /* Sub0 output stride (64-byte units; 0x0fff=unset) */
    G_SUB0_ADDR_HI   = 0x0070, /* Sub0 36-bit high-page nibbles [34:32] */
    G_SUB0_IRQ_MASK  = 0x0080,
    G_SUB0_IRQ_STAT  = 0x0084, /* W1C (polled up to 10x by FUN_11F7DE690) */
    G_SUB0_IRQ_MASK2 = 0x0088,
    G_SUB0_IRQ_STAT2 = 0x008c, /* Aux status (must be 0 for FUN_11F481A20) */
    G_SUB1_RESET_CFG = 0x00a0,
    G_SUB1_KICK_RST  = 0x00a8, /* Bit 0 (0x1): auto-clear reset/flush */
    G_SUB1_IN_LO     = 0x00b0, /* Sub1 bitstream start PA[31:0] */
    G_SUB1_OUT_LO    = 0x00b8, /* Sub1->Sub0 intermediate start PA[31:0] */
    G_SUB1_IN_END_LO = 0x00c0, /* Sub1 bitstream end PA[31:0] */
    G_SUB1_ADDR_HI   = 0x00dc, /* Sub1 36-bit high-page nibbles [34:32] */
    G_SUB1_IRQ_MASK  = 0x00e0,
    G_SUB1_IRQ_STAT  = 0x00e4, /* W1C (polled up to 10x by FUN_11F7DE700) */

    /* Sub-engine 0 (+0x4000..+0x4FFF) & Sub-engine 1 (+0x8000..+0x8FFF) */
    G_SUB0_CTRL      = 0x4000,
    G_SUB0_CMD_GO    = 0x4004,
    G_SUB0_STATUS    = 0x4010,
    G_SUB0_HDR_FLAGS = 0x4014, /* Bit 21: progressive frame (FUN_11F7CB1B0/CB080) */
    G_SUB0_RESULT    = 0x4024,
    G_SUB1_CTRL      = 0x8000,
    G_SUB1_CMD_GO    = 0x8004,
    G_SUB1_STATUS    = 0x8010,
    G_SUB1_HDR_FLAGS = 0x8014, /* Bit 21: progressive; [18:16]: SPS/PPS/slice found */
    G_SUB1_RESULT    = 0x8024,
    G_SUB1_PIC_SIZE  = 0x8104, /* [31:24]=w/16-1, [23:16]=h/16-1, [7:4]=bd-4 */
    G_SUB1_HDR_INFO  = 0x813c, /* Bit 7: SPS/header parse valid (FUN_11F481CE0) */
    G_SUB1_SCAN_MODE = 0x81b8, /* Bit 29: progressive/frame mode */
    G_SUB1_OUT_BYTES = 0x85b0, /* Sub1 consumed/output byte count (FUN_11F7CBB20) */
    G_SUB1_INT_BYTES = 0x85b8, /* Sub1->Sub0 intermediate buffer byte count */
};

#define G_IRQ_DONE_BIT           BIT(0)
#define G_CMD_TRIGGER_MASK       0x00000700U
#define G_MAX_BITSTREAM_BYTES    (16U * MiB)
/*
 * Sub0 (+0x4010) / Sub1 (+0x8010) status error codes in bits [13:8]:
 * FUN_11F7CBB20 / FUN_11F7CB080 treat 0 as OK and 0x25..0x2d as errors,
 * with +0x4024 / +0x8024 [1:0] = 0 for normal completion and 2 for error.
 */
#define G_STATUS_OK                  0x0000U
#define G_STATUS_ERR_INVALID_INPUT   (0x25U << 8)
#define G_STATUS_ERR_NO_FRAME        (0x26U << 8)
#define G_STATUS_ERR_NO_BACKEND      (0x27U << 8)
#define G_RESULT_OK                  0U
#define G_RESULT_ERR                 2U
/*
 * Delay Sub0/Sub1 completion IRQs asynchronously on QEMU_CLOCK_VIRTUAL because
 * FUN_11F7C8C50 (Sub0) and FUN_11F7CB4A0 (Sub1) write CMD_GO and immediately
 * call FUN_11F7DE650 / FUN_11F7DE670, which zero the firmware IRQ caches.
 */
#define G_COMPLETE_DELAY_NS      200000LL /* 200 us */

#define GREG(c, off) ((c)->regs[(off) / sizeof(uint32_t)])

static uint32_t griffon_status_reg(S5M2GriffonReqStatus st)
{
    switch (st) {
    case S5M2_GRIFFON_REQ_OK:
        return G_STATUS_OK;
    case S5M2_GRIFFON_REQ_ERR_INVALID_INPUT:
        return G_STATUS_ERR_INVALID_INPUT;
    case S5M2_GRIFFON_REQ_ERR_NO_BACKEND:
        return G_STATUS_ERR_NO_BACKEND;
    case S5M2_GRIFFON_REQ_ERR_NO_FRAME:
    default:
        return G_STATUS_ERR_NO_FRAME;
    }
}

#ifdef S5M2_HAVE_FFMPEG

static bool griffon_range_is_ram(hwaddr addr, hwaddr len, bool is_write)
{
    hwaddr cur = addr;
    hwaddr remaining = len;

    if (!len || addr + len < addr) {
        return false;
    }

    rcu_read_lock();
    while (remaining > 0) {
        hwaddr offset;
        hwaddr avail = remaining;
        MemoryRegion *mr = address_space_translate(&address_space_memory,
                                                   cur, &offset, &avail,
                                                   is_write,
                                                   MEMTXATTRS_UNSPECIFIED);
        bool ok = mr && memory_region_is_ram(mr) &&
                  !memory_region_is_ram_device(mr) &&
                  (!is_write || !memory_region_is_rom(mr));
        if (!ok || avail == 0) {
            rcu_read_unlock();
            return false;
        }
        cur += avail;
        remaining -= avail;
    }
    rcu_read_unlock();
    return true;
}

static uint64_t griffon_hash_sample(const uint8_t *buf, uint32_t len)
{
    uint64_t h = 14695981039346656037ULL ^ len;
    uint32_t head = MIN(len, 4096U);

    for (uint32_t i = 0; i < head; i++) {
        h ^= buf[i];
        h *= 1099511628211ULL;
    }
    if (len > head) {
        uint32_t tail_start = len > 256U ? len - 256U : head;
        if (tail_start < head) {
            tail_start = head;
        }
        for (uint32_t i = tail_start; i < len; i++) {
            h ^= buf[i];
            h *= 1099511628211ULL;
        }
    }
    return h;
}

static void griffon_clear_request_state(S5M2GriffonCore *c)
{
    if (c->av_frame) {
        av_frame_unref(c->av_frame);
    }
    c->has_frame = false;
    c->dec_width = 0;
    c->dec_height = 0;
    c->dec_bitdepth = 0;
    c->last_in_pa = 0;
    c->last_in_len = 0;
    c->last_in_hash = 0;
}

static void griffon_ffmpeg_reset_core(S5M2GriffonCore *c)
{
    AVCodecContext *ctx = c->av_ctx;
    AVFrame *frame = c->av_frame;
    AVPacket *pkt = c->av_pkt;

    if (ctx) {
        avcodec_free_context(&ctx);
        c->av_ctx = NULL;
    }
    if (frame) {
        av_frame_free(&frame);
        c->av_frame = NULL;
    }
    if (pkt) {
        av_packet_free(&pkt);
        c->av_pkt = NULL;
    }
    c->active_codec_id = AV_CODEC_ID_NONE;
    griffon_clear_request_state(c);
    c->sub1_status = S5M2_GRIFFON_REQ_ERR_NO_FRAME;
    c->sub0_status = S5M2_GRIFFON_REQ_ERR_NO_FRAME;
}

/*
 * Scan Annex-B start codes in buf[0..scan_len) to detect H.264 vs HEVC and
 * locate the first NAL start code offset.
 */
static enum AVCodecID griffon_detect_annexb(const uint8_t *buf, uint32_t len,
                                            uint32_t *first_sc_out)
{
    uint32_t scan = MIN(len, 4096U);
    enum AVCodecID found = AV_CODEC_ID_NONE;
    bool have_sc = false;
    uint32_t first_sc = 0;

    for (uint32_t i = 0; i + 4 < scan; i++) {
        uint32_t sc_len = 0;
        if (buf[i] == 0x00 && buf[i + 1] == 0x00) {
            if (buf[i + 2] == 0x01) {
                sc_len = 3;
            } else if (buf[i + 2] == 0x00 && buf[i + 3] == 0x01) {
                sc_len = 4;
            }
        }
        if (!sc_len || i + sc_len + 1 >= len) {
            continue;
        }
        if (!have_sc) {
            have_sc = true;
            first_sc = i;
        }
        uint8_t b0 = buf[i + sc_len];
        uint8_t b1 = buf[i + sc_len + 1];
        if ((b0 & 0x80U) == 0) {
            uint8_t hevc_type = (b0 >> 1) & 0x3fU;
            uint8_t h264_type = b0 & 0x1fU;

            /* HEVC NAL header: forbidden=0, nuh_layer_id=0, temporal_id>=1 */
            if ((b0 & 0x01U) == 0 && (b1 & 0xf8U) == 0 && (b1 & 0x07U) != 0 &&
                (hevc_type == 32 || hevc_type == 33 || hevc_type == 34 ||
                 hevc_type == 19 || hevc_type == 20 || hevc_type == 21)) {
                found = AV_CODEC_ID_HEVC;
                if (hevc_type == 32 || hevc_type == 33) {
                    break;
                }
            } else if (h264_type == 7 || h264_type == 8 || h264_type == 5) {
                if (found == AV_CODEC_ID_NONE) {
                    found = AV_CODEC_ID_H264;
                }
                if (h264_type == 7) {
                    break;
                }
            }
        }
        i += sc_len;
    }

    *first_sc_out = have_sc ? first_sc : len;
    return found;
}

/*
 * If buf has no Annex-B start codes, check if it uses 4-byte big-endian
 * length-prefixed NAL units (AVCC/HVCC) and convert in place to 00 00 00 01.
 */
static bool griffon_try_convert_len_prefixed(uint8_t *buf, uint32_t len)
{
    uint32_t pos = 0;
    unsigned nals = 0;

    while (pos + 4 <= len) {
        uint32_t nlen = ldl_be_p(buf + pos);
        if (nlen == 0 || nlen > len - pos - 4) {
            break;
        }
        pos += 4 + nlen;
        nals++;
        if (nals >= 64) {
            break;
        }
    }
    if (nals == 0 || pos < MIN(len, 16U)) {
        return false;
    }

    pos = 0;
    for (unsigned i = 0; i < nals && pos + 4 <= len; i++) {
        uint32_t nlen = ldl_be_p(buf + pos);
        if (nlen == 0 || nlen > len - pos - 4) {
            break;
        }
        buf[pos]     = 0x00;
        buf[pos + 1] = 0x00;
        buf[pos + 2] = 0x00;
        buf[pos + 3] = 0x01;
        pos += 4 + nlen;
    }
    return true;
}

static bool griffon_ensure_decoder(S5M2GriffonCore *c, enum AVCodecID codec_id)
{
    if (c->av_ctx && c->active_codec_id == (int)codec_id) {
        return true;
    }

    AVCodecContext *old = c->av_ctx;
    if (old) {
        avcodec_free_context(&old);
        c->av_ctx = NULL;
    }
    c->active_codec_id = AV_CODEC_ID_NONE;
    c->has_frame = false;

    const AVCodec *codec = avcodec_find_decoder(codec_id);
    if (!codec) {
        return false;
    }

    AVCodecContext *ctx = avcodec_alloc_context3(codec);
    if (!ctx) {
        return false;
    }
    /* Single-threaded low-delay decoding so single IDR frames output immediately. */
    ctx->thread_count = 1;
    ctx->flags |= AV_CODEC_FLAG_LOW_DELAY;

    if (avcodec_open2(ctx, codec, NULL) < 0) {
        avcodec_free_context(&ctx);
        return false;
    }

    if (!c->av_frame) {
        c->av_frame = av_frame_alloc();
    }
    if (!c->av_pkt) {
        c->av_pkt = av_packet_alloc();
    }
    if (!c->av_frame || !c->av_pkt) {
        avcodec_free_context(&ctx);
        return false;
    }

    c->av_ctx = ctx;
    c->active_codec_id = (int)codec_id;
    return true;
}

static void griffon_record_frame_meta(S5M2GriffonCore *c, const AVFrame *f)
{
    const AVPixFmtDescriptor *desc = av_pix_fmt_desc_get(f->format);
    uint32_t bd = (desc && desc->nb_components > 0 && desc->comp[0].depth >= 8) ?
                  (uint32_t)desc->comp[0].depth : 8U;

    c->has_frame = true;
    c->dec_width = (uint32_t)f->width;
    c->dec_height = (uint32_t)f->height;
    c->dec_bitdepth = bd;
    c->decoded_frames++;
}

static void griffon_sub1_decode(S5M2GriffonCore *c, uint32_t cmd_val)
{
    S5M2Griffon *g = c->parent;
    uint32_t hi = GREG(c, G_SUB1_ADDR_HI);
    hwaddr in_start = (((hwaddr)(hi & 7U)) << 32) | GREG(c, G_SUB1_IN_LO);
    hwaddr in_end   = (((hwaddr)((hi >> 16) & 7U)) << 32) | GREG(c, G_SUB1_IN_END_LO);

    if (in_start == 0 || in_end <= in_start) {
        griffon_clear_request_state(c);
        c->sub1_status = S5M2_GRIFFON_REQ_ERR_INVALID_INPUT;
        return;
    }
    hwaddr raw_len = in_end - in_start;
    if (raw_len > G_MAX_BITSTREAM_BYTES || !griffon_range_is_ram(in_start, raw_len, false)) {
        if (g->trace && g->trace_count < g->trace_limit) {
            g->trace_count++;
            fprintf(stderr, "GRIFFON%u SUB1 invalid bitstream range 0x%" HWADDR_PRIx
                    "..0x%" HWADDR_PRIx " (len=0x%" HWADDR_PRIx ")\n",
                    c->core_idx, in_start, in_end, raw_len);
        }
        griffon_clear_request_state(c);
        c->sub1_status = S5M2_GRIFFON_REQ_ERR_INVALID_INPUT;
        return;
    }

    uint32_t len = (uint32_t)raw_len;
    g_autofree uint8_t *buf = g_try_malloc(len + AV_INPUT_BUFFER_PADDING_SIZE);
    if (!buf) {
        griffon_clear_request_state(c);
        c->sub1_status = S5M2_GRIFFON_REQ_ERR_NO_FRAME;
        return;
    }
    if (address_space_read(&address_space_memory, in_start,
                           MEMTXATTRS_UNSPECIFIED, buf, len) != MEMTX_OK) {
        griffon_clear_request_state(c);
        c->sub1_status = S5M2_GRIFFON_REQ_ERR_INVALID_INPUT;
        return;
    }
    memset(buf + len, 0, AV_INPUT_BUFFER_PADDING_SIZE);

    uint64_t hash = griffon_hash_sample(buf, len);

    if (g->trace && g->trace_count < g->trace_limit) {
        g->trace_count++;
        fprintf(stderr, "GRIFFON%u SUB1 bitstream pa=0x%" HWADDR_PRIx " len=0x%x (%u) head=",
                c->core_idx, in_start, len, len);
        uint32_t dump_n = MIN(len, 32U);
        for (uint32_t i = 0; i < dump_n; i++) {
            fprintf(stderr, "%02x", buf[i]);
        }
        fprintf(stderr, "\n");
    }

    /*
     * Firmware submits the exact same IDR buffer for Sub1 header-parse (cmd=0x100)
     * and then Sub1 frame-decode (cmd=0x700). Only reuse the decoded frame when
     * the address, length, and content hash match the current valid request.
     */
    if (c->has_frame && c->sub1_status == S5M2_GRIFFON_REQ_OK &&
        in_start == c->last_in_pa && len == c->last_in_len &&
        hash == c->last_in_hash) {
        if (g->trace && g->trace_count < g->trace_limit) {
            g->trace_count++;
            fprintf(stderr, "GRIFFON%u SUB1 reuse cached frame #%u (%ux%u %ubpp)\n",
                    c->core_idx, c->decoded_frames, c->dec_width, c->dec_height,
                    c->dec_bitdepth);
        }
        return;
    }

    /* New request: discard any previous frame & header metadata before decoding. */
    griffon_clear_request_state(c);

    uint32_t first_sc = len;
    enum AVCodecID codec_id = griffon_detect_annexb(buf, len, &first_sc);
    if (first_sc >= len) {
        if (griffon_try_convert_len_prefixed(buf, len)) {
            codec_id = griffon_detect_annexb(buf, len, &first_sc);
        }
    }
    if (first_sc >= len) {
        c->sub1_status = S5M2_GRIFFON_REQ_ERR_INVALID_INPUT;
        return;
    }
    if (codec_id == AV_CODEC_ID_NONE) {
        if (c->active_codec_id != AV_CODEC_ID_NONE) {
            codec_id = (enum AVCodecID)c->active_codec_id;
        } else {
            codec_id = AV_CODEC_ID_H264;
        }
    }

    if (!griffon_ensure_decoder(c, codec_id)) {
        c->sub1_status = S5M2_GRIFFON_REQ_ERR_NO_FRAME;
        return;
    }

    AVCodecContext *ctx = c->av_ctx;
    AVFrame *frame = c->av_frame;
    AVPacket *pkt = c->av_pkt;

    av_packet_unref(pkt);
    pkt->data = buf + first_sc;
    pkt->size = (int)(len - first_sc);

    int ret = avcodec_send_packet(ctx, pkt);
    if (ret < 0) {
        if (g->trace && g->trace_count < g->trace_limit) {
            g->trace_count++;
            fprintf(stderr, "GRIFFON%u avcodec_send_packet(codec=%d, off=0x%x, sz=%d) -> %d\n",
                    c->core_idx, (int)codec_id, first_sc, pkt->size, ret);
        }
        avcodec_flush_buffers(ctx);
        c->sub1_status = S5M2_GRIFFON_REQ_ERR_INVALID_INPUT;
        return;
    }

    ret = avcodec_receive_frame(ctx, frame);
    if (ret == AVERROR(EAGAIN)) {
        /* Drain single-IDR thumbnail/preview if SPS requests reorder buffering. */
        if (avcodec_send_packet(ctx, NULL) == 0) {
            ret = avcodec_receive_frame(ctx, frame);
        }
        avcodec_flush_buffers(ctx);
    }

    if (ret == 0) {
        griffon_record_frame_meta(c, frame);
        c->last_in_pa = in_start;
        c->last_in_len = len;
        c->last_in_hash = hash;
        c->sub1_status = S5M2_GRIFFON_REQ_OK;
        if (g->trace && g->trace_count < g->trace_limit) {
            g->trace_count++;
            fprintf(stderr,
                    "GRIFFON%u LIBAVCODEC DECODED frame#%u codec=%s %ux%u fmt=%s (%ubpp) "
                    "Y[0..3]=%02x %02x %02x %02x\n",
                    c->core_idx, c->decoded_frames,
                    avcodec_get_name(codec_id), c->dec_width, c->dec_height,
                    av_get_pix_fmt_name(frame->format) ?: "?", c->dec_bitdepth,
                    frame->data[0][0], frame->data[0][1],
                    frame->data[0][2], frame->data[0][3]);
        }
    } else {
        griffon_clear_request_state(c);
        c->sub1_status = S5M2_GRIFFON_REQ_ERR_NO_FRAME;
        if (g->trace && g->trace_count < g->trace_limit) {
            g->trace_count++;
            fprintf(stderr, "GRIFFON%u avcodec_receive_frame(codec=%s) -> %d\n",
                    c->core_idx, avcodec_get_name(codec_id), ret);
        }
    }
}

static void griffon_sub0_writeback(S5M2GriffonCore *c)
{
    S5M2Griffon *g = c->parent;
    AVFrame *frame = c->av_frame;

    if (!c->has_frame || c->sub1_status != S5M2_GRIFFON_REQ_OK ||
        !frame || !frame->data[0] || frame->width <= 0 || frame->height <= 0) {
        c->sub0_status = (c->sub1_status != S5M2_GRIFFON_REQ_OK) ?
                         c->sub1_status : S5M2_GRIFFON_REQ_ERR_NO_FRAME;
        return;
    }

    uint32_t hi = GREG(c, G_SUB0_ADDR_HI);
    hwaddr y_out  = (((hwaddr)(hi & 7U)) << 32) | GREG(c, G_SUB0_Y_LO);
    hwaddr uv_out = (((hwaddr)((hi >> 4) & 7U)) << 32) | GREG(c, G_SUB0_UV_LO);

    uint32_t w = (uint32_t)frame->width;
    uint32_t h = (uint32_t)frame->height;
    uint32_t aligned_h = (h + 15U) & ~15U;

    if (y_out == 0 || uv_out <= y_out || aligned_h == 0) {
        c->sub0_status = S5M2_GRIFFON_REQ_ERR_INVALID_INPUT;
        return;
    }

    uint64_t y_plane_bytes = uv_out - y_out;
    uint64_t y_stride = 0;
    uint32_t stride_units = GREG(c, G_SUB0_OUT_STRIDE) & 0xffffU;
    if (stride_units != 0 && stride_units != 0x0fffU) {
        uint64_t cand = (uint64_t)stride_units * 64ULL;
        if (cand >= w && cand <= 16384U && cand * h <= y_plane_bytes) {
            y_stride = cand;
        }
    }
    if (!y_stride) {
        if ((y_plane_bytes % aligned_h) == 0 && (y_plane_bytes / aligned_h) >= w) {
            y_stride = y_plane_bytes / aligned_h;
        } else if ((y_plane_bytes % h) == 0 && (y_plane_bytes / h) >= w) {
            y_stride = y_plane_bytes / h;
        } else {
            y_stride = y_plane_bytes / aligned_h;
        }
    }
    if (y_stride < w || y_stride > 16384U) {
        if (g->trace && g->trace_count < g->trace_limit) {
            g->trace_count++;
            fprintf(stderr, "GRIFFON%u SUB0 skip writeback: bad stride %" PRIu64
                    " (y=0x%" HWADDR_PRIx " uv=0x%" HWADDR_PRIx " %ux%u)\n",
                    c->core_idx, y_stride, y_out, uv_out, w, h);
        }
        c->sub0_status = S5M2_GRIFFON_REQ_ERR_INVALID_INPUT;
        return;
    }

    uint32_t y_rows = (uint32_t)MIN((uint64_t)aligned_h, y_plane_bytes / y_stride);
    uint32_t uv_rows = (y_rows >= aligned_h) ? (aligned_h / 2U) : (h / 2U);
    uint64_t uv_plane_bytes = y_stride * uv_rows;
    if (!griffon_range_is_ram(y_out, y_stride * y_rows, true) ||
        !griffon_range_is_ram(uv_out, uv_plane_bytes, true)) {
        if (g->trace && g->trace_count < g->trace_limit) {
            g->trace_count++;
            fprintf(stderr, "GRIFFON%u SUB0 skip writeback: output not RAM "
                    "y=0x%" HWADDR_PRIx " uv=0x%" HWADDR_PRIx "\n",
                    c->core_idx, y_out, uv_out);
        }
        c->sub0_status = S5M2_GRIFFON_REQ_ERR_INVALID_INPUT;
        return;
    }

    g_autofree uint8_t *row_buf = g_try_malloc(w);
    if (!row_buf) {
        c->sub0_status = S5M2_GRIFFON_REQ_ERR_NO_FRAME;
        return;
    }

    bool wrote = false;
    if (frame->format == AV_PIX_FMT_YUV420P ||
        frame->format == AV_PIX_FMT_YUVJ420P) {
        for (uint32_t y = 0; y < y_rows; y++) {
            uint32_t sy = y < h ? y : h - 1U;
            const uint8_t *src = frame->data[0] + (size_t)sy * frame->linesize[0];
            address_space_write(&address_space_memory, y_out + (hwaddr)y * y_stride,
                                MEMTXATTRS_UNSPECIFIED, src, w);
        }
        uint32_t ch = h / 2U;
        uint32_t cw = w / 2U;
        for (uint32_t cy = 0; cy < uv_rows; cy++) {
            uint32_t scy = cy < ch ? cy : ch - 1U;
            const uint8_t *su = frame->data[1] + (size_t)scy * frame->linesize[1];
            const uint8_t *sv = frame->data[2] + (size_t)scy * frame->linesize[2];
            for (uint32_t cx = 0; cx < cw; cx++) {
                row_buf[cx * 2U]     = su[cx];
                row_buf[cx * 2U + 1] = sv[cx];
            }
            address_space_write(&address_space_memory, uv_out + (hwaddr)cy * y_stride,
                                MEMTXATTRS_UNSPECIFIED, row_buf, cw * 2U);
        }
        wrote = true;
    } else if (frame->format == AV_PIX_FMT_NV12) {
        for (uint32_t y = 0; y < y_rows; y++) {
            uint32_t sy = y < h ? y : h - 1U;
            const uint8_t *src = frame->data[0] + (size_t)sy * frame->linesize[0];
            address_space_write(&address_space_memory, y_out + (hwaddr)y * y_stride,
                                MEMTXATTRS_UNSPECIFIED, src, w);
        }
        uint32_t ch = h / 2U;
        for (uint32_t cy = 0; cy < uv_rows; cy++) {
            uint32_t scy = cy < ch ? cy : ch - 1U;
            const uint8_t *src = frame->data[1] + (size_t)scy * frame->linesize[1];
            address_space_write(&address_space_memory, uv_out + (hwaddr)cy * y_stride,
                                MEMTXATTRS_UNSPECIFIED, src, w);
        }
        wrote = true;
    } else if (frame->format == AV_PIX_FMT_YUV420P10LE) {
        /* Downshift 10-bit samples (>> 2) to 8-bit NV12 for initial bring-up. */
        for (uint32_t y = 0; y < y_rows; y++) {
            uint32_t sy = y < h ? y : h - 1U;
            const uint16_t *src = (const uint16_t *)(frame->data[0] +
                                  (size_t)sy * frame->linesize[0]);
            for (uint32_t x = 0; x < w; x++) {
                row_buf[x] = (uint8_t)(src[x] >> 2);
            }
            address_space_write(&address_space_memory, y_out + (hwaddr)y * y_stride,
                                MEMTXATTRS_UNSPECIFIED, row_buf, w);
        }
        uint32_t ch = h / 2U;
        uint32_t cw = w / 2U;
        for (uint32_t cy = 0; cy < uv_rows; cy++) {
            uint32_t scy = cy < ch ? cy : ch - 1U;
            const uint16_t *su = (const uint16_t *)(frame->data[1] +
                                 (size_t)scy * frame->linesize[1]);
            const uint16_t *sv = (const uint16_t *)(frame->data[2] +
                                 (size_t)scy * frame->linesize[2]);
            for (uint32_t cx = 0; cx < cw; cx++) {
                row_buf[cx * 2U]     = (uint8_t)(su[cx] >> 2);
                row_buf[cx * 2U + 1] = (uint8_t)(sv[cx] >> 2);
            }
            address_space_write(&address_space_memory, uv_out + (hwaddr)cy * y_stride,
                                MEMTXATTRS_UNSPECIFIED, row_buf, cw * 2U);
        }
        wrote = true;
    }

    if (wrote) {
        c->sub0_writes++;
        c->sub0_status = S5M2_GRIFFON_REQ_OK;
        if (g->trace && g->trace_count < g->trace_limit) {
            uint8_t y_sample[4] = { 0 };
            uint8_t uv_sample[4] = { 0 };
            address_space_read(&address_space_memory,
                               y_out + (hwaddr)(h / 2U) * y_stride + (w / 2U),
                               MEMTXATTRS_UNSPECIFIED, y_sample, sizeof(y_sample));
            address_space_read(&address_space_memory,
                               uv_out + (hwaddr)(h / 4U) * y_stride + (w / 2U),
                               MEMTXATTRS_UNSPECIFIED, uv_sample, sizeof(uv_sample));
            g->trace_count++;
            fprintf(stderr,
                    "GRIFFON%u SUB0 WRITEBACK#%u %ux%u (y_rows=%u uv_rows=%u) stride=%" PRIu64
                    " fmt=%s y_out=0x%" HWADDR_PRIx " uv_out=0x%" HWADDR_PRIx
                    " mid_Y=%02x%02x%02x%02x mid_UV=%02x%02x%02x%02x\n",
                    c->core_idx, c->sub0_writes, w, h, y_rows, uv_rows, y_stride,
                    av_get_pix_fmt_name(frame->format) ?: "?", y_out, uv_out,
                    y_sample[0], y_sample[1], y_sample[2], y_sample[3],
                    uv_sample[0], uv_sample[1], uv_sample[2], uv_sample[3]);
        }
    } else {
        c->sub0_status = S5M2_GRIFFON_REQ_ERR_NO_FRAME;
    }
}

#else

static void griffon_clear_request_state(S5M2GriffonCore *c)
{
    c->has_frame = false;
    c->dec_width = 0;
    c->dec_height = 0;
    c->dec_bitdepth = 0;
    c->last_in_pa = 0;
    c->last_in_len = 0;
    c->last_in_hash = 0;
}

static void griffon_ffmpeg_reset_core(S5M2GriffonCore *c)
{
    c->active_codec_id = 0;
    griffon_clear_request_state(c);
    c->sub1_status = S5M2_GRIFFON_REQ_ERR_NO_BACKEND;
    c->sub0_status = S5M2_GRIFFON_REQ_ERR_NO_BACKEND;
}

static void griffon_sub1_decode(S5M2GriffonCore *c, uint32_t cmd_val)
{
    (void)cmd_val;
    griffon_clear_request_state(c);
    c->sub1_status = S5M2_GRIFFON_REQ_ERR_NO_BACKEND;
}

static void griffon_sub0_writeback(S5M2GriffonCore *c)
{
    c->sub0_status = S5M2_GRIFFON_REQ_ERR_NO_BACKEND;
}

#endif /* S5M2_HAVE_FFMPEG */

static void griffon_update_sub0_irq(S5M2GriffonCore *c)
{
    uint32_t stat = GREG(c, G_SUB0_IRQ_STAT) & 0xffffU;
    uint32_t mask = GREG(c, G_SUB0_IRQ_MASK) & 0xffffU;
    bool pending = (stat & mask) != 0;
    qemu_set_irq(c->irq[0], pending);
}

static void griffon_update_sub1_irq(S5M2GriffonCore *c)
{
    uint32_t stat = GREG(c, G_SUB1_IRQ_STAT) & 0xffffU;
    uint32_t mask = GREG(c, G_SUB1_IRQ_MASK) & 0xffffU;
    bool pending = (stat & mask) != 0;
    qemu_set_irq(c->irq[1], pending);
}

static void griffon_sub0_complete_cb(void *opaque)
{
    S5M2GriffonCore *c = opaque;
    S5M2Griffon *g = c->parent;

    if (c->sub0_status == S5M2_GRIFFON_REQ_OK) {
        /* Normal Sub0 completion: status=0 (OK), bit 21 progressive, result=0, stat2=0. */
        GREG(c, G_SUB0_STATUS) = G_STATUS_OK;
        GREG(c, G_SUB0_HDR_FLAGS) = BIT(21);
        GREG(c, G_SUB0_RESULT) = G_RESULT_OK;
        GREG(c, G_SUB0_IRQ_STAT2) = 0;
    } else {
        GREG(c, G_SUB0_STATUS) = griffon_status_reg(c->sub0_status);
        GREG(c, G_SUB0_HDR_FLAGS) = 0;
        GREG(c, G_SUB0_RESULT) = G_RESULT_ERR;
        GREG(c, G_SUB0_IRQ_STAT2) = 0;
    }
    GREG(c, G_SUB0_IRQ_STAT) |= G_IRQ_DONE_BIT;

    if (g->trace && g->trace_count < g->trace_limit) {
        g->trace_count++;
        fprintf(stderr,
                "GRIFFON%u SUB0 COMPLETE: st=%u +0x4010=0x%08x +0x4024=0x%08x +0x0084=0x%08x mask=0x%08x -> irq=%d\n",
                c->core_idx, (unsigned)c->sub0_status, GREG(c, G_SUB0_STATUS),
                GREG(c, G_SUB0_RESULT), GREG(c, G_SUB0_IRQ_STAT), GREG(c, G_SUB0_IRQ_MASK),
                (int)((GREG(c, G_SUB0_IRQ_STAT) & GREG(c, G_SUB0_IRQ_MASK) & 0xffffU) != 0));
    }
    griffon_update_sub0_irq(c);
}

static void griffon_sub1_complete_cb(void *opaque)
{
    S5M2GriffonCore *c = opaque;
    S5M2Griffon *g = c->parent;

    if (c->sub1_status == S5M2_GRIFFON_REQ_OK && c->has_frame &&
        c->dec_width > 0 && c->dec_height > 0) {
        uint32_t w = c->dec_width;
        uint32_t h = c->dec_height;
        uint32_t bd = (c->dec_bitdepth >= 8U && c->dec_bitdepth <= 12U) ?
                      c->dec_bitdepth : 8U;
        uint32_t w_mb = ((w + 15U) / 16U) - 1U;
        uint32_t h_mb = ((h + 15U) / 16U) - 1U;

        /*
         * Normal Sub1 completion status & dynamically derived header metadata:
         * - +0x8010 = 0 (status OK), +0x8024 = 0 (normal completion)
         * - +0x8014: bit 21 = 1 (progressive frame), bits [18:16] = 7 (SPS/PPS/slice)
         * - +0x8104: [31:24]=align16(w)/16-1, [23:16]=align16(h)/16-1, [7:4]=bd-4
         * - +0x813C: bit 7 = 0 (progressive / frame_mbs_only=1; bit 7=1 selects
         *   interlaced 2-field mode in FUN_11F481CE0 -> FUN_11F47F930!)
         * - +0x81B8: bit 29 = 1 (progressive scan mode)
         * - +0x85B0 / +0x85B8: consumed / Sub1->Sub0 intermediate byte counts
         */
        GREG(c, G_SUB1_STATUS) = G_STATUS_OK;
        GREG(c, G_SUB1_HDR_FLAGS) = BIT(21) | 0x00070000U;
        GREG(c, G_SUB1_RESULT) = G_RESULT_OK;
        GREG(c, G_SUB1_PIC_SIZE) = ((w_mb & 0xffU) << 24) |
                                   ((h_mb & 0xffU) << 16) |
                                   (((bd - 4U) & 0xfU) << 4);
        GREG(c, G_SUB1_HDR_INFO) = 0;
        GREG(c, G_SUB1_SCAN_MODE) = BIT(29);
        GREG(c, G_SUB1_OUT_BYTES) = c->last_in_len;
        GREG(c, G_SUB1_INT_BYTES) = 0x2000U;
    } else {
        GREG(c, G_SUB1_STATUS) = griffon_status_reg(c->sub1_status);
        GREG(c, G_SUB1_HDR_FLAGS) = 0;
        GREG(c, G_SUB1_RESULT) = G_RESULT_ERR;
        GREG(c, G_SUB1_PIC_SIZE) = 0;
        GREG(c, G_SUB1_HDR_INFO) = 0;
        GREG(c, G_SUB1_SCAN_MODE) = 0;
        GREG(c, G_SUB1_OUT_BYTES) = 0;
        GREG(c, G_SUB1_INT_BYTES) = 0;
    }
    GREG(c, G_SUB1_IRQ_STAT) |= G_IRQ_DONE_BIT;

    if (g->trace && g->trace_count < g->trace_limit) {
        g->trace_count++;
        fprintf(stderr,
                "GRIFFON%u SUB1 COMPLETE: st=%u +0x8010=0x%08x +0x8024=0x%08x +0x00e4=0x%08x mask=0x%08x +0x8104=0x%08x -> irq=%d\n",
                c->core_idx, (unsigned)c->sub1_status, GREG(c, G_SUB1_STATUS),
                GREG(c, G_SUB1_RESULT), GREG(c, G_SUB1_IRQ_STAT), GREG(c, G_SUB1_IRQ_MASK),
                GREG(c, G_SUB1_PIC_SIZE),
                (int)((GREG(c, G_SUB1_IRQ_STAT) & GREG(c, G_SUB1_IRQ_MASK) & 0xffffU) != 0));
    }
    griffon_update_sub1_irq(c);
}

void s5m2_griffon_raise_sub0_irq(S5M2Griffon *g, unsigned core,
                                 uint32_t status_bits)
{
    if (core >= S5M2_GRIFFON_NUM_CORES) {
        return;
    }
    GREG(&g->cores[core], G_SUB0_IRQ_STAT) |= status_bits;
    griffon_update_sub0_irq(&g->cores[core]);
}

void s5m2_griffon_raise_sub1_irq(S5M2Griffon *g, unsigned core,
                                 uint32_t status_bits)
{
    if (core >= S5M2_GRIFFON_NUM_CORES) {
        return;
    }
    GREG(&g->cores[core], G_SUB1_IRQ_STAT) |= status_bits;
    griffon_update_sub1_irq(&g->cores[core]);
}

static void griffon_dump_nonzero(S5M2Griffon *g, S5M2GriffonCore *c,
                                 unsigned core_idx, const char *tag,
                                 hwaddr start, hwaddr end, bool skip_if_empty)
{
    bool any = false;

    if (g->trace_count >= g->trace_limit) {
        return;
    }
    for (hwaddr off = start; off < end; off += 4) {
        if (GREG(c, off) != 0) {
            any = true;
            break;
        }
    }
    if (!any && skip_if_empty) {
        return;
    }
    g->trace_count++;
    fprintf(stderr, "GRIFFON%u %s snapshot [+0x%04" HWADDR_PRIx "..+0x%04"
            HWADDR_PRIx "]:\n", core_idx, tag, start, end);
    for (hwaddr off = start; off < end && g->trace_count < g->trace_limit; off += 4) {
        uint32_t v = GREG(c, off);
        if (v != 0) {
            g->trace_count++;
            fprintf(stderr, "  GRIFFON%u +0x%04" HWADDR_PRIx " = 0x%08x\n",
                    core_idx, off, v);
        }
    }
}

static uint64_t griffon_read(void *opaque, hwaddr off, unsigned size)
{
    S5M2Griffon *g = opaque;
    unsigned core_idx = off / S5M2_GRIFFON_CORE_SIZE;
    hwaddr reg_off = off % S5M2_GRIFFON_CORE_SIZE;
    uint32_t val;

    if (core_idx >= S5M2_GRIFFON_NUM_CORES ||
        reg_off + sizeof(uint32_t) > S5M2_GRIFFON_CORE_SIZE) {
        return 0;
    }

    val = GREG(&g->cores[core_idx], reg_off);

    if (g->trace && g->trace_count < g->trace_limit &&
        (reg_off == G_SUB0_KICK_RST || reg_off == G_SUB1_KICK_RST ||
         reg_off == G_SUB0_IRQ_STAT || reg_off == G_SUB1_IRQ_STAT ||
         reg_off == G_SUB0_IRQ_STAT2 || reg_off == G_TOP_STATUS ||
         reg_off == G_SUB0_CMD_GO   || reg_off == G_SUB1_CMD_GO   ||
         (reg_off >= 0x4000 && reg_off < 0x4600) ||
         (reg_off >= 0x8000 && reg_off < 0x8600))) {
        g->trace_count++;
        fprintf(stderr, "GRIFFON%u rd +0x%04" HWADDR_PRIx " -> 0x%08x\n",
                core_idx, reg_off, val);
    }

    return val;
}

static void griffon_write(void *opaque, hwaddr off, uint64_t value,
                          unsigned size)
{
    S5M2Griffon *g = opaque;
    unsigned core_idx = off / S5M2_GRIFFON_CORE_SIZE;
    hwaddr reg_off = off % S5M2_GRIFFON_CORE_SIZE;
    S5M2GriffonCore *c;
    uint32_t val = (uint32_t)value;

    if (core_idx >= S5M2_GRIFFON_NUM_CORES ||
        reg_off + sizeof(uint32_t) > S5M2_GRIFFON_CORE_SIZE) {
        return;
    }

    c = &g->cores[core_idx];

    if (g->trace && g->trace_count < g->trace_limit) {
        g->trace_count++;
        fprintf(stderr, "GRIFFON%u wr +0x%04" HWADDR_PRIx " = 0x%08x\n",
                core_idx, reg_off, val);
    }

    switch (reg_off) {
    case G_SUB0_KICK_RST:
        /* Bit 1 auto-clears immediately so while (*reg & 0x2) completes. */
        if (val & BIT(1)) {
            timer_del(&c->sub0_timer);
        }
        GREG(c, reg_off) = val & ~BIT(1);
        return;

    case G_SUB1_KICK_RST:
        /*
         * Bit 0 auto-clears immediately so while (*reg & 0x1) completes.
         * Firmware kicks +0x00a8 after Sub1 completes and before launching Sub0,
         * so only cancel a pending Sub1 timer here without discarding the
         * decoded frame handed off to Sub0.
         */
        if (val & BIT(0)) {
            timer_del(&c->sub1_timer);
        }
        GREG(c, reg_off) = val & ~BIT(0);
        return;

    case G_SUB0_IRQ_MASK:
        GREG(c, reg_off) = val;
        griffon_update_sub0_irq(c);
        return;

    case G_SUB0_IRQ_STAT:
        /* W1C: clear bits written as 1 and drop IRQ line when cleared. */
        GREG(c, reg_off) &= ~val;
        if (g->trace && g->trace_count < g->trace_limit) {
            g->trace_count++;
            fprintf(stderr, "GRIFFON%u SUB0 IRQ W1C: wr=0x%08x -> +0x0084=0x%08x\n",
                    core_idx, val, GREG(c, reg_off));
        }
        griffon_update_sub0_irq(c);
        return;

    case G_SUB1_IRQ_MASK:
        GREG(c, reg_off) = val;
        griffon_update_sub1_irq(c);
        return;

    case G_SUB1_IRQ_STAT:
        /* W1C: clear bits written as 1 and drop IRQ line when cleared. */
        GREG(c, reg_off) &= ~val;
        if (g->trace && g->trace_count < g->trace_limit) {
            g->trace_count++;
            fprintf(stderr, "GRIFFON%u SUB1 IRQ W1C: wr=0x%08x -> +0x00e4=0x%08x\n",
                    core_idx, val, GREG(c, reg_off));
        }
        griffon_update_sub1_irq(c);
        return;

    case G_SUB1_CMD_GO:
        GREG(c, reg_off) = val;
        if (g->trace && g->trace_count < g->trace_limit) {
            g->trace_count++;
            fprintf(stderr, "GRIFFON%u SUB1 CMD_GO triggered: cmd=0x%08x\n",
                    core_idx, val);
            griffon_dump_nonzero(g, c, core_idx, "TOP", 0x0000, 0x0400, false);
            griffon_dump_nonzero(g, c, core_idx, "SUB1", 0x8000, 0x9000, false);
        }
        if ((val & G_CMD_TRIGGER_MASK) != 0) {
            griffon_sub1_decode(c, val);
            timer_mod_ns(&c->sub1_timer,
                         qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                         G_COMPLETE_DELAY_NS);
        }
        return;

    case G_SUB0_CMD_GO:
        GREG(c, reg_off) = val;
        if (g->trace && g->trace_count < g->trace_limit) {
            g->trace_count++;
            fprintf(stderr, "GRIFFON%u SUB0 CMD_GO triggered: cmd=0x%08x\n",
                    core_idx, val);
            griffon_dump_nonzero(g, c, core_idx, "TOP", 0x0000, 0x0400, false);
            griffon_dump_nonzero(g, c, core_idx, "TOP_EXT", 0x0400, 0x4000, true);
            griffon_dump_nonzero(g, c, core_idx, "SUB0", 0x4000, 0x8000, false);
            griffon_dump_nonzero(g, c, core_idx, "SUB1", 0x8000,
                                 S5M2_GRIFFON_CORE_SIZE, true);
        }
        if ((val & G_CMD_TRIGGER_MASK) != 0) {
            griffon_sub0_writeback(c);
            timer_mod_ns(&c->sub0_timer,
                         qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                         G_COMPLETE_DELAY_NS);
        }
        return;

    default:
        GREG(c, reg_off) = val;
        break;
    }
}

static const MemoryRegionOps griffon_ops = {
    .read = griffon_read,
    .write = griffon_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl  = { .min_access_size = 4, .max_access_size = 4 },
};

static void griffon_reset(void *opaque)
{
    S5M2Griffon *g = opaque;

    for (unsigned core = 0; core < S5M2_GRIFFON_NUM_CORES; core++) {
        S5M2GriffonCore *c = &g->cores[core];
        timer_del(&c->sub0_timer);
        timer_del(&c->sub1_timer);
        griffon_ffmpeg_reset_core(c);
        memset(c->regs, 0, sizeof(c->regs));
        for (unsigned i = 0; i < S5M2_GRIFFON_IRQS_PER_CORE; i++) {
            qemu_set_irq(c->irq[i], 0);
        }
    }
}

void s5m2_griffon_init(S5M2Griffon *g, Object *owner, MemoryRegion *sysmem,
                       hwaddr base, qemu_irq irqs[S5M2_GRIFFON_TOTAL_IRQS])
{
    for (unsigned core = 0; core < S5M2_GRIFFON_NUM_CORES; core++) {
        S5M2GriffonCore *c = &g->cores[core];
        c->parent = g;
        c->core_idx = core;
        for (unsigned i = 0; i < S5M2_GRIFFON_IRQS_PER_CORE; i++) {
            c->irq[i] = irqs[core * S5M2_GRIFFON_IRQS_PER_CORE + i];
        }
        timer_init_ns(&c->sub0_timer, QEMU_CLOCK_VIRTUAL,
                      griffon_sub0_complete_cb, c);
        timer_init_ns(&c->sub1_timer, QEMU_CLOCK_VIRTUAL,
                      griffon_sub1_complete_cb, c);
    }
    g->trace = getenv("S5M2_CODEC_TRACE") != NULL ||
               getenv("S5M2_GRIFFON_TRACE") != NULL;
    g->trace_limit = getenv("S5M2_CODEC_TRACE_MAX") ?
                     (unsigned)atoi(getenv("S5M2_CODEC_TRACE_MAX")) : 20000;
    memory_region_init_io(&g->mmio, owner, &griffon_ops, g, "s5m2.griffon",
                          S5M2_GRIFFON_NUM_CORES * S5M2_GRIFFON_CORE_SIZE);
    memory_region_add_subregion_overlap(sysmem, base, &g->mmio, 1);
    qemu_register_reset(griffon_reset, g);
}
