/* H.264 for the web viewer, without hardware:
 *  - Annex-B NAL splitting and SPS parsing
 *  - access units from whole buffers and from a byte stream in random chunks
 *  - fragmented MP4 from a real libx264 stream, checked with ffprobe/ffmpeg
 *    (skipped when ffmpeg is not installed)
 *  - the V4L2 encoder (h264_enc.c) against a fake bcm2835-codec device:
 *    padded lines (bytesperline 768, as on a Zero 2W), headers in their own buffer, key frames
 *    on request */
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <linux/videodev2.h>

#include "common.h"
#include "h264.h"
#include "h264_enc.h"

int g_verbose = 0;
atomic_bool g_running = true;

static int failures;
#define CHECK(c, ...) do { const bool ok_ = (c); if (!ok_) failures++; printf("  %s", ok_ ? "ok:   " : "FAIL: "); \
                           printf(__VA_ARGS__); printf("\n"); } while (0)

static uint64_t rng = 0x12345678abcdefull;
static unsigned rnd(unsigned n)
{
    rng ^= rng << 13;
    rng ^= rng >> 7;
    rng ^= rng << 17;
    return (unsigned)(rng % n);
}

/* ------------------------------------------------------------ NAL units */

static void test_nal(void)
{
    printf("NAL units\n");
    static const uint8_t b[] = {0, 0, 0, 1, 0x67, 1, 2, 0, 0, 1, 0x68, 3, 0, 0, 0, 0, 1, 0x65, 4, 5, 6, 0, 0};
    size_t pos = 0, len;
    const uint8_t *nal;
    int n = 0;
    size_t lens[4] = {0};
    int types[4] = {0};
    while (h264_next_nal(b, sizeof(b), &pos, &nal, &len) && n < 4) {
        lens[n] = len;
        types[n] = nal[0] & 31;
        n++;
    }
    CHECK(n == 3 && types[0] == 7 && types[1] == 8 && types[2] == 5, "3 NALs, types 7 8 5 (got %d)", n);
    CHECK(lens[0] == 3 && lens[1] == 2 && lens[2] == 4, "lengths without start codes and trailing zeros");
    pos = 0;
    static const uint8_t none[] = {1, 2, 3, 0, 0};
    CHECK(!h264_next_nal(none, sizeof(none), &pos, &nal, &len), "no start code: no NAL");
}

/* ------------------------------------------------------------ AUs */

typedef struct {
    int n, keys;
    int key_at[16];
    bytes_t all;        /* concatenated AUs */
    size_t off[512];
    bool key[512];
} aus_t;

static void collect(void *ctx, const uint8_t *au, size_t n, bool key)
{
    aus_t *a = ctx;
    if (a->n < 512) {
        a->off[a->n] = a->all.n;
        a->key[a->n] = key;
    }
    if (key && a->keys < 16)
        a->key_at[a->keys] = a->n;
    a->keys += key;
    a->n++;
    bytes_put(&a->all, au, n);
}

static uint8_t *read_file(const char *p, size_t *n)
{
    FILE *f = fopen(p, "rb");
    if (!f)
        return NULL;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *b = malloc((size_t)sz + 1);
    *n = fread(b, 1, (size_t)sz, f);
    fclose(f);
    return b;
}

static bool run_out(const char *cmd, char *out, size_t n)
{
    FILE *p = popen(cmd, "r");
    if (!p)
        return false;
    size_t got = fread(out, 1, n - 1, p);
    out[got] = 0;
    return pclose(p) == 0;
}

static char g_dir[64];

/* A real stream from libx264 (AUD + repeated headers, like the ffmpeg backend). */
static uint8_t *make_stream(int w, int h, size_t *n)
{
    char path[128], cmd[512];
    snprintf(path, sizeof(path), "%s/x%d.h264", g_dir, h);
    snprintf(cmd, sizeof(cmd),
             "ffmpeg -hide_banner -loglevel error -y -f lavfi -i testsrc=size=%dx%d:rate=30 -t 2 -pix_fmt yuv420p "
             "-c:v libx264 -preset ultrafast -tune zerolatency -profile:v high -g 30 -b:v 3000k "
             "-x264-params aud=1:repeat-headers=1 -f h264 %s",
             w, h, path);
    if (system(cmd))
        return NULL;
    return read_file(path, n);
}

static void test_stream(int w, int h)
{
    printf("libx264 %dx%d -> access units -> fragmented MP4\n", w, h);
    size_t n;
    uint8_t *es = make_stream(w, h, &n);
    if (!es) {
        printf("  skipped (no ffmpeg with libx264)\n");
        return;
    }

    /* byte stream in random chunks */
    h264_au_t as;
    h264_au_init(&as, true);
    aus_t a = {0};
    for (size_t o = 0; o < n;) {
        size_t c = 1 + rnd(o < 1000 ? 7 : 6000);
        if (c > n - o)
            c = n - o;
        h264_au_feed(&as, es + o, c, collect, &a);
        o += c;
    }
    /* the last picture completes with the next start code: an AUD flushes it */
    static const uint8_t aud[] = {0, 0, 0, 1, 0x09, 0xf0};
    h264_au_feed(&as, aud, sizeof(aud), collect, &a);
    h264_au_feed(&as, aud, sizeof(aud), collect, &a);
    CHECK(a.n == 60, "stream: 60 pictures (got %d)", a.n);
    CHECK(a.keys == 2 && a.key_at[0] == 0 && a.key_at[1] == 30, "key frames at 0 and 30 (%d keys)", a.keys);
    CHECK(as.sps_len > 4 && as.pps_len > 0, "SPS and PPS kept");

    h264_sps_info_t si = {0};
    CHECK(h264_parse_sps(as.sps, as.sps_len, &si) && si.width == w && si.height == h,
          "SPS says %dx%d", si.width, si.height);
    char codec[24];
    h264_codec_string(as.sps, as.sps_len, codec, sizeof(codec));
    char want_c[24];
    snprintf(want_c, sizeof(want_c), "avc1.%02x%02x%02x", as.sps[1], as.sps[2], as.sps[3]);
    CHECK(!strcmp(codec, want_c), "codec string %s", codec);

    /* the same AUs as whole buffers (V4L2 style), headers in a buffer of their own */
    h264_au_t ab;
    h264_au_init(&ab, false);
    aus_t b = {0};
    for (int i = 0; i < a.n && i < 512; i++) {
        const size_t s = a.off[i], e = i + 1 < a.n ? a.off[i + 1] : a.all.n;
        if (a.key[i]) {
            /* split the key AU: SPS/PPS first, then the rest */
            size_t pos = 0, len, cut = 0;
            const uint8_t *nal;
            while (h264_next_nal(a.all.p + s, e - s, &pos, &nal, &len)) {
                const int t = nal[0] & 31;
                if (t == NAL_SPS || t == NAL_PPS)
                    cut = (size_t)(nal - (a.all.p + s)) + len;
            }
            h264_au_feed(&ab, a.all.p + s, cut, collect, &b);
            h264_au_feed(&ab, a.all.p + s + cut, e - s - cut, collect, &b);
        } else {
            h264_au_feed(&ab, a.all.p + s, e - s, collect, &b);
        }
    }
    CHECK(b.n == a.n && b.keys == a.keys, "buffers: %d pictures, %d keys", b.n, b.keys);
    CHECK(b.all.n == a.all.n && !memcmp(b.all.p, a.all.p, a.all.n), "buffers: the same AUs as the stream");

    /* fMP4 */
    char mp4[128];
    snprintf(mp4, sizeof(mp4), "%s/x%d.mp4", g_dir, h);
    FILE *f = fopen(mp4, "wb");
    bytes_t out = {0};
    CHECK(fmp4_init_segment(&out, as.sps, as.sps_len, as.pps, as.pps_len), "init segment (%zu bytes)", out.n);
    fwrite(out.p, 1, out.n, f);
    int frags = 0;
    for (int i = 0; i < a.n; i++) {
        const size_t s = a.off[i], e = i + 1 < a.n ? a.off[i + 1] : a.all.n;
        if (fmp4_fragment(&out, (uint32_t)i + 1, 1000000ull + (uint64_t)i * 3000, 3000, a.key[i], a.all.p + s,
                          e - s)) {
            fwrite(out.p, 1, out.n, f);
            frags++;
        }
    }
    fclose(f);
    CHECK(frags == a.n, "%d fragments", frags);

    char cmd[512], res[256];
    snprintf(cmd, sizeof(cmd),
             "ffprobe -v error -count_frames -select_streams v:0 -show_entries "
             "stream=codec_name,width,height,nb_read_frames -of csv=p=0 %s",
             mp4);
    char want[64];
    snprintf(want, sizeof(want), "h264,%d,%d,60", w, h);
    const bool ok = run_out(cmd, res, sizeof(res));
    res[strcspn(res, "\r\n")] = 0;
    CHECK(ok && !strcmp(res, want), "ffprobe: %s (want %s)", res, want);
    snprintf(cmd, sizeof(cmd), "ffmpeg -v error -xerror -i %s -f null - 2>&1", mp4);
    CHECK(run_out(cmd, res, sizeof(res)) && res[0] == 0, "ffmpeg decodes it without errors%s%s", res[0] ? ": " : "",
          res);

    bytes_free(&out);
    bytes_free(&a.all);
    bytes_free(&b.all);
    h264_au_free(&as);
    h264_au_free(&ab);
    free(es);
}

/* ------------------------------------------------------------ fake V4L2 encoder */

#define FAKE_MEM (32u << 20)
#define CAP_BASE (8u << 20)
#define CAP_SZ (1u << 20)
#define OUT_STRIDE (1u << 20)   /* page-aligned offsets, like a real driver */

static struct {
    bool present;
    int fd;
    uint8_t *mem;
    unsigned w, h, bpl, sizeimage;
    unsigned nout, ncap;
    bool cap_queued[8];
    int done_out[8], ndone_out;
    int done_cap[8], ndone_cap;
    unsigned cap_used[8];
    bool force, started, cbr;
    int skip_every;         /* drop every n-th picture, like the Pi's rate control on noise */
    int skipped;
    struct timeval ts_in, ts_cap[8];
    int bitrate, iperiod, repeat;
    int pictures, bad_pixels;
    bool streaming;
} fk;

static int fake_cap_take(void)
{
    for (unsigned i = 0; i < fk.ncap; i++)
        if (fk.cap_queued[i]) {
            fk.cap_queued[i] = false;
            return (int)i;
        }
    return -1;
}

static void fake_emit(const uint8_t *d, size_t n)
{
    const int c = fake_cap_take();
    if (c < 0)
        return;
    memcpy(fk.mem + CAP_BASE + (size_t)c * CAP_SZ, d, n);
    fk.cap_used[c] = (unsigned)n;
    fk.ts_cap[c] = fk.ts_in;    /* V4L2_BUF_FLAG_TIMESTAMP_COPY */
    fk.done_cap[fk.ndone_cap++] = c;
}

static uint8_t pix_y(int x, int y) { return (uint8_t)(x + 2 * y); }
static uint8_t pix_u(int x, int y) { return (uint8_t)(3 * x + y + 7); }
static uint8_t pix_v(int x, int y) { return (uint8_t)(x + 5 * y + 100); }

static void fake_encode(int idx)
{
    const uint8_t *p = fk.mem + (size_t)idx * OUT_STRIDE;
    const unsigned cb = fk.bpl / 2;
    const uint8_t *u = p + fk.bpl * fk.h, *v = u + cb * (fk.h / 2);
    for (int k = 0; k < 200; k++) {
        const int x = (int)rnd(fk.w), y = (int)rnd(fk.h), cx = x / 2, cy = y / 2;
        fk.bad_pixels += p[(size_t)y * fk.bpl + x] != pix_y(x, y);
        fk.bad_pixels += u[(size_t)cy * cb + cx] != pix_u(cx, cy);
        fk.bad_pixels += v[(size_t)cy * cb + cx] != pix_v(cx, cy);
    }
    static const uint8_t hdr[] = {0, 0, 0, 1, 0x67, 0x64, 0, 0x1f, 0xac, 0, 0, 0, 1, 0x68, 0xee, 0x3c, 0x80};
    static const uint8_t idr[] = {0, 0, 0, 1, 0x65, 0x88, 0x84, 0x21};
    static const uint8_t pslice[] = {0, 0, 0, 1, 0x41, 0x9a, 0x22};
    fk.pictures++;
    fk.done_out[fk.ndone_out++] = idx;
    if (fk.skip_every && fk.pictures % fk.skip_every == 0 && !fk.force) {
        fk.skipped++;
        return;
    }
    if (!fk.started) {
        fake_emit(hdr, sizeof(hdr));    /* bcm2835: the headers come in a buffer of their own */
        fk.started = true;
        fk.force = true;
    }
    if (fk.force) {
        uint8_t b[64];
        memcpy(b, hdr, sizeof(hdr));
        memcpy(b + sizeof(hdr), idr, sizeof(idr));
        fake_emit(b, sizeof(hdr) + sizeof(idr));
    } else {
        fake_emit(pslice, sizeof(pslice));
    }
    fk.force = false;
}

int __real_open(const char *p, int fl, ...);
int __wrap_open(const char *p, int fl, ...)
{
    if (strncmp(p, "/dev/video", 10) != 0) {
        va_list a;
        va_start(a, fl);
        int m = va_arg(a, int);
        va_end(a);
        return __real_open(p, fl, m);
    }
    if (!fk.present || strcmp(p, "/dev/video11")) {
        errno = ENOENT;
        return -1;
    }
    const int fd = memfd_create("v4l2", MFD_CLOEXEC);
    if (fd < 0 || ftruncate(fd, FAKE_MEM))
        return -1;
    if (fk.mem)
        munmap(fk.mem, FAKE_MEM);
    fk.mem = mmap(NULL, FAKE_MEM, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    fk.fd = fd;
    return fd;
}

int __real_ioctl(int fd, unsigned long req, ...);
int __wrap_ioctl(int fd, unsigned long req, ...)
{
    va_list ap;
    va_start(ap, req);
    void *arg = va_arg(ap, void *);
    va_end(ap);
    if (fd != fk.fd || fd < 0)
        return __real_ioctl(fd, req, arg);
    switch (req) {
    case VIDIOC_QUERYCAP: {
        struct v4l2_capability *c = arg;
        memset(c, 0, sizeof(*c));
        strcpy((char *)c->driver, "bcm2835-codec");
        c->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
        c->capabilities = c->device_caps | V4L2_CAP_DEVICE_CAPS;
        return 0;
    }
    case VIDIOC_ENUM_FMT: {
        struct v4l2_fmtdesc *d = arg;
        if (d->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE && d->index == 0) {
            d->pixelformat = V4L2_PIX_FMT_H264;
            return 0;
        }
        if (d->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE && d->index < 2) {
            d->pixelformat = d->index ? V4L2_PIX_FMT_YUV420 : V4L2_PIX_FMT_NV12;
            return 0;
        }
        errno = EINVAL;
        return -1;
    }
    case VIDIOC_S_FMT: {
        struct v4l2_format *f = arg;
        if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
            fk.w = f->fmt.pix_mp.width;
            fk.h = f->fmt.pix_mp.height;
            fk.bpl = (fk.w + 63) & ~63u;     /* the Pi pads to 64: 720 -> 768 */
            fk.sizeimage = fk.bpl * ((fk.h + 15) & ~15u) * 3 / 2;
            f->fmt.pix_mp.plane_fmt[0].bytesperline = fk.bpl;
            f->fmt.pix_mp.plane_fmt[0].sizeimage = fk.sizeimage;
        } else {
            f->fmt.pix_mp.plane_fmt[0].sizeimage = CAP_SZ;
        }
        return 0;
    }
    case VIDIOC_S_PARM:
        return 0;
    case VIDIOC_S_CTRL: {
        struct v4l2_control *c = arg;
        if (c->id == V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME)
            fk.force = true;
        else if (c->id == V4L2_CID_MPEG_VIDEO_BITRATE_MODE)
            fk.cbr = c->value == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR;
        else if (c->id == V4L2_CID_MPEG_VIDEO_BITRATE)
            fk.bitrate = c->value;
        else if (c->id == V4L2_CID_MPEG_VIDEO_H264_I_PERIOD)
            fk.iperiod = c->value;
        else if (c->id == V4L2_CID_MPEG_VIDEO_REPEAT_SEQ_HEADER)
            fk.repeat = c->value;
        return 0;
    }
    case VIDIOC_REQBUFS: {
        struct v4l2_requestbuffers *r = arg;
        if (r->count > 8)
            r->count = 8;
        if (r->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
            fk.nout = r->count;
        else
            fk.ncap = r->count;
        return 0;
    }
    case VIDIOC_QUERYBUF: {
        struct v4l2_buffer *b = arg;
        const bool out = b->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        b->m.planes[0].length = out ? fk.sizeimage : CAP_SZ;
        b->m.planes[0].m.mem_offset = out ? b->index * OUT_STRIDE : CAP_BASE + b->index * CAP_SZ;
        return 0;
    }
    case VIDIOC_QBUF: {
        struct v4l2_buffer *b = arg;
        if (b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
            fk.cap_queued[b->index] = true;
        } else {
            if (!fk.streaming || b->m.planes[0].bytesused < fk.sizeimage) {
                errno = EINVAL;
                return -1;
            }
            fk.ts_in = b->timestamp;
            fake_encode((int)b->index);
        }
        return 0;
    }
    case VIDIOC_DQBUF: {
        struct v4l2_buffer *b = arg;
        if (b->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
            if (!fk.ndone_out)
                break;
            b->index = (uint32_t)fk.done_out[0];
            memmove(fk.done_out, fk.done_out + 1, sizeof(int) * (size_t)--fk.ndone_out);
            return 0;
        }
        if (!fk.ndone_cap)
            break;
        b->index = (uint32_t)fk.done_cap[0];
        memmove(fk.done_cap, fk.done_cap + 1, sizeof(int) * (size_t)--fk.ndone_cap);
        b->m.planes[0].bytesused = fk.cap_used[b->index];
        b->m.planes[0].data_offset = 0;
        b->flags = 0;
        b->timestamp = fk.ts_cap[b->index];
        return 0;
    }
    case VIDIOC_STREAMON:
        if (fk.cbr) {           /* the Pi: "Failed enabling i/p port, ret -3" */
            errno = ESRCH;
            return -1;
        }
        fk.streaming = true;
        return 0;
    case VIDIOC_STREAMOFF:
        fk.streaming = false;
        return 0;
    default:
        errno = ENOTTY;
        return -1;
    }
    errno = EAGAIN;
    return -1;
}

typedef struct {
    int n, keys, with_sps;
    int key_at[8];
    double t[32];
    bool sps_ok;
} enc_out_t;

static void enc_cb(void *ctx, const h264_out_t *o)
{
    enc_out_t *r = ctx;
    if (r->n < 32)
        r->t[r->n] = o->t;
    if (o->key && r->keys < 8)
        r->key_at[r->keys++] = r->n;
    size_t pos = 0, len;
    const uint8_t *nal;
    while (h264_next_nal(o->au, o->n, &pos, &nal, &len))
        if ((nal[0] & 31) == NAL_SPS) {
            r->with_sps++;
            break;
        }
    r->sps_ok = o->sps_len == 5 && o->sps[0] == 0x67 && o->pps_len == 4;
    r->n++;
}

static void test_v4l2(int w, int h)
{
    printf("V4L2 encoder (fake bcm2835-codec) %dx%d\n", w, h);
    memset(&fk, 0, sizeof(fk));
    fk.fd = -1;
    fk.present = true;
    char dev[32] = "";
    CHECK(h264enc_find_v4l2(dev, sizeof(dev)) && !strcmp(dev, "/dev/video11"), "found %s", dev);

    enc_out_t r = {0};
    h264enc_cfg_t c = {.kind = H264_V4L2, .width = w, .height = h, .fps = 30, .kbps = 3000, .gop = 30,
                       .on_au = enc_cb, .ctx = &r};
    h264enc_t *e = h264enc_open(&c);
    CHECK(e != NULL, "opened");
    if (!e)
        return;
    CHECK(fk.bpl == 768 && fk.bitrate == 3000000 && fk.iperiod == 30 && fk.repeat == 1,
          "bytesperline %u, bit rate %d, key every %d, repeated headers %d", fk.bpl, fk.bitrate, fk.iperiod, fk.repeat);

    frame_t f;
    frame_alloc(&f);
    f.w = w;
    f.h = h;
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++)
            f.y[(size_t)y * w + x] = pix_y(x, y);
    for (int y = 0; y < h / 2; y++)
        for (int x = 0; x < w / 2; x++) {
            f.u[(size_t)y * (w / 2) + x] = pix_u(x, y);
            f.v[(size_t)y * (w / 2) + x] = pix_v(x, y);
        }
    int fails = 0;
    for (int i = 0; i < 12; i++)
        fails += h264enc_encode(e, &f, 10.0 + i / 30.0, i == 7) != 0;
    CHECK(fails == 0 && r.n == 12, "12 pictures in, 12 out (%d failed)", fails);
    CHECK(fk.bad_pixels == 0, "planes copied with the driver's strides (%d bad samples)", fk.bad_pixels);
    CHECK(r.keys == 2 && r.key_at[0] == 0 && r.key_at[1] == 7, "key frames at 0 and 7 (requested)");
    CHECK(r.with_sps == 2 && r.sps_ok, "SPS/PPS in front of each key frame, also the header-only first buffer");
    bool times = true;
    for (int i = 0; i < 12; i++)
        times = times && fabs(r.t[i] - (10.0 + i / 30.0)) < 1e-6;   /* microsecond timestamps */
    CHECK(times, "times come back with their pictures");
    frame_t bad = f;
    bad.h = h == 576 ? 480 : 576;
    CHECK(h264enc_encode(e, &bad, 11, false) == -1, "another picture size is refused (reopen)");
    h264enc_close(e);
    CHECK(!fk.streaming, "stopped on close");

    /* the encoder drops every third picture: no stalls, the rest keep their times */
    memset(&r, 0, sizeof(r));
    fk.started = false;
    fk.pictures = fk.skipped = 0;
    fk.skip_every = 3;
    e = h264enc_open(&c);
    const double t0 = now_s();
    for (int i = 0; i < 12; i++)
        h264enc_encode(e, &f, 20.0 + i / 30.0, false);
    const double took = now_s() - t0;
    CHECK(r.n == 8 && fk.skipped == 4, "dropped pictures: %d out of 12 (%d dropped)", r.n, fk.skipped);
    /* pictures 3, 6, 9, 12 (1-based) are dropped */
    bool tok = r.n == 8;
    for (int i = 0, k = 0; i < 12 && tok; i++)
        if ((i + 1) % 3 != 0)
            tok = fabs(r.t[k++] - (20.0 + i / 30.0)) < 1e-6;   /* microsecond timestamps */
    CHECK(tok, "the others keep their own times");
    CHECK(took < 0.2, "no stall on dropped pictures (%.0f ms for 12)", took * 1000);
    h264enc_close(e);
    fk.skip_every = 0;
    frame_release(&f);

    fk.present = false;
    CHECK(!h264enc_find_v4l2(dev, sizeof(dev)) && h264enc_open(&c) == NULL, "no device: no encoder");
}

int main(void)
{
    snprintf(g_dir, sizeof(g_dir), "/tmp/c5h264XXXXXX");
    if (!mkdtemp(g_dir))
        return 1;
    test_nal();
    test_stream(720, 576);
    test_stream(720, 480);
    test_v4l2(720, 576);
    test_v4l2(720, 480);
    char cmd[128];
    snprintf(cmd, sizeof(cmd), "rm -rf %s", g_dir);
    if (system(cmd)) {}
    printf(failures ? "%d FAILED\n" : "all ok\n", failures);
    return failures ? 1 : 0;
}
