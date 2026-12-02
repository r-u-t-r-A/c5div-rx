/* H.264 encoders: V4L2 mem2mem (Pi hardware) and an ffmpeg child (PC). See h264_enc.h. */
#include "h264_enc.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#include <linux/videodev2.h>

#include "common.h"
#include "h264.h"

#define NOUT 3
#define NCAP 4
#define CAP_SIZE (1u << 20)

typedef struct {
    void *p;
    size_t len;
} map_t;

struct h264enc {
    h264enc_cfg_t cfg;
    h264_au_t as;
    pthread_mutex_t mu;     /* times queue (ffmpeg: shared with the reader) */
    double tq[64];
    int tq_head, tq_n;
    unsigned emitted;
    double cur_t;           /* v4l2: time of the picture being handed out */

    /* v4l2 */
    int fd;
    unsigned bpl, ysize, sizeimage;
    map_t out[NOUT], cap[NCAP];
    int nout, ncap;
    bool busy[NOUT];
    /* The buffer timestamp is the picture's time in microseconds; it comes back with the output. The encoder's
     * rate control goes by it, so it must be the real time (picture numbers there made it drop most pictures). */
    uint64_t in_us;         /* newest picture queued */
    uint64_t out_us;        /* newest picture that came out */

    /* ffmpeg */
    pid_t pid;
    int fin, fout;
    pthread_t reader;
    bool have_reader;
    atomic_bool dead;
};

/* ------------------------------------------------------------ common */

static void tq_push(h264enc_t *e, double t)
{
    pthread_mutex_lock(&e->mu);
    if (e->tq_n == 64) {
        e->tq_head = (e->tq_head + 1) % 64;
        e->tq_n--;
    }
    e->tq[(e->tq_head + e->tq_n) % 64] = t;
    e->tq_n++;
    pthread_mutex_unlock(&e->mu);
}

static double tq_pop(h264enc_t *e)
{
    pthread_mutex_lock(&e->mu);
    double t = now_s();
    if (e->tq_n) {
        t = e->tq[e->tq_head];
        e->tq_head = (e->tq_head + 1) % 64;
        e->tq_n--;
    }
    pthread_mutex_unlock(&e->mu);
    return t;
}

static void on_au(void *ctx, const uint8_t *au, size_t n, bool key)
{
    h264enc_t *e = ctx;
    h264_out_t o = {
        .au = au, .n = n, .key = key, .t = e->cfg.kind == H264_FFMPEG ? tq_pop(e) : e->cur_t,
        .sps = e->as.sps, .sps_len = e->as.sps_len, .pps = e->as.pps, .pps_len = e->as.pps_len,
    };
    e->emitted++;
    if (e->cfg.on_au)
        e->cfg.on_au(e->cfg.ctx, &o);
}

/* ------------------------------------------------------------ V4L2 */

static int xioctl(int fd, unsigned long req, void *arg)
{
    int r;
    do
        r = ioctl(fd, req, arg);
    while (r < 0 && errno == EINTR);
    return r;
}

static bool has_fmt(int fd, uint32_t type, uint32_t fourcc)
{
    for (uint32_t i = 0; i < 64; i++) {
        struct v4l2_fmtdesc d = {.index = i, .type = type};
        if (xioctl(fd, VIDIOC_ENUM_FMT, &d))
            return false;
        if (d.pixelformat == fourcc)
            return true;
    }
    return false;
}

static bool is_encoder(int fd)
{
    struct v4l2_capability c;
    memset(&c, 0, sizeof(c));
    if (xioctl(fd, VIDIOC_QUERYCAP, &c))
        return false;
    const uint32_t caps = (c.capabilities & V4L2_CAP_DEVICE_CAPS) ? c.device_caps : c.capabilities;
    return (caps & V4L2_CAP_VIDEO_M2M_MPLANE) && (caps & V4L2_CAP_STREAMING) &&
           has_fmt(fd, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, V4L2_PIX_FMT_H264) &&
           has_fmt(fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, V4L2_PIX_FMT_YUV420);
}

bool h264enc_find_v4l2(char *path, size_t n)
{
    /* the Pi's encoder is video11: look there first */
    for (int k = -1; k < 64; k++) {
        const int i = k < 0 ? 11 : k;
        if (k == 11)
            continue;
        char p[32];
        snprintf(p, sizeof(p), "/dev/video%d", i);
        const int fd = open(p, O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0)
            continue;
        const bool ok = is_encoder(fd);
        close(fd);
        if (ok) {
            snprintf(path, n, "%s", p);
            return true;
        }
    }
    return false;
}

static void set_ctrl(int fd, uint32_t id, int32_t v, const char *name, bool warn)
{
    struct v4l2_control c = {.id = id, .value = v};
    if (xioctl(fd, VIDIOC_S_CTRL, &c) && warn)
        LOGW("h264: encoder control %s=%d not taken: %s", name, v, strerror(errno));
}

static void v4l2_close(h264enc_t *e)
{
    if (e->fd < 0)
        return;
    int t = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    xioctl(e->fd, VIDIOC_STREAMOFF, &t);
    t = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    xioctl(e->fd, VIDIOC_STREAMOFF, &t);
    for (int i = 0; i < e->nout; i++)
        if (e->out[i].p)
            munmap(e->out[i].p, e->out[i].len);
    for (int i = 0; i < e->ncap; i++)
        if (e->cap[i].p)
            munmap(e->cap[i].p, e->cap[i].len);
    struct v4l2_requestbuffers rb = {.count = 0, .memory = V4L2_MEMORY_MMAP};
    rb.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    xioctl(e->fd, VIDIOC_REQBUFS, &rb);
    rb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    xioctl(e->fd, VIDIOC_REQBUFS, &rb);
    close(e->fd);
    e->fd = -1;
}

static int map_bufs(h264enc_t *e, uint32_t type, map_t *m, int want, int *got)
{
    struct v4l2_requestbuffers rb = {.count = (uint32_t)want, .type = type, .memory = V4L2_MEMORY_MMAP};
    if (xioctl(e->fd, VIDIOC_REQBUFS, &rb) || rb.count == 0)
        return -1;
    *got = (int)rb.count < want ? (int)rb.count : want;
    for (int i = 0; i < *got; i++) {
        struct v4l2_plane pl[VIDEO_MAX_PLANES];
        struct v4l2_buffer b = {.index = (uint32_t)i, .type = type, .memory = V4L2_MEMORY_MMAP,
                                .m.planes = pl, .length = VIDEO_MAX_PLANES};
        memset(pl, 0, sizeof(pl));
        if (xioctl(e->fd, VIDIOC_QUERYBUF, &b))
            return -1;
        m[i].len = pl[0].length;
        m[i].p = mmap(NULL, pl[0].length, PROT_READ | PROT_WRITE, MAP_SHARED, e->fd, pl[0].m.mem_offset);
        if (m[i].p == MAP_FAILED) {
            m[i].p = NULL;
            return -1;
        }
    }
    return 0;
}

static int queue_cap(h264enc_t *e, int i)
{
    struct v4l2_plane pl[VIDEO_MAX_PLANES];
    memset(pl, 0, sizeof(pl));
    pl[0].length = (uint32_t)e->cap[i].len;
    struct v4l2_buffer b = {.index = (uint32_t)i, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
                            .memory = V4L2_MEMORY_MMAP, .m.planes = pl, .length = 1};
    return xioctl(e->fd, VIDIOC_QBUF, &b);
}

static int v4l2_open(h264enc_t *e)
{
    char path[32];
    if (!h264enc_find_v4l2(path, sizeof(path))) {
        LOGE("h264: no V4L2 H.264 encoder found (the Pi's is /dev/video11, bcm2835-codec)");
        return -1;
    }
    e->fd = open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (e->fd < 0) {
        LOGE("h264: cannot open %s: %s", path, strerror(errno));
        return -1;
    }
    const h264enc_cfg_t *c = &e->cfg;

    struct v4l2_format f;
    memset(&f, 0, sizeof(f));
    f.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    f.fmt.pix_mp.width = (uint32_t)c->width;
    f.fmt.pix_mp.height = (uint32_t)c->height;
    f.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_YUV420;
    f.fmt.pix_mp.field = V4L2_FIELD_NONE;
    f.fmt.pix_mp.colorspace = V4L2_COLORSPACE_SMPTE170M;
    f.fmt.pix_mp.num_planes = 1;
    if (xioctl(e->fd, VIDIOC_S_FMT, &f) || f.fmt.pix_mp.pixelformat != V4L2_PIX_FMT_YUV420 ||
        f.fmt.pix_mp.width != (uint32_t)c->width || f.fmt.pix_mp.height < (uint32_t)c->height) {
        LOGE("h264: %s does not take %dx%d YUV420", path, c->width, c->height);
        return -1;
    }
    e->bpl = f.fmt.pix_mp.plane_fmt[0].bytesperline;
    e->sizeimage = f.fmt.pix_mp.plane_fmt[0].sizeimage;
    /* chroma follows the luma plane; the driver may pad the height */
    unsigned hal = e->bpl ? e->sizeimage * 2 / 3 / e->bpl : 0;
    if (hal < (unsigned)c->height)
        hal = (unsigned)c->height;
    e->ysize = e->bpl * hal;
    if (e->bpl < (unsigned)c->width || e->sizeimage < e->ysize + 2 * (e->bpl / 2) * (unsigned)(c->height / 2)) {
        LOGE("h264: odd YUV420 layout (bytesperline %u, sizeimage %u)", e->bpl, e->sizeimage);
        return -1;
    }

    memset(&f, 0, sizeof(f));
    f.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    f.fmt.pix_mp.width = (uint32_t)c->width;
    f.fmt.pix_mp.height = (uint32_t)c->height;
    f.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_H264;
    f.fmt.pix_mp.field = V4L2_FIELD_NONE;
    f.fmt.pix_mp.num_planes = 1;
    f.fmt.pix_mp.plane_fmt[0].sizeimage = CAP_SIZE;
    if (xioctl(e->fd, VIDIOC_S_FMT, &f) || f.fmt.pix_mp.pixelformat != V4L2_PIX_FMT_H264) {
        LOGE("h264: %s: cannot set H.264 output: %s", path, strerror(errno));
        return -1;
    }

    struct v4l2_streamparm sp;
    memset(&sp, 0, sizeof(sp));
    sp.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    sp.parm.output.timeperframe.numerator = 1;
    sp.parm.output.timeperframe.denominator = (uint32_t)c->fps;
    xioctl(e->fd, VIDIOC_S_PARM, &sp);

    /* Variable bit rate: the Pi's encoder lists CBR, but with it STREAMON fails ("Failed enabling i/p port, ret -3",
     * kernel 6.18, 2026-12). */
    set_ctrl(e->fd, V4L2_CID_MPEG_VIDEO_BITRATE_MODE, V4L2_MPEG_VIDEO_BITRATE_MODE_VBR, "bitrate_mode", false);
    set_ctrl(e->fd, V4L2_CID_MPEG_VIDEO_BITRATE, c->kbps * 1000, "bitrate", true);
    set_ctrl(e->fd, V4L2_CID_MPEG_VIDEO_H264_PROFILE, V4L2_MPEG_VIDEO_H264_PROFILE_HIGH, "profile", false);
    set_ctrl(e->fd, V4L2_CID_MPEG_VIDEO_H264_LEVEL, V4L2_MPEG_VIDEO_H264_LEVEL_4_0, "level", false);
    set_ctrl(e->fd, V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, c->gop, "h264_i_frame_period", true);
    set_ctrl(e->fd, V4L2_CID_MPEG_VIDEO_GOP_SIZE, c->gop, "gop_size", false);
    set_ctrl(e->fd, V4L2_CID_MPEG_VIDEO_REPEAT_SEQ_HEADER, 1, "repeat_sequence_header", true);
    set_ctrl(e->fd, V4L2_CID_MPEG_VIDEO_B_FRAMES, 0, "b_frames", false);

    if (map_bufs(e, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, e->out, NOUT, &e->nout) ||
        map_bufs(e, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, e->cap, NCAP, &e->ncap)) {
        LOGE("h264: %s: buffer setup failed: %s", path, strerror(errno));
        return -1;
    }
    for (int i = 0; i < e->ncap; i++)
        if (queue_cap(e, i)) {
            LOGE("h264: %s: queueing output buffers failed: %s", path, strerror(errno));
            return -1;
        }
    int t = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    if (xioctl(e->fd, VIDIOC_STREAMON, &t)) {
        LOGE("h264: %s: the encoder does not start (input): %s (see dmesg)", path, strerror(errno));
        return -1;
    }
    t = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (xioctl(e->fd, VIDIOC_STREAMON, &t)) {
        LOGE("h264: %s: the encoder does not start (output): %s (see dmesg)", path, strerror(errno));
        return -1;
    }
    LOGI("h264: %s, %dx%d, %d kbit/s, key frame every %d", path, c->width, c->height, c->kbps, c->gop);
    return 0;
}

/* Take back finished input buffers. */
static void reclaim_out(h264enc_t *e)
{
    for (;;) {
        struct v4l2_plane pl[VIDEO_MAX_PLANES];
        struct v4l2_buffer b = {.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, .memory = V4L2_MEMORY_MMAP,
                                .m.planes = pl, .length = VIDEO_MAX_PLANES};
        if (xioctl(e->fd, VIDIOC_DQBUF, &b) || b.index >= (uint32_t)e->nout)
            return;
        e->busy[b.index] = false;
    }
}

/* Dequeue encoded data; returns -1 on a device error, else how many buffers. */
static int drain_cap(h264enc_t *e)
{
    int got = 0;
    for (;;) {
        struct v4l2_plane pl[VIDEO_MAX_PLANES];
        memset(pl, 0, sizeof(pl));
        struct v4l2_buffer b = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, .memory = V4L2_MEMORY_MMAP,
                                .m.planes = pl, .length = VIDEO_MAX_PLANES};
        if (xioctl(e->fd, VIDIOC_DQBUF, &b))
            return errno == EAGAIN ? got : -1;
        if (b.index >= (uint32_t)e->ncap)
            return -1;
        const map_t *m = &e->cap[b.index];
        const uint32_t off = pl[0].data_offset, used = pl[0].bytesused;
        const uint64_t us = (uint64_t)b.timestamp.tv_sec * 1000000u + (uint64_t)b.timestamp.tv_usec;
        e->cur_t = us ? (double)us * 1e-6 : now_s();
        if (us > e->out_us)
            e->out_us = us;
        if (!(b.flags & V4L2_BUF_FLAG_ERROR) && used > off && used <= m->len)
            h264_au_feed(&e->as, (const uint8_t *)m->p + off, used - off, on_au, e);
        if (queue_cap(e, (int)b.index))
            return -1;
        got++;
    }
}

/* Queue a picture and collect whatever the encoder has finished. The encoder
 * drops pictures it cannot fit in the bit rate (on noise, most of them), so
 * this never waits long for a particular one: outputs are matched to their
 * pictures by the buffer timestamp. */
static int v4l2_encode(h264enc_t *e, const frame_t *f, double t, bool force_key)
{
    if (drain_cap(e) < 0) {
        LOGE("h264: reading the encoder failed: %s", strerror(errno));
        return -1;
    }
    reclaim_out(e);
    int idx = -1;
    for (int tries = 0; idx < 0 && tries < 2; tries++) {
        for (int i = 0; i < e->nout; i++)
            if (!e->busy[i]) {
                idx = i;
                break;
            }
        if (idx < 0) {
            struct pollfd p = {.fd = e->fd, .events = POLLIN | POLLOUT};
            poll(&p, 1, 40);
            if (drain_cap(e) < 0)
                return -1;
            reclaim_out(e);
        }
    }
    if (idx < 0)
        return 0;   /* encoder busy: skip this picture */

    uint8_t *dst = e->out[idx].p;
    const int w = f->w, h = f->h, cw = w / 2, ch = h / 2;
    const unsigned cbpl = e->bpl / 2;
    for (int y = 0; y < h; y++)
        memcpy(dst + (size_t)y * e->bpl, f->y + (size_t)y * w, (size_t)w);
    /* chroma planes: U then V, each (sizeimage - ysize) / 2 bytes */
    uint8_t *du = dst + e->ysize, *dv = du + (e->sizeimage - e->ysize) / 2;
    for (int y = 0; y < ch; y++) {
        memcpy(du + (size_t)y * cbpl, f->u + (size_t)y * cw, (size_t)cw);
        memcpy(dv + (size_t)y * cbpl, f->v + (size_t)y * cw, (size_t)cw);
    }

    if (force_key)
        set_ctrl(e->fd, V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 1, "force_key_frame", false);
    struct v4l2_plane pl[VIDEO_MAX_PLANES];
    memset(pl, 0, sizeof(pl));
    pl[0].bytesused = e->sizeimage;
    pl[0].length = (uint32_t)e->out[idx].len;
    struct v4l2_buffer b = {.index = (uint32_t)idx, .type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
                            .memory = V4L2_MEMORY_MMAP, .m.planes = pl, .length = 1,
                            .field = V4L2_FIELD_NONE};
    uint64_t us = t > 0 ? (uint64_t)llround(t * 1e6) : 1;
    if (us <= e->in_us)
        us = e->in_us + 1;
    e->in_us = us;
    b.timestamp.tv_sec = (time_t)(us / 1000000);
    b.timestamp.tv_usec = (suseconds_t)(us % 1000000);
    if (xioctl(e->fd, VIDIOC_QBUF, &b)) {
        LOGE("h264: queueing a picture failed: %s", strerror(errno));
        return -1;
    }
    e->busy[idx] = true;

    /* Give this picture a moment (the Pi takes 10-20 ms) so it goes out without waiting for the next one. */
    const double until = now_s() + 0.03;
    while (e->out_us < us) {
        const double left = until - now_s();
        if (left <= 0)
            break;
        struct pollfd p = {.fd = e->fd, .events = POLLIN};
        if (poll(&p, 1, (int)(left * 1000) + 1) < 0 && errno != EINTR)
            return -1;
        if (drain_cap(e) < 0) {
            LOGE("h264: reading the encoder failed: %s", strerror(errno));
            return -1;
        }
    }
    return 0;
}

/* ------------------------------------------------------------ ffmpeg */

static void *ff_reader(void *arg)
{
    h264enc_t *e = arg;
    uint8_t buf[65536];
    for (;;) {
        ssize_t r = read(e->fout, buf, sizeof(buf));
        if (r < 0 && errno == EINTR)
            continue;
        if (r <= 0)
            break;
        h264_au_feed(&e->as, buf, (size_t)r, on_au, e);
    }
    atomic_store(&e->dead, true);
    return NULL;
}

static int ff_open(h264enc_t *e)
{
    const h264enc_cfg_t *c = &e->cfg;
    char size[32], rate[16], gop[16], br[16], buf_sz[16];
    snprintf(size, sizeof(size), "%dx%d", c->width, c->height);
    snprintf(rate, sizeof(rate), "%d", c->fps);
    snprintf(gop, sizeof(gop), "%d", c->gop);
    snprintf(br, sizeof(br), "%dk", c->kbps);
    snprintf(buf_sz, sizeof(buf_sz), "%dk", c->kbps / 2);
    char *argv[] = {"ffmpeg", "-hide_banner", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "yuv420p",
                    "-video_size", size, "-framerate", rate, "-i", "pipe:0", "-an", "-c:v", "libx264",
                    "-preset", "ultrafast", "-tune", "zerolatency", "-profile:v", "high", "-g", gop,
                    "-b:v", br, "-maxrate", br, "-bufsize", buf_sz, "-x264-params", "aud=1:repeat-headers=1",
                    "-flush_packets", "1", "-f", "h264", "pipe:1", NULL};
    int pin[2], pout[2];
    if (pipe2(pin, O_CLOEXEC))
        return -1;
    if (pipe2(pout, O_CLOEXEC)) {
        close(pin[0]);
        close(pin[1]);
        return -1;
    }
    e->pid = fork();
    if (e->pid < 0)
        return -1;
    if (e->pid == 0) {
        dup2(pin[0], 0);
        dup2(pout[1], 1);
        execvp("ffmpeg", argv);
        _exit(127);
    }
    close(pin[0]);
    close(pout[1]);
    e->fin = pin[1];
    e->fout = pout[0];
    if (pthread_create(&e->reader, NULL, ff_reader, e))
        return -1;
    e->have_reader = true;
    LOGI("h264: ffmpeg/libx264 (software), %dx%d, %d kbit/s, key frame every %d", c->width, c->height, c->kbps,
         c->gop);
    return 0;
}

static bool write_all(int fd, const uint8_t *p, size_t n)
{
    while (n) {
        ssize_t w = write(fd, p, n);
        if (w < 0 && errno == EINTR)
            continue;
        if (w <= 0)
            return false;
        p += w;
        n -= (size_t)w;
    }
    return true;
}

static int ff_encode(h264enc_t *e, const frame_t *f, double t)
{
    if (atomic_load(&e->dead)) {
        LOGE("h264: ffmpeg stopped (is it installed, with libx264?)");
        return -1;
    }
    tq_push(e, t);
    const size_t ys = (size_t)f->w * f->h, cs = ys / 4;
    if (!write_all(e->fin, f->y, ys) || !write_all(e->fin, f->u, cs) || !write_all(e->fin, f->v, cs))
        return -1;
    return 0;
}

static void ff_close(h264enc_t *e)
{
    if (e->fin >= 0)
        close(e->fin);
    e->fin = -1;
    if (e->pid > 0) {
        kill(e->pid, SIGTERM);
        waitpid(e->pid, NULL, 0);
        e->pid = 0;
    }
    if (e->have_reader)
        pthread_join(e->reader, NULL);
    e->have_reader = false;
    if (e->fout >= 0)
        close(e->fout);
    e->fout = -1;
}

/* ------------------------------------------------------------ API */

h264enc_t *h264enc_open(const h264enc_cfg_t *cfg)
{
    h264enc_t *e = calloc(1, sizeof(*e));
    if (!e)
        return NULL;
    e->cfg = *cfg;
    if (e->cfg.fps <= 0)
        e->cfg.fps = 30;
    if (e->cfg.gop <= 0)
        e->cfg.gop = e->cfg.fps;
    e->fd = e->fin = e->fout = -1;
    pthread_mutex_init(&e->mu, NULL);
    const bool ff = cfg->kind == H264_FFMPEG;
    h264_au_init(&e->as, ff);
    if ((ff ? ff_open(e) : v4l2_open(e)) == 0)
        return e;
    h264enc_close(e);
    return NULL;
}

int h264enc_encode(h264enc_t *e, const frame_t *f, double t, bool force_key)
{
    if (f->w != e->cfg.width || f->h != e->cfg.height)
        return -1;
    return e->cfg.kind == H264_FFMPEG ? ff_encode(e, f, t) : v4l2_encode(e, f, t, force_key);
}

void h264enc_close(h264enc_t *e)
{
    if (!e)
        return;
    if (e->cfg.kind == H264_FFMPEG)
        ff_close(e);
    else
        v4l2_close(e);
    h264_au_free(&e->as);
    pthread_mutex_destroy(&e->mu);
    free(e);
}
