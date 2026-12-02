/* Web viewer for phones/laptops on the Pi's Wi-Fi AP.
 *
 *   /             viewer page (fullscreen video + receiver status): H.264
 *                 through Media Source Extensions where the browser has it,
 *                 else MJPEG (`/?mjpeg` forces MJPEG)
 *   /stream.mp4   live H.264 as fragmented MP4 (one fragment per picture)
 *   /stream.h264  live H.264 Annex-B (ffplay, VLC)
 *   /stream.mjpg  multipart MJPEG (works in any browser, VLC, ffplay)
 *   /snapshot.jpg single frame
 *   /status.json  receiver/diversity status
 *
 * MJPEG: one encoder thread compresses the newest frame (libjpeg, raw YUV
 * 4:2:0 input, no colour conversion) at most `fps` times per second, only
 * while someone is watching. Clients always get the newest JPEG; a client
 * whose socket still holds an unsent frame skips frames instead of building
 * latency.
 *
 * H.264: one encoder (the Pi's hardware encoder, see h264_enc.h) runs while
 * someone watches; pictures go to a short ring that every client reads from.
 * A new client asks for a key frame and starts there. A client that falls
 * behind skips to the next key frame (and asks for one) instead of building
 * latency. When the picture size changes (PAL/NTSC), MP4 clients are
 * disconnected and the page reconnects with a new init segment.
 */
#include <errno.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <pthread.h>
#include <setjmp.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <unistd.h>
#include <linux/sockios.h>

#include <jpeglib.h>

#include "common.h"
#include "h264.h"
#include "h264_enc.h"
#include "outputs.h"

#define AU_RING 32
/* Duration written for every picture: 0.1 s, longer than the real interval. Browsers (MSE) treat a jump of more
 * than twice the last duration as a break and drop everything up to the next key frame; with the real interval,
 * every picture the encoder dropped did that (a stall of up to a second). Later pictures simply start earlier. */
#define FRAG_DUR (FMP4_TIMESCALE / 10)

typedef struct {
    bytes_t data;           /* Annex-B */
    bool key;
    uint64_t dts;
    uint32_t dur;
} au_slot_t;

struct out_http {
    http_cfg_t cfg;
    frame_pub_t *pub;
    int lfd[2], nlfd;
    pthread_t th_accept, th_enc;
    atomic_bool run;
    pthread_mutex_t mu;
    pthread_cond_t cv;
    uint8_t *jpg;
    size_t jlen;
    uint64_t jseq;
    atomic_int streamers;
    atomic_int waiters;
    atomic_int clients;
    frame_t fr;

    /* H.264 */
    h264_kind_t h264;       /* H264_OFF, H264_V4L2 or H264_FFMPEG */
    pthread_t th_h264;
    atomic_int h264_streamers;
    atomic_bool key_req;
    pthread_mutex_t hmu;
    pthread_cond_t hcv;
    au_slot_t ring[AU_RING];
    uint64_t au_seq;        /* newest picture in the ring, 0 = none */
    uint32_t gen;           /* bumped with new parameter sets (0 = none yet) */
    bytes_t init;           /* fMP4 init segment for gen */
    char codec[24];
    uint8_t sps[64], pps[64];
    size_t sps_len, pps_len;
    double t0;
    uint64_t last_dts;
    frame_t hfr;
};

static const char k_page[] =
    "<!doctype html><html><head><meta charset=utf-8>"
    "<meta name=viewport content=\"width=device-width,initial-scale=1\">"
    "<title>C5 diversity VRX</title><style>"
    "html,body{margin:0;height:100%;background:#000;color:#ddd;font:14px system-ui,sans-serif}"
    "#v,#h{width:100%;height:100%;object-fit:contain;display:block}"
    "#s{position:fixed;left:8px;top:8px;background:rgba(0,0,0,.55);padding:6px 10px;border-radius:6px;"
    "white-space:pre;font-variant-numeric:tabular-nums}"
    "#b{position:fixed;right:8px;top:8px;display:flex;gap:6px}"
    "#b button{background:rgba(0,0,0,.55);color:#ddd;border:1px solid #555;border-radius:6px;padding:6px 10px}"
    "</style></head><body>"
    "<video id=h muted autoplay playsinline style=\"display:none\"></video>"
    "<img id=v alt=\"video\" style=\"display:none\"><div id=s>connecting...</div>"
    "<div id=b><button id=sw></button><button id=fs>fullscreen</button></div><script>"
    "const $=i=>document.getElementById(i),s=$('s'),v=$('v'),h=$('h'),sw=$('sw');"
    "const MS=window.ManagedMediaSource||window.MediaSource,want=!location.search.includes('mjpeg');"
    "let codec='',lag=-1;"
    "sw.textContent=want?'MJPEG':'H.264';sw.onclick=()=>{location.search=want?'?mjpeg':''};"
    "$('fs').onclick=()=>{const e=document.documentElement;"
    "(e.requestFullscreen||e.webkitRequestFullscreen||(()=>{})).call(e)};"
    "const sleep=t=>new Promise(r=>setTimeout(r,t));"
    "function mjpeg(){codec='MJPEG';h.style.display='none';v.style.display='block';v.src='/stream.mjpg?'+Date.now()}"
    "v.onerror=()=>{if(codec=='MJPEG')setTimeout(()=>{v.src='/stream.mjpg?'+Date.now()},1000)};"
    /* keep playing close to the newest picture (every picture lasts 0.1 s: see FRAG_DUR) */
    "function edge(sb){const b=h.buffered;if(!b.length)return;"
    "const st=b.start(b.length-1),end=b.end(b.length-1)-0.1;"
    "if(h.currentTime<st||end-h.currentTime>0.5)h.currentTime=Math.max(st,end-0.03);"
    "lag=Math.max(0,end-h.currentTime);h.playbackRate=lag>0.15?1.15:1;"
    "if(h.paused)h.play().catch(()=>{});"
    "if(!sb.updating&&h.currentTime-b.start(0)>30)sb.remove(0,h.currentTime-10)}"
    /* 'ok': played until the stream ended, 'no': not available, 'err': no connection */
    "async function h264(){const ac=new AbortController();let r;"
    "try{r=await fetch('/stream.mp4',{cache:'no-store',signal:ac.signal})}catch(e){return 'err'}"
    "const c=r.headers.get('X-Codec'),mime='video/mp4; codecs=\"'+c+'\"';"
    "if(!r.ok||!c||!MS.isTypeSupported(mime)){ac.abort();return 'no'}"
    "const ms=new MS(),url=URL.createObjectURL(ms);h.disableRemotePlayback=true;h.src=url;"
    "await new Promise(x=>ms.addEventListener('sourceopen',x,{once:true}));"
    "const sb=ms.addSourceBuffer(mime),q=[];"
    "const pump=()=>{if(sb.updating||!q.length||ms.readyState!='open')return;"
    "try{sb.appendBuffer(q.shift())}catch(e){ac.abort()}};"
    "sb.addEventListener('updateend',()=>{edge(sb);pump()});"
    "codec='H.264';v.style.display='none';v.removeAttribute('src');h.style.display='block';"
    "const rd=r.body.getReader();let wd;"
    "try{for(;;){clearTimeout(wd);wd=setTimeout(()=>ac.abort(),3000);"
    "const x=await rd.read();if(x.done)break;q.push(x.value);pump()}}catch(e){}"
    "clearTimeout(wd);lag=-1;URL.revokeObjectURL(url);return 'ok'}"
    "(async()=>{if(want&&MS){let ok=false;for(;;){const r=await h264();"
    "if(r=='no'||(r=='err'&&!ok))break;ok=true;await sleep(r=='ok'?200:1000)}}mjpeg()})();"
    "async function poll(){try{const r=await fetch('/status.json',{cache:'no-store'});const j=await r.json();"
    "const st=x=>x.locked?(x.std?x.std+' ':'')+x.snr_db.toFixed(1)+' dB':x.fly?'flywheel (no sync)':'no lock';"
    "s.textContent=('channel' in j?'Channel: '+(j.channel||'--')+'\\n':'')+j.rx.map(x=>'RX '+x.name+': '+st(x)"
    "+'  use '+Math.round(x.use*100)+'%').join('\\n')+'\\n'+(j.fused?'Fused: '+st(j.fused)+'\\n':'')"
    "+j.fps.toFixed(1)+' fps  '+j.mode+'  '+codec+(lag>=0?' +'+Math.round(lag*1000)+' ms':'');"
    "}catch(e){s.textContent='status unavailable'}setTimeout(poll,500)}poll();"
    "</script></body></html>";

/* ------------------------------------------------------------ JPEG */

typedef struct {
    struct jpeg_error_mgr pub;
    jmp_buf jb;
} jerr_t;

static void jerr_exit(j_common_ptr c)
{
    jerr_t *e = (jerr_t *)c->err;
    longjmp(e->jb, 1);
}

static int encode_jpeg(const frame_t *f, int quality, uint8_t **out, size_t *outlen)
{
    struct jpeg_compress_struct c;
    jerr_t je;
    unsigned char *mem = NULL;
    unsigned long memlen = 0;
    c.err = jpeg_std_error(&je.pub);
    je.pub.error_exit = jerr_exit;
    if (setjmp(je.jb)) {
        jpeg_destroy_compress(&c);
        free(mem);
        return -1;
    }
    jpeg_create_compress(&c);
    jpeg_mem_dest(&c, &mem, &memlen);
    c.image_width = (JDIMENSION)f->w;
    c.image_height = (JDIMENSION)f->h;
    c.input_components = 3;
    c.in_color_space = JCS_YCbCr;
    jpeg_set_defaults(&c);
    jpeg_set_colorspace(&c, JCS_YCbCr);
    jpeg_set_quality(&c, quality, TRUE);
    c.raw_data_in = TRUE;
    c.dct_method = JDCT_IFAST;
    c.comp_info[0].h_samp_factor = 2;
    c.comp_info[0].v_samp_factor = 2;
    c.comp_info[1].h_samp_factor = c.comp_info[1].v_samp_factor = 1;
    c.comp_info[2].h_samp_factor = c.comp_info[2].v_samp_factor = 1;
    jpeg_start_compress(&c, TRUE);
    JSAMPROW yr[16], ur[8], vr[8];
    JSAMPARRAY planes[3] = {yr, ur, vr};
    const int cw = f->w / 2;
    for (int y = 0; y < f->h; y += 16) {
        for (int i = 0; i < 16; i++)
            yr[i] = f->y + (size_t)clampi(y + i, 0, f->h - 1) * f->w;
        for (int i = 0; i < 8; i++) {
            int cy = clampi(y / 2 + i, 0, f->h / 2 - 1);
            ur[i] = f->u + (size_t)cy * cw;
            vr[i] = f->v + (size_t)cy * cw;
        }
        jpeg_write_raw_data(&c, planes, 16);
    }
    jpeg_finish_compress(&c);
    jpeg_destroy_compress(&c);
    *out = mem;
    *outlen = memlen;
    return 0;
}

static void *enc_thread(void *arg)
{
    out_http_t *o = arg;
    thread_begin("jpeg");
    setpriority(PRIO_PROCESS, (id_t)gettid(), 5);   /* decoding goes first */
    uint64_t fseq = 0;
    double last = 0;
    while (atomic_load(&o->run)) {
        if (atomic_load(&o->streamers) == 0 && atomic_load(&o->waiters) == 0) {
            usleep(20000);
            continue;
        }
        if (!frame_pub_get(o->pub, &o->fr, &fseq, 200))
            continue;
        double now = now_s();
        if (atomic_load(&o->waiters) == 0 && now - last < 1.0 / o->cfg.fps - 0.002)
            continue;
        last = now;
        uint8_t *jpg;
        size_t len;
        if (encode_jpeg(&o->fr, o->cfg.quality, &jpg, &len))
            continue;
        pthread_mutex_lock(&o->mu);
        free(o->jpg);
        o->jpg = jpg;
        o->jlen = len;
        o->jseq++;
        pthread_cond_broadcast(&o->cv);
        pthread_mutex_unlock(&o->mu);
    }
    return NULL;
}

/* Copy the next JPEG newer than *seq. */
static bool next_jpeg(out_http_t *o, uint64_t *seq, uint8_t **buf, size_t *cap, size_t *len)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += 2;
    bool ok = false;
    pthread_mutex_lock(&o->mu);
    while (o->jseq == *seq && atomic_load(&o->run))
        if (pthread_cond_timedwait(&o->cv, &o->mu, &ts) == ETIMEDOUT)
            break;
    if (o->jseq != *seq && o->jpg) {
        if (*cap < o->jlen) {
            *buf = realloc(*buf, o->jlen);
            *cap = o->jlen;
        }
        memcpy(*buf, o->jpg, o->jlen);
        *len = o->jlen;
        *seq = o->jseq;
        ok = true;
    }
    pthread_mutex_unlock(&o->mu);
    return ok;
}

/* ------------------------------------------------------------ H.264 */

/* Encoder output (encoder thread, or the ffmpeg reader). */
static void h264_on_au(void *ctx, const h264_out_t *a)
{
    out_http_t *o = ctx;
    pthread_mutex_lock(&o->hmu);
    if (a->sps_len && a->pps_len && a->sps_len <= sizeof(o->sps) && a->pps_len <= sizeof(o->pps) &&
        (a->sps_len != o->sps_len || a->pps_len != o->pps_len || memcmp(a->sps, o->sps, a->sps_len) ||
         memcmp(a->pps, o->pps, a->pps_len))) {
        bytes_t init = {0};
        if (fmp4_init_segment(&init, a->sps, a->sps_len, a->pps, a->pps_len)) {
            bytes_free(&o->init);
            o->init = init;
            memcpy(o->sps, a->sps, a->sps_len);
            memcpy(o->pps, a->pps, a->pps_len);
            o->sps_len = a->sps_len;
            o->pps_len = a->pps_len;
            h264_codec_string(a->sps, a->sps_len, o->codec, sizeof(o->codec));
            o->gen++;
            h264_sps_info_t si;
            h264_parse_sps(a->sps, a->sps_len, &si);
            LOGD("h264: %dx%d %s", si.width, si.height, o->codec);
        } else {
            bytes_free(&init);
            LOGW("h264: encoder SPS not understood");
        }
    }
    if (o->gen) {
        double t = a->t - o->t0;
        uint64_t dts = t > 0 ? (uint64_t)llround(t * FMP4_TIMESCALE) : 0;
        if (o->au_seq && dts <= o->last_dts)
            dts = o->last_dts + 1;
        const uint32_t dur = FRAG_DUR;
        au_slot_t *sl = &o->ring[(o->au_seq + 1) % AU_RING];
        sl->data.n = 0;
        if (bytes_put(&sl->data, a->au, a->n)) {
            sl->key = a->key;
            sl->dts = dts;
            sl->dur = dur;
            o->last_dts = dts;
            o->au_seq++;
            pthread_cond_broadcast(&o->hcv);
        }
    }
    pthread_mutex_unlock(&o->hmu);
}

static void *h264_thread(void *arg)
{
    out_http_t *o = arg;
    thread_begin("h264");
    setpriority(PRIO_PROCESS, (id_t)gettid(), 5);
    h264enc_t *enc = NULL;
    uint64_t fseq = 0;
    double last = 0, busy_at = 0, retry_at = 0;
    const char *td = getenv("C5DIV_TEST_H264_DROP");    /* share of pictures to leave out (testing) */
    const double test_drop = td ? atof(td) : 0;
    while (atomic_load(&o->run)) {
        double now = now_s();
        if (atomic_load(&o->h264_streamers) == 0) {
            if (enc && now - busy_at > 5) {     /* nobody watching: free the encoder */
                h264enc_close(enc);
                enc = NULL;
            }
            usleep(20000);
            continue;
        }
        busy_at = now;
        if (!frame_pub_get(o->pub, &o->hfr, &fseq, 200))
            continue;
        now = now_s();
        if (now - last < 1.0 / o->cfg.fps - 0.002)
            continue;
        last = now;
        if (test_drop > 0 && (double)rand() / RAND_MAX < test_drop)
            continue;   /* test only: like the Pi's encoder dropping pictures */
        if (enc && h264enc_encode(enc, &o->hfr, o->hfr.t_wall > 0 ? o->hfr.t_wall : now,
                                  atomic_exchange(&o->key_req, false)) == 0)
            continue;
        /* no encoder yet, a new picture size, or it failed: (re)open */
        h264enc_close(enc);
        enc = NULL;
        if (now < retry_at)
            continue;
        const h264enc_cfg_t c = {.kind = o->h264, .width = o->hfr.w, .height = o->hfr.h, .fps = o->cfg.fps,
                                 .kbps = o->cfg.h264_kbps, .gop = o->cfg.fps, .on_au = h264_on_au, .ctx = o};
        enc = h264enc_open(&c);
        if (!enc) {
            retry_at = now + 5;
            continue;
        }
        atomic_store(&o->key_req, false);   /* the first picture is a key frame */
        if (h264enc_encode(enc, &o->hfr, o->hfr.t_wall > 0 ? o->hfr.t_wall : now, false)) {
            h264enc_close(enc);
            enc = NULL;
            retry_at = now + 5;
        }
    }
    h264enc_close(enc);
    return NULL;
}

static bool hwait(out_http_t *o, double secs)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    const long ns = (long)(secs * 1e9) + ts.tv_nsec;
    ts.tv_sec += ns / 1000000000L;
    ts.tv_nsec = ns % 1000000000L;
    return pthread_cond_timedwait(&o->hcv, &o->hmu, &ts) != ETIMEDOUT;
}

static bool send_response(int fd, const char *status, const char *type, const void *body, size_t len);
static bool send_all(int fd, const void *p, size_t n);

/* /stream.mp4 (fMP4) and /stream.h264 (Annex-B). */
static void serve_h264(out_http_t *o, int fd, bool mp4)
{
    if (o->h264 == H264_OFF) {
        send_response(fd, "503 Service Unavailable", "text/plain", "H.264 not available\n", 20);
        return;
    }
    atomic_fetch_add(&o->h264_streamers, 1);
    atomic_store(&o->key_req, true);
    bytes_t init = {0}, au = {0}, frag = {0};
    uint8_t ps[2 * (4 + 64)];
    size_t ps_len = 0;
    char codec[24] = "";

    /* wait for the encoder's parameter sets */
    pthread_mutex_lock(&o->hmu);
    const double until = now_s() + 4;
    while (atomic_load(&o->run) && o->gen == 0 && now_s() < until)
        hwait(o, 0.2);
    const uint32_t gen = o->gen;
    uint64_t seq = o->au_seq;
    if (gen) {
        bytes_put(&init, o->init.p, o->init.n);
        snprintf(codec, sizeof(codec), "%s", o->codec);
        static const uint8_t sc[4] = {0, 0, 0, 1};
        memcpy(ps, sc, 4);
        memcpy(ps + 4, o->sps, o->sps_len);
        memcpy(ps + 4 + o->sps_len, sc, 4);
        memcpy(ps + 8 + o->sps_len, o->pps, o->pps_len);
        ps_len = 8 + o->sps_len + o->pps_len;
    }
    pthread_mutex_unlock(&o->hmu);
    if (!gen) {
        send_response(fd, "503 Service Unavailable", "text/plain", "H.264 encoder not running\n", 26);
        goto out;
    }

    char hdr[256];
    const int hn = snprintf(hdr, sizeof(hdr),
                            "HTTP/1.0 200 OK\r\nContent-Type: %s\r\nX-Codec: %s\r\nCache-Control: no-store\r\n"
                            "Connection: close\r\n\r\n",
                            mp4 ? "video/mp4" : "video/h264", codec);
    if (!send_all(fd, hdr, (size_t)hn) || (mp4 && !send_all(fd, init.p, init.n)))
        goto out;

    /* A client with more than ~0.25 s of video unsent skips to the next key frame. Not less: a key frame
     * alone can be 100 KB, and every skip asks for another one. */
    const size_t quarter_s = (size_t)o->cfg.h264_kbps * 1000 / 8 / 4;
    const size_t max_queued = quarter_s > 131072 ? quarter_s : 131072;
    bool need_key = true;
    uint32_t fno = 1;
    while (atomic_load(&o->run)) {
        pthread_mutex_lock(&o->hmu);
        if (o->au_seq == seq)
            hwait(o, 2);
        if (o->gen != gen) {            /* new picture size: the page reconnects */
            pthread_mutex_unlock(&o->hmu);
            break;
        }
        if (o->au_seq == seq) {
            pthread_mutex_unlock(&o->hmu);
            continue;
        }
        if (o->au_seq - seq >= AU_RING) {
            seq = o->au_seq - 1;
            need_key = true;
        }
        seq++;
        const au_slot_t *sl = &o->ring[seq % AU_RING];
        au.n = 0;
        bytes_put(&au, sl->data.p, sl->data.n);
        const bool key = sl->key;
        const uint64_t dts = sl->dts;
        const uint32_t dur = sl->dur;
        pthread_mutex_unlock(&o->hmu);

        if (need_key && !key)
            continue;
        int queued = 0;
        if (ioctl(fd, SIOCOUTQ, &queued) == 0 && (size_t)queued > max_queued) {
            need_key = true;
            atomic_store(&o->key_req, true);
            continue;
        }
        need_key = false;
        bool ok;
        if (mp4)
            ok = fmp4_fragment(&frag, fno++, dts, dur, key, au.p, au.n) ? send_all(fd, frag.p, frag.n) : true;
        else
            ok = (!key || send_all(fd, ps, ps_len)) && send_all(fd, au.p, au.n);
        if (!ok)
            break;
    }
out:
    bytes_free(&init);
    bytes_free(&au);
    bytes_free(&frag);
    atomic_fetch_sub(&o->h264_streamers, 1);
}

/* ------------------------------------------------------------ HTTP */

static bool send_all(int fd, const void *p, size_t n)
{
    const uint8_t *b = p;
    while (n > 0) {
        ssize_t w = send(fd, b, n, MSG_NOSIGNAL);
        if (w < 0 && errno == EINTR)
            continue;
        if (w <= 0)
            return false;
        b += w;
        n -= (size_t)w;
    }
    return true;
}

static bool send_response(int fd, const char *status, const char *type, const void *body, size_t len)
{
    char h[256];
    int n = snprintf(h, sizeof(h),
                     "HTTP/1.0 %s\r\nContent-Type: %s\r\nContent-Length: %zu\r\nCache-Control: no-store\r\n"
                     "Connection: close\r\n\r\n",
                     status, type, len);
    return send_all(fd, h, (size_t)n) && send_all(fd, body, len);
}

typedef struct {
    out_http_t *o;
    int fd;
} client_t;

static void serve_stream(out_http_t *o, int fd)
{
    static const char hdr[] =
        "HTTP/1.0 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=c5divframe\r\n"
        "Cache-Control: no-store\r\nConnection: close\r\n\r\n";
    if (!send_all(fd, hdr, sizeof(hdr) - 1))
        return;
    atomic_fetch_add(&o->streamers, 1);
    uint64_t seq = 0;
    uint8_t *buf = NULL;
    size_t cap = 0, len = 0;
    while (atomic_load(&o->run)) {
        if (!next_jpeg(o, &seq, &buf, &cap, &len))
            continue;
        int queued = 0;
        if (ioctl(fd, SIOCOUTQ, &queued) == 0 && (size_t)queued > len)
            continue;   /* client is behind: drop this frame rather than add latency */
        char ph[128];
        int n = snprintf(ph, sizeof(ph), "--c5divframe\r\nContent-Type: image/jpeg\r\nContent-Length: %zu\r\n\r\n",
                         len);
        if (!send_all(fd, ph, (size_t)n) || !send_all(fd, buf, len) || !send_all(fd, "\r\n", 2))
            break;
    }
    free(buf);
    atomic_fetch_sub(&o->streamers, 1);
}

static void *client_thread(void *arg)
{
    client_t *c = arg;
    out_http_t *o = c->o;
    int fd = c->fd;
    free(c);
    atomic_fetch_add(&o->clients, 1);

    struct timeval tv = {.tv_sec = 5};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

    char req[2048];
    size_t got = 0;
    while (got < sizeof(req) - 1) {
        ssize_t r = recv(fd, req + got, sizeof(req) - 1 - got, 0);
        if (r <= 0)
            break;
        got += (size_t)r;
        req[got] = 0;
        if (strstr(req, "\r\n\r\n"))
            break;
    }
    req[got] = 0;
    char path[256] = "";
    if (sscanf(req, "GET %255s", path) == 1) {
        char *q = strchr(path, '?');
        if (q)
            *q = 0;
        if (strcmp(path, "/") == 0 || strcmp(path, "/index.html") == 0) {
            send_response(fd, "200 OK", "text/html; charset=utf-8", k_page, sizeof(k_page) - 1);
        } else if (strcmp(path, "/stream.mp4") == 0 || strcmp(path, "/stream.h264") == 0) {
            serve_h264(o, fd, path[8] == 'm');
        } else if (strcmp(path, "/stream.mjpg") == 0) {
            serve_stream(o, fd);
        } else if (strcmp(path, "/snapshot.jpg") == 0) {
            atomic_fetch_add(&o->waiters, 1);
            uint64_t seq;
            pthread_mutex_lock(&o->mu);
            seq = o->jseq;
            pthread_mutex_unlock(&o->mu);
            uint8_t *buf = NULL;
            size_t cap = 0, len = 0;
            if (next_jpeg(o, &seq, &buf, &cap, &len))
                send_response(fd, "200 OK", "image/jpeg", buf, len);
            else
                send_response(fd, "503 Service Unavailable", "text/plain", "no video\n", 9);
            atomic_fetch_sub(&o->waiters, 1);
            free(buf);
        } else if (strcmp(path, "/status.json") == 0) {
            char js[2048];
            size_t n = o->cfg.status ? o->cfg.status(o->cfg.status_ctx, js, sizeof(js)) : 0;
            if (n == 0) {
                strcpy(js, "{}");
                n = 2;
            }
            send_response(fd, "200 OK", "application/json", js, n);
        } else {
            send_response(fd, "404 Not Found", "text/plain", "not found\n", 10);
        }
    } else {
        send_response(fd, "400 Bad Request", "text/plain", "bad request\n", 12);
    }
    close(fd);
    atomic_fetch_sub(&o->clients, 1);
    return NULL;
}

static void *accept_thread(void *arg)
{
    out_http_t *o = arg;
    while (atomic_load(&o->run)) {
        struct pollfd p[2] = {{.fd = o->lfd[0], .events = POLLIN}, {.fd = o->lfd[1], .events = POLLIN}};
        if (poll(p, (nfds_t)o->nlfd, 200) <= 0)
            continue;
        int fd = accept(p[0].revents ? o->lfd[0] : o->lfd[1], NULL, NULL);
        if (fd < 0)
            continue;
        if (atomic_load(&o->clients) >= 16) {
            close(fd);
            continue;
        }
        client_t *c = malloc(sizeof(*c));
        if (!c) {
            close(fd);
            continue;
        }
        c->o = o;
        c->fd = fd;
        pthread_t th;
        if (pthread_create(&th, NULL, client_thread, c)) {
            close(fd);
            free(c);
            continue;
        }
        pthread_detach(th);
    }
    return NULL;
}

static int listen_on(int port)
{
    const int fd = socket(AF_INET6, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0)
        return -1;
    int one = 1, zero = 0;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    setsockopt(fd, IPPROTO_IPV6, IPV6_V6ONLY, &zero, sizeof(zero));
    struct sockaddr_in6 a = {.sin6_family = AF_INET6, .sin6_port = htons((uint16_t)port), .sin6_addr = in6addr_any};
    if (bind(fd, (struct sockaddr *)&a, sizeof(a)) || listen(fd, 8)) {
        const int e = errno;
        close(fd);
        errno = e;
        return -1;
    }
    return fd;
}

out_http_t *out_http_start(const http_cfg_t *cfg, frame_pub_t *pub)
{
    out_http_t *o = calloc(1, sizeof(*o));
    if (!o)
        return NULL;
    o->cfg = *cfg;
    if (o->cfg.fps <= 0)
        o->cfg.fps = 30;
    if (o->cfg.quality <= 0)
        o->cfg.quality = 70;
    if (o->cfg.h264_kbps <= 0)
        o->cfg.h264_kbps = 10000;
    o->pub = pub;
    pthread_mutex_init(&o->mu, NULL);
    pthread_cond_init(&o->cv, NULL);
    pthread_mutex_init(&o->hmu, NULL);
    pthread_cond_init(&o->hcv, NULL);
    o->t0 = now_s();
    if (frame_alloc(&o->fr) || frame_alloc(&o->hfr))
        goto fail;
    o->h264 = cfg->h264;
    if (o->h264 == H264_AUTO || o->h264 == H264_V4L2) {
        char dev[32];
        if (h264enc_find_v4l2(dev, sizeof(dev))) {
            o->h264 = H264_V4L2;
        } else {
            if (o->h264 == H264_V4L2)
                LOGW("web: no V4L2 H.264 encoder found: MJPEG only");
            o->h264 = H264_OFF;
        }
    }

    /* port 0: the plain address and the familiar :8080, whichever can be had */
    const int ports[2] = {cfg->port ? cfg->port : 80, cfg->port ? 0 : 8080};
    o->nlfd = 0;
    char list[32] = "";
    for (int i = 0; i < 2; i++) {
        if (!ports[i])
            continue;
        const int fd = listen_on(ports[i]);
        if (fd < 0) {
            if (cfg->port)
                LOGE("web: cannot listen on port %d: %s", ports[i], strerror(errno));
            continue;
        }
        o->lfd[o->nlfd++] = fd;
        snprintf(list + strlen(list), sizeof(list) - strlen(list), "%s%d", list[0] ? " and " : "", ports[i]);
    }
    if (!o->nlfd) {
        if (!cfg->port)
            LOGE("web: ports 80 and 8080 are both unavailable: %s", strerror(errno));
        goto fail;
    }
    atomic_store(&o->run, true);
    pthread_create(&o->th_enc, NULL, enc_thread, o);
    if (o->h264 != H264_OFF)
        pthread_create(&o->th_h264, NULL, h264_thread, o);
    pthread_create(&o->th_accept, NULL, accept_thread, o);
    if (o->h264 != H264_OFF)
        LOGI("web output: http://<this-host>/ on port %s  (H.264 %s %d kbit/s and MJPEG quality %d, %d fps max)",
             list, o->h264 == H264_V4L2 ? "hardware" : "ffmpeg", o->cfg.h264_kbps, o->cfg.quality, o->cfg.fps);
    else
        LOGI("web output: http://<this-host>/ on port %s  (MJPEG %d fps max, quality %d)", list, o->cfg.fps,
             o->cfg.quality);
    return o;
fail:
    frame_release(&o->fr);
    frame_release(&o->hfr);
    free(o);
    return NULL;
}

void out_http_stop(out_http_t *o)
{
    if (!o)
        return;
    atomic_store(&o->run, false);
    pthread_mutex_lock(&o->mu);
    pthread_cond_broadcast(&o->cv);
    pthread_mutex_unlock(&o->mu);
    pthread_mutex_lock(&o->hmu);
    pthread_cond_broadcast(&o->hcv);
    pthread_mutex_unlock(&o->hmu);
    pthread_join(o->th_accept, NULL);
    pthread_join(o->th_enc, NULL);
    if (o->h264 != H264_OFF)
        pthread_join(o->th_h264, NULL);
    for (int i = 0; i < o->nlfd; i++)
        close(o->lfd[i]);
    /* Detached client threads notice run=false within ~2 s; give them a moment. */
    for (int i = 0; i < 30 && atomic_load(&o->clients) > 0; i++)
        usleep(100000);
    if (atomic_load(&o->clients) == 0) {
        free(o->jpg);
        frame_release(&o->fr);
        frame_release(&o->hfr);
        for (int i = 0; i < AU_RING; i++)
            bytes_free(&o->ring[i].data);
        bytes_free(&o->init);
        free(o);
    }
}
