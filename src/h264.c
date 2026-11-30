/* H.264 Annex-B parsing, access units and fragmented MP4. See h264.h. */
#include "h264.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ------------------------------------------------------------ bytes */

bool bytes_put(bytes_t *b, const void *d, size_t n)
{
    if (b->n + n > b->cap) {
        size_t c = b->cap ? b->cap : 4096;
        while (c < b->n + n)
            c *= 2;
        uint8_t *p = realloc(b->p, c);
        if (!p)
            return false;
        b->p = p;
        b->cap = c;
    }
    if (n)
        memcpy(b->p + b->n, d, n);
    b->n += n;
    return true;
}

void bytes_free(bytes_t *b)
{
    free(b->p);
    memset(b, 0, sizeof(*b));
}

static void put8(bytes_t *b, unsigned v) { uint8_t x = (uint8_t)v; bytes_put(b, &x, 1); }
static void put16(bytes_t *b, unsigned v) { uint8_t x[2] = {(uint8_t)(v >> 8), (uint8_t)v}; bytes_put(b, x, 2); }
static void put32(bytes_t *b, uint32_t v)
{
    uint8_t x[4] = {(uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v};
    bytes_put(b, x, 4);
}
static void put64(bytes_t *b, uint64_t v) { put32(b, (uint32_t)(v >> 32)); put32(b, (uint32_t)v); }
static void putz(bytes_t *b, size_t n) { while (n--) put8(b, 0); }
static void set32(bytes_t *b, size_t at, uint32_t v)
{
    b->p[at] = (uint8_t)(v >> 24);
    b->p[at + 1] = (uint8_t)(v >> 16);
    b->p[at + 2] = (uint8_t)(v >> 8);
    b->p[at + 3] = (uint8_t)v;
}

/* ------------------------------------------------------------ NAL units */

/* Offset of the first byte after the next start code at or after `from`, or n. */
static size_t find_start(const uint8_t *b, size_t n, size_t from)
{
    for (size_t i = from; i + 3 <= n; i++) {
        if (b[i + 2] > 1)
            i += 2;     /* b[i+2] cannot be part of a start code ending at i+2.. skip ahead */
        else if (b[i] == 0 && b[i + 1] == 0 && b[i + 2] == 1)
            return i + 3;
    }
    return n;
}

bool h264_next_nal(const uint8_t *buf, size_t n, size_t *pos, const uint8_t **nal, size_t *len)
{
    const size_t s = find_start(buf, n, *pos);
    if (s >= n) {
        *pos = n;
        return false;
    }
    const size_t e = find_start(buf, n, s);
    size_t end = e < n ? e - 3 : n;
    while (end > s && buf[end - 1] == 0)
        end--;
    *nal = buf + s;
    *len = end - s;
    *pos = e < n ? e - 3 : n;
    return true;
}

/* ------------------------------------------------------------ SPS */

typedef struct {
    uint8_t d[96];
    size_t n, bit;
    bool err;
} bitrd_t;

static void br_init(bitrd_t *r, const uint8_t *p, size_t n)
{
    /* remove emulation prevention bytes (00 00 03) */
    r->n = r->bit = 0;
    r->err = false;
    int zeros = 0;
    for (size_t i = 0; i < n && r->n < sizeof(r->d); i++) {
        if (zeros >= 2 && p[i] == 3) {
            zeros = 0;
            continue;
        }
        zeros = p[i] == 0 ? zeros + 1 : 0;
        r->d[r->n++] = p[i];
    }
}

static unsigned br_u(bitrd_t *r, int bits)
{
    unsigned v = 0;
    while (bits--) {
        if (r->bit >= r->n * 8) {
            r->err = true;
            return 0;
        }
        v = (v << 1) | ((r->d[r->bit >> 3] >> (7 - (r->bit & 7))) & 1);
        r->bit++;
    }
    return v;
}

static unsigned br_ue(bitrd_t *r)
{
    int lz = 0;
    while (!br_u(r, 1)) {
        if (r->err || ++lz > 31) {
            r->err = true;
            return 0;
        }
    }
    return lz ? ((1u << lz) - 1) + br_u(r, lz) : 0;
}

static int br_se(bitrd_t *r)
{
    unsigned k = br_ue(r);
    return (k & 1) ? (int)((k + 1) / 2) : -(int)(k / 2);
}

typedef struct {
    h264_sps_info_t i;
    unsigned chroma_format, depth_luma, depth_chroma;
} sps_full_t;

static bool parse_sps(const uint8_t *sps, size_t n, sps_full_t *o)
{
    if (n < 4 || (sps[0] & 31) != NAL_SPS)
        return false;
    bitrd_t r;
    br_init(&r, sps + 1, n - 1);
    memset(o, 0, sizeof(*o));
    o->i.profile = (uint8_t)br_u(&r, 8);
    o->i.compat = (uint8_t)br_u(&r, 8);
    o->i.level = (uint8_t)br_u(&r, 8);
    br_ue(&r);  /* seq_parameter_set_id */
    o->chroma_format = 1;
    const unsigned p = o->i.profile;
    if (p == 100 || p == 110 || p == 122 || p == 244 || p == 44 || p == 83 || p == 86 || p == 118 || p == 128 ||
        p == 138 || p == 139 || p == 134 || p == 135) {
        o->chroma_format = br_ue(&r);
        if (o->chroma_format == 3)
            br_u(&r, 1);
        o->depth_luma = br_ue(&r);
        o->depth_chroma = br_ue(&r);
        br_u(&r, 1);    /* qpprime_y_zero_transform_bypass */
        if (br_u(&r, 1)) {
            for (int i = 0; i < (o->chroma_format == 3 ? 12 : 8); i++) {
                if (!br_u(&r, 1))
                    continue;
                int last = 8, next = 8, size = i < 6 ? 16 : 64;
                for (int j = 0; j < size; j++) {
                    if (next)
                        next = (last + br_se(&r) + 256) % 256;
                    last = next ? next : last;
                }
            }
        }
    }
    br_ue(&r);  /* log2_max_frame_num_minus4 */
    const unsigned poc = br_ue(&r);
    if (poc == 0) {
        br_ue(&r);
    } else if (poc == 1) {
        br_u(&r, 1);
        br_se(&r);
        br_se(&r);
        unsigned k = br_ue(&r);
        for (unsigned i = 0; i < k && !r.err; i++)
            br_se(&r);
    }
    br_ue(&r);      /* max_num_ref_frames */
    br_u(&r, 1);    /* gaps_in_frame_num_allowed */
    const unsigned wmb = br_ue(&r) + 1, hmu = br_ue(&r) + 1;
    const unsigned fmo = br_u(&r, 1);
    if (!fmo)
        br_u(&r, 1);
    br_u(&r, 1);    /* direct_8x8_inference */
    unsigned cl = 0, cr = 0, ct = 0, cb = 0;
    if (br_u(&r, 1)) {
        cl = br_ue(&r);
        cr = br_ue(&r);
        ct = br_ue(&r);
        cb = br_ue(&r);
    }
    if (r.err)
        return false;
    const unsigned cux = o->chroma_format == 0 || o->chroma_format == 3 ? 1 : 2;
    const unsigned cuy = (o->chroma_format == 1 ? 2 : 1) * (2 - fmo);
    o->i.width = (int)(wmb * 16 - cux * (cl + cr));
    o->i.height = (int)((2 - fmo) * hmu * 16 - cuy * (ct + cb));
    return o->i.width > 0 && o->i.height > 0;
}

bool h264_parse_sps(const uint8_t *sps, size_t n, h264_sps_info_t *info)
{
    sps_full_t f;
    if (!parse_sps(sps, n, &f))
        return false;
    *info = f.i;
    return true;
}

void h264_codec_string(const uint8_t *sps, size_t n, char *out, size_t out_n)
{
    if (n >= 4)
        snprintf(out, out_n, "avc1.%02x%02x%02x", sps[1], sps[2], sps[3]);
    else
        snprintf(out, out_n, "avc1.42e01e");
}

/* ------------------------------------------------------------ access units */

void h264_au_init(h264_au_t *a, bool stream)
{
    memset(a, 0, sizeof(*a));
    a->stream = stream;
}

void h264_au_free(h264_au_t *a)
{
    bytes_free(&a->pend);
    bytes_free(&a->au);
}

/* Hand out the AU if it has a picture; headers alone stay for the next one. */
static void au_emit(h264_au_t *a, h264_au_fn fn, void *ctx)
{
    if (!a->au_vcl)
        return;
    if (fn)
        fn(ctx, a->au.p, a->au.n, a->au_key);
    a->au.n = 0;
    a->au_vcl = a->au_key = false;
}

static void keep_ps(h264_au_t *a, uint8_t *dst, size_t *dlen, const uint8_t *nal, size_t len)
{
    if (len > 64)
        return;
    if (*dlen != len || memcmp(dst, nal, len)) {
        memcpy(dst, nal, len);
        *dlen = len;
        a->sps_gen++;
    }
}

static void au_nal(h264_au_t *a, const uint8_t *nal, size_t len, h264_au_fn fn, void *ctx)
{
    if (len == 0)
        return;
    static const uint8_t sc[4] = {0, 0, 0, 1};
    const int t = nal[0] & 31;
    switch (t) {
    case NAL_AUD:
        au_emit(a, fn, ctx);
        return;     /* not kept: the next AU starts here anyway */
    case NAL_SPS:
    case NAL_PPS:
    case NAL_SEI:
        if (a->au_vcl)
            au_emit(a, fn, ctx);
        if (t == NAL_SPS)
            keep_ps(a, a->sps, &a->sps_len, nal, len);
        else if (t == NAL_PPS)
            keep_ps(a, a->pps, &a->pps_len, nal, len);
        break;
    case NAL_SLICE:
    case NAL_IDR:
        if (a->au_vcl && len > 1 && (nal[1] & 0x80))   /* first_mb_in_slice == 0: a new picture */
            au_emit(a, fn, ctx);
        a->au_vcl = true;
        if (t == NAL_IDR)
            a->au_key = true;
        break;
    default:
        break;
    }
    bytes_put(&a->au, sc, 4);
    bytes_put(&a->au, nal, len);
}

void h264_au_feed(h264_au_t *a, const uint8_t *buf, size_t n, h264_au_fn fn, void *ctx)
{
    if (!a->stream) {
        size_t pos = 0, len;
        const uint8_t *nal;
        while (h264_next_nal(buf, n, &pos, &nal, &len))
            au_nal(a, nal, len, fn, ctx);
        au_emit(a, fn, ctx);    /* a buffer ends with a whole picture (or holds only headers) */
        return;
    }
    bytes_put(&a->pend, buf, n);
    /* Complete NALs end where the next start code begins; keep the rest. */
    const uint8_t *p = a->pend.p;
    const size_t pn = a->pend.n;
    size_t s = find_start(p, pn, 0);
    if (s >= pn)
        return;
    for (;;) {
        size_t e = find_start(p, pn, s);
        if (e >= pn)
            break;
        size_t ne = e - 3;
        while (ne > s && p[ne - 1] == 0)
            ne--;
        au_nal(a, p + s, ne - s, fn, ctx);
        s = e;
    }
    /* keep from the start code of the incomplete NAL */
    const size_t keep_from = s - 3;
    memmove(a->pend.p, p + keep_from, pn - keep_from);
    a->pend.n = pn - keep_from;
}

/* ------------------------------------------------------------ fMP4 */

static size_t box_begin(bytes_t *b, const char *type)
{
    size_t at = b->n;
    put32(b, 0);
    bytes_put(b, type, 4);
    return at;
}
static size_t fullbox_begin(bytes_t *b, const char *type, unsigned ver, unsigned flags)
{
    size_t at = box_begin(b, type);
    put32(b, (uint32_t)(ver << 24 | (flags & 0xffffff)));
    return at;
}
static void box_end(bytes_t *b, size_t at) { set32(b, at, (uint32_t)(b->n - at)); }

static void put_matrix(bytes_t *b)
{
    static const uint32_t m[9] = {0x10000, 0, 0, 0, 0x10000, 0, 0, 0, 0x40000000};
    for (int i = 0; i < 9; i++)
        put32(b, m[i]);
}

bool fmp4_init_segment(bytes_t *out, const uint8_t *sps, size_t sps_len, const uint8_t *pps, size_t pps_len)
{
    sps_full_t f;
    if (!parse_sps(sps, sps_len, &f) || !pps_len)
        return false;
    const unsigned w = (unsigned)f.i.width, h = (unsigned)f.i.height;
    bytes_t *b = out;
    b->n = 0;

    size_t ftyp = box_begin(b, "ftyp");
    bytes_put(b, "iso5", 4);
    put32(b, 512);
    bytes_put(b, "iso5iso6mp41avc1", 16);
    box_end(b, ftyp);

    size_t moov = box_begin(b, "moov");
    size_t mvhd = fullbox_begin(b, "mvhd", 0, 0);
    put32(b, 0);            /* creation */
    put32(b, 0);            /* modification */
    put32(b, 1000);         /* timescale */
    put32(b, 0);            /* duration */
    put32(b, 0x00010000);   /* rate */
    put16(b, 0x0100);       /* volume */
    putz(b, 2 + 8);
    put_matrix(b);
    putz(b, 24);            /* pre_defined */
    put32(b, 2);            /* next_track_ID */
    box_end(b, mvhd);

    size_t trak = box_begin(b, "trak");
    size_t tkhd = fullbox_begin(b, "tkhd", 0, 3);
    put32(b, 0);
    put32(b, 0);
    put32(b, 1);            /* track_ID */
    put32(b, 0);
    put32(b, 0);            /* duration */
    putz(b, 8);
    put16(b, 0);            /* layer */
    put16(b, 0);            /* alternate_group */
    put16(b, 0);            /* volume */
    put16(b, 0);
    put_matrix(b);
    put32(b, w << 16);
    put32(b, h << 16);
    box_end(b, tkhd);

    size_t mdia = box_begin(b, "mdia");
    size_t mdhd = fullbox_begin(b, "mdhd", 0, 0);
    put32(b, 0);
    put32(b, 0);
    put32(b, FMP4_TIMESCALE);
    put32(b, 0);
    put16(b, 0x55c4);       /* "und" */
    put16(b, 0);
    box_end(b, mdhd);
    size_t hdlr = fullbox_begin(b, "hdlr", 0, 0);
    put32(b, 0);
    bytes_put(b, "vide", 4);
    putz(b, 12);
    bytes_put(b, "VideoHandler", 13);
    box_end(b, hdlr);

    size_t minf = box_begin(b, "minf");
    size_t vmhd = fullbox_begin(b, "vmhd", 0, 1);
    putz(b, 8);
    box_end(b, vmhd);
    size_t dinf = box_begin(b, "dinf");
    size_t dref = fullbox_begin(b, "dref", 0, 0);
    put32(b, 1);
    size_t url = fullbox_begin(b, "url ", 0, 1);
    box_end(b, url);
    box_end(b, dref);
    box_end(b, dinf);

    size_t stbl = box_begin(b, "stbl");
    size_t stsd = fullbox_begin(b, "stsd", 0, 0);
    put32(b, 1);
    size_t avc1 = box_begin(b, "avc1");
    putz(b, 6);
    put16(b, 1);            /* data_reference_index */
    putz(b, 16);
    put16(b, w);
    put16(b, h);
    put32(b, 0x00480000);
    put32(b, 0x00480000);
    put32(b, 0);
    put16(b, 1);            /* frame_count */
    putz(b, 32);            /* compressorname */
    put16(b, 0x0018);
    put16(b, 0xffff);
    size_t avcc = box_begin(b, "avcC");
    put8(b, 1);
    put8(b, sps[1]);
    put8(b, sps[2]);
    put8(b, sps[3]);
    put8(b, 0xff);          /* 4-byte NAL lengths */
    put8(b, 0xe1);          /* one SPS */
    put16(b, (unsigned)sps_len);
    bytes_put(b, sps, sps_len);
    put8(b, 1);             /* one PPS */
    put16(b, (unsigned)pps_len);
    bytes_put(b, pps, pps_len);
    if (sps[1] == 100 || sps[1] == 110 || sps[1] == 122 || sps[1] == 144) {
        put8(b, 0xfc | f.chroma_format);
        put8(b, 0xf8 | f.depth_luma);
        put8(b, 0xf8 | f.depth_chroma);
        put8(b, 0);         /* no SPS extensions */
    }
    box_end(b, avcc);
    box_end(b, avc1);
    box_end(b, stsd);
    static const char *empty[] = {"stts", "stsc", "stco"};
    for (int i = 0; i < 3; i++) {
        size_t e = fullbox_begin(b, empty[i], 0, 0);
        put32(b, 0);
        box_end(b, e);
    }
    size_t stsz = fullbox_begin(b, "stsz", 0, 0);
    put32(b, 0);
    put32(b, 0);
    box_end(b, stsz);
    box_end(b, stbl);
    box_end(b, minf);
    box_end(b, mdia);
    box_end(b, trak);

    size_t mvex = box_begin(b, "mvex");
    size_t trex = fullbox_begin(b, "trex", 0, 0);
    put32(b, 1);            /* track_ID */
    put32(b, 1);            /* sample description */
    put32(b, 0);
    put32(b, 0);
    put32(b, 0);
    box_end(b, trex);
    box_end(b, mvex);
    box_end(b, moov);
    return true;
}

bool fmp4_fragment(bytes_t *out, uint32_t seq, uint64_t dts, uint32_t duration, bool key, const uint8_t *au,
                   size_t au_len)
{
    bytes_t *b = out;
    b->n = 0;
    /* sample size first: the picture NALs with 4-byte lengths */
    uint32_t size = 0;
    {
        size_t pos = 0, len;
        const uint8_t *nal;
        while (h264_next_nal(au, au_len, &pos, &nal, &len)) {
            const int t = nal[0] & 31;
            if (len && t != NAL_SPS && t != NAL_PPS && t != NAL_AUD)
                size += 4 + (uint32_t)len;
        }
    }
    if (!size)
        return false;

    size_t moof = box_begin(b, "moof");
    size_t mfhd = fullbox_begin(b, "mfhd", 0, 0);
    put32(b, seq);
    box_end(b, mfhd);
    size_t traf = box_begin(b, "traf");
    size_t tfhd = fullbox_begin(b, "tfhd", 0, 0x020000);   /* default-base-is-moof */
    put32(b, 1);
    box_end(b, tfhd);
    size_t tfdt = fullbox_begin(b, "tfdt", 1, 0);
    put64(b, dts);
    box_end(b, tfdt);
    size_t trun = fullbox_begin(b, "trun", 0, 0x000001 | 0x000100 | 0x000200 | 0x000400);
    put32(b, 1);            /* sample_count */
    size_t data_off = b->n;
    put32(b, 0);
    put32(b, duration);
    put32(b, size);
    put32(b, key ? 0x02000000 : 0x01010000);
    box_end(b, trun);
    box_end(b, traf);
    box_end(b, moof);
    set32(b, data_off, (uint32_t)(b->n - moof + 8));

    put32(b, 8 + size);
    bytes_put(b, "mdat", 4);
    size_t pos = 0, len;
    const uint8_t *nal;
    while (h264_next_nal(au, au_len, &pos, &nal, &len)) {
        const int t = nal[0] & 31;
        if (len && t != NAL_SPS && t != NAL_PPS && t != NAL_AUD) {
            put32(b, (uint32_t)len);
            bytes_put(b, nal, len);
        }
    }
    return true;
}
