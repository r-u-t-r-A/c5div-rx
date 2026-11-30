/* H.264 helpers for the web stream: Annex-B parsing, access units and
 * fragmented MP4 (what browsers take through Media Source Extensions).
 *
 *   annexb   NAL units split on 00 00 01 / 00 00 00 01 start codes
 *   AU       one encoded picture plus any SPS/PPS before it
 *   fMP4     init segment (ftyp+moov, from SPS/PPS) once per connection,
 *            then one moof+mdat fragment per picture
 *
 * Pure code, no I/O (tested in test/test_h264.c). */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { NAL_SLICE = 1, NAL_IDR = 5, NAL_SEI = 6, NAL_SPS = 7, NAL_PPS = 8, NAL_AUD = 9 };

/* Next NAL unit at or after *pos: returns false at the end. The NAL is
 * [*nal, *nal + *len) without its start code (trailing zeros trimmed). */
bool h264_next_nal(const uint8_t *buf, size_t n, size_t *pos, const uint8_t **nal, size_t *len);

typedef struct {
    int width, height;
    uint8_t profile, compat, level;
} h264_sps_info_t;

/* Width and height from an SPS NAL (without start code). */
bool h264_parse_sps(const uint8_t *sps, size_t n, h264_sps_info_t *info);

/* "avc1.PPCCLL" for MediaSource.isTypeSupported(). */
void h264_codec_string(const uint8_t *sps, size_t n, char *out, size_t out_n);

/* Growable byte buffer. */
typedef struct {
    uint8_t *p;
    size_t n, cap;
} bytes_t;
bool bytes_put(bytes_t *b, const void *d, size_t n);
void bytes_free(bytes_t *b);

/* Gathers encoder output into access units. Feed whole encoder buffers
 * (V4L2: one per dequeue) or arbitrary chunks of a byte stream (pipe):
 *  - a buffer with only SPS/PPS is kept and put in front of the next picture
 *  - with `stream` set, the last NAL of a chunk is held until the next
 *    start code shows that it is complete (a byte stream has no buffer ends);
 *    an AUD or a slice with first_mb_in_slice = 0 starts a new AU */
typedef struct {
    bool stream;
    bytes_t pend;           /* stream: bytes not yet split into NALs */
    bytes_t au;             /* the AU being built, Annex-B with 4-byte start codes */
    bool au_vcl, au_key;
    uint8_t sps[64], pps[64];
    size_t sps_len, pps_len;
    uint32_t sps_gen;       /* bumped when the SPS or PPS changes */
} h264_au_t;

typedef void (*h264_au_fn)(void *ctx, const uint8_t *au, size_t n, bool key);

void h264_au_init(h264_au_t *a, bool stream);
void h264_au_free(h264_au_t *a);
/* Feed encoder output; complete AUs go to fn. With !stream, a buffer that
 * holds a picture completes it. */
void h264_au_feed(h264_au_t *a, const uint8_t *buf, size_t n, h264_au_fn fn, void *ctx);

/* ---- fragmented MP4 ---- */

#define FMP4_TIMESCALE 90000

/* ftyp + moov for one H.264 track. Returns false if the SPS cannot be parsed. */
bool fmp4_init_segment(bytes_t *out, const uint8_t *sps, size_t sps_len, const uint8_t *pps, size_t pps_len);

/* moof + mdat with one sample: the AU's picture NALs, length-prefixed
 * (SPS/PPS/AUD dropped, they are in the init segment). dts and duration in
 * FMP4_TIMESCALE units. */
bool fmp4_fragment(bytes_t *out, uint32_t seq, uint64_t dts, uint32_t duration, bool key, const uint8_t *au,
                   size_t au_len);
