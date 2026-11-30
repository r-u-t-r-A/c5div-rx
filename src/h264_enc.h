/* H.264 encoders for the web stream.
 *
 *   v4l2    the hardware encoder through V4L2 mem2mem (bcm2835-codec on the
 *           Pi, /dev/video11); any stateful M2M encoder that takes YUV420 works
 *   ffmpeg  an `ffmpeg` (libx264) child process; for trying the H.264 viewer
 *           on a PC, too slow for the Zero 2W
 *
 * Pictures go in with h264enc_encode(); complete access units come back
 * through cfg.on_au (v4l2: inside h264enc_encode; ffmpeg: from a reader
 * thread, one picture later). */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "frame.h"

typedef struct {
    const uint8_t *au;      /* Annex-B, 4-byte start codes */
    size_t n;
    bool key;               /* IDR: a viewer can start here */
    double t;               /* the time passed to h264enc_encode */
    const uint8_t *sps, *pps;   /* latest parameter sets (NAL, no start code) */
    size_t sps_len, pps_len;
} h264_out_t;

typedef void (*h264_out_fn)(void *ctx, const h264_out_t *o);

typedef enum { H264_OFF, H264_AUTO, H264_V4L2, H264_FFMPEG } h264_kind_t;

typedef struct {
    h264_kind_t kind;       /* H264_V4L2 or H264_FFMPEG */
    int width, height;
    int fps;
    int kbps;
    int gop;                /* pictures between key frames */
    h264_out_fn on_au;
    void *ctx;
} h264enc_cfg_t;

typedef struct h264enc h264enc_t;

/* Path of a usable V4L2 encoder, or false. */
bool h264enc_find_v4l2(char *path, size_t n);

h264enc_t *h264enc_open(const h264enc_cfg_t *cfg);
/* Returns 0, or -1 when the encoder failed (close and reopen). */
int h264enc_encode(h264enc_t *e, const frame_t *f, double t, bool force_key);
void h264enc_close(h264enc_t *e);
