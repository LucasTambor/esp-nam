#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Tone3000 .namb is not an A2-Full capture. The caller keeps the float DSP. */
#define NAMB_S3_NOT_A2 0
/* `image` holds one 48616-byte CoyoPedal NAMB buffer in PSRAM. */
#define NAMB_S3_OK 1
/* The file is NAMB, but it is truncated, corrupt, or an A2 capture with a bad payload. */
#define NAMB_S3_ERROR (-1)

typedef struct {
    uint8_t *data;
    size_t size;
    int has_loudness;
    float loudness_db;
    /* 1 when `source` is already a 49748-byte prepared CoyoPedal file. */
    int prepared;
} namb_s3_image;

/* Convert an SD .namb into the 48616-byte image A2FullS3Native::load_namb reads.
 * 8-channel A2 weights are copied. 3-channel A2 weights are zero-padded to 8.
 * A CoyoPedal image is copied as-is. `image->data` is PSRAM. Free it with heap_caps_free. */
int namb_s3_convert(const uint8_t *data, size_t size, namb_s3_image *image, char *error, size_t error_capacity);

#ifdef __cplusplus
}
#endif
