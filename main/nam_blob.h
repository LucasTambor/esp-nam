#pragma once

#include <stddef.h>
#include <stdint.h>

#include "dsp.h"

/* ENB1 blob produced by tools/nam_to_blob.py. Fills dspData. */
bool nam_blob_load(const uint8_t *data, size_t length, nam::dspData *out);
