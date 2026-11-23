#pragma once

#include <stddef.h>
#include <stdint.h>
#include <vector>

/* Mono PCM or float WAV. 24-bit samples use the NAM loader scale 1/2^23. */
bool wav_pcm_load(const uint8_t *data, size_t length, std::vector<float> *samples, int *sample_rate);
