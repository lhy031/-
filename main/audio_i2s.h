#pragma once

#include <stddef.h>
#include <stdint.h>

typedef void (*audio_i2s_mic_cb_t)(const uint8_t *pcm, size_t len);

/* Start the INMP441 -> MAX98357A path and the 8 kHz network audio bridge. */
int  audio_i2s_init(audio_i2s_mic_cb_t mic_cb);

/* Queue 8 kHz, 16-bit, mono little-endian PCM for the MAX98357A. */
void audio_i2s_play_pcm8(const uint8_t *pcm, size_t len);
