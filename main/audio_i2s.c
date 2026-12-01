#include "audio_i2s.h"

#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include <inttypes.h>

#define I2S_BCLK       GPIO_NUM_4
#define I2S_WS         GPIO_NUM_5
#define MIC_DIN        GPIO_NUM_6
#define AMP_DOUT       GPIO_NUM_7

#define AUDIO_RATE     16000
#define AUDIO_BLOCK    256             /* 128 stereo frames per block */
#define AUDIO_TX_Q     8192            /* 512 ms of 16 kHz mono samples */
#define AUDIO_TX_MAX_LATENCY 5120       /* cap speaker queue at 320 ms */
#define AUDIO_TX_START_SAMPLES 1920     /* buffer 120 ms before playback */
#define MIC_VOL_SHIFT  0
#define AMP_GAIN_PERCENT 70              /* phone -> amp headroom, 0..100 */

static const char *TAG = "audio_i2s";
static i2s_chan_handle_t s_tx;
static i2s_chan_handle_t s_rx;
static audio_i2s_mic_cb_t s_mic_cb;
static int32_t s_tx_q[AUDIO_TX_Q];
static volatile uint32_t s_tx_r;
static volatile uint32_t s_tx_w;
static portMUX_TYPE s_tx_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_tx_underruns, s_tx_dropped, s_tx_packets;
static uint32_t s_tx_input_peak, s_tx_input_clips;
static uint8_t s_tx_playing;

static void tx_push(int32_t sample)
{
    uint32_t next;

    portENTER_CRITICAL(&s_tx_mux);
    next = (s_tx_w + 1u) % AUDIO_TX_Q;
    if (next == s_tx_r) {
        s_tx_r = (s_tx_r + 1u) % AUDIO_TX_Q; /* drop oldest on overflow */
        s_tx_dropped++;
    }
    s_tx_q[s_tx_w] = sample;
    s_tx_w = next;
    portEXIT_CRITICAL(&s_tx_mux);
}

static int tx_pop(int32_t *sample)
{
    int have = 0;

    portENTER_CRITICAL(&s_tx_mux);
    uint32_t used = (s_tx_w + AUDIO_TX_Q - s_tx_r) % AUDIO_TX_Q;
    if (!s_tx_playing && used >= AUDIO_TX_START_SAMPLES)
        s_tx_playing = 1;
    if (s_tx_playing && used) {
        *sample = s_tx_q[s_tx_r];
        s_tx_r = (s_tx_r + 1u) % AUDIO_TX_Q;
        have = 1;
    } else if (s_tx_playing) {
        s_tx_playing = 0;
        s_tx_underruns++;
    }
    portEXIT_CRITICAL(&s_tx_mux);
    return have;
}

static void tx_make_room(uint32_t incoming)
{
    uint32_t used;
    uint32_t keep;

    portENTER_CRITICAL(&s_tx_mux);
    used = (s_tx_w + AUDIO_TX_Q - s_tx_r) % AUDIO_TX_Q;
    keep = incoming >= AUDIO_TX_MAX_LATENCY
             ? 0u : AUDIO_TX_MAX_LATENCY - incoming;
    if (used > keep) {
        s_tx_r = (s_tx_r + used - keep) % AUDIO_TX_Q;
        s_tx_dropped += used - keep;
    }
    s_tx_packets++;
    portEXIT_CRITICAL(&s_tx_mux);
}

void audio_i2s_play_pcm8(const uint8_t *pcm, size_t len)
{
    size_t i;

    if (!pcm || !s_tx)
        return;

    len &= ~1u;
    /* Each 8 kHz sample becomes two 16 kHz samples. Numerically that is one
       output sample per input byte. Drop stale queued audio before appending
       a packet so network jitter cannot grow beyond the 320 ms queue cap. */
    tx_make_room((uint32_t)len);
    for (i = 0; i < len; i += 2) {
        int16_t sample = (int16_t)((uint16_t)pcm[i] |
                                   ((uint16_t)pcm[i + 1] << 8));
        int32_t raw = sample;
        uint32_t magnitude = (uint32_t)(raw < 0 ? -raw : raw);
        int32_t scaled = (raw * AMP_GAIN_PERCENT) / 100;
        int32_t s = scaled * 65536;

        portENTER_CRITICAL(&s_tx_mux);
        if (magnitude > s_tx_input_peak) s_tx_input_peak = magnitude;
        if (magnitude >= 32000) s_tx_input_clips++;
        portEXIT_CRITICAL(&s_tx_mux);

        /* 8 kHz PCM -> 16 kHz I2S: duplicate each sample. */
        tx_push(s);
        tx_push(s);
    }
}

static void audio_task(void *arg)
{
    static int32_t in_buf[AUDIO_BLOCK];
    static int32_t out_buf[AUDIO_BLOCK];
    uint8_t net_pcm[AUDIO_BLOCK / 2];
    uint64_t sum_l = 0, sum_r = 0;
    uint32_t count = 0, nz_l = 0, nz_r = 0, clip_l = 0, clip_r = 0;
    int32_t peak_l = 0, peak_r = 0;
    int64_t last_diag = esp_timer_get_time();

    (void)arg;

    for (;;) {
        size_t got = 0;
        esp_err_t err = i2s_channel_read(s_rx, in_buf, sizeof(in_buf),
                                         &got, 1000);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "I2S read failed: %s", esp_err_to_name(err));
            continue;
        }

        size_t frames = (got / sizeof(int32_t)) / 2u;
        size_t net_n = 0;
        for (size_t f = 0; f < frames; f++) {
            int32_t l = in_buf[f * 2u];
            int32_t r = in_buf[f * 2u + 1u];
            int32_t sl = l >> 16, sr = r >> 16;
            int32_t al = sl < 0 ? -sl : sl, ar = sr < 0 ? -sr : sr;
            sum_l += (uint32_t)al; sum_r += (uint32_t)ar;
            if (al > peak_l) peak_l = al;
            if (ar > peak_r) peak_r = ar;
            if (l) nz_l++;
            if (r) nz_r++;
            if (al >= 32000) clip_l++;
            if (ar >= 32000) clip_r++;
            count++;
            /* INMP441 L/R is tied to GND and diagnostics show signal in the
               left slot. The other slot is high impedance, so nonzero noise
               there must never replace a valid zero-crossing sample. */
            int32_t mic = l;
            int32_t play = 0;

            mic >>= MIC_VOL_SHIFT;

            /* The microphone is uplink-only.  The amplifier must play only
               phone/cloud downlink packets; silence when no packet is queued
               so the local microphone is never fed back into the speaker. */
            (void)tx_pop(&play);
            out_buf[f * 2u] = play;
            out_buf[f * 2u + 1u] = play;

            /* 16 kHz mic -> 8 kHz s16le network stream. */
            if ((f & 1u) == 0 && net_n + 2u <= sizeof(net_pcm)) {
                int32_t v = mic >> 16;
                if (v > 32767) v = 32767;
                if (v < -32768) v = -32768;
                net_pcm[net_n++] = (uint8_t)(v & 0xFF);
                net_pcm[net_n++] = (uint8_t)((uint16_t)v >> 8);
            }
        }

        if (esp_timer_get_time() - last_diag >= 5000000 && count) {
            uint32_t tx_used, tx_dropped, tx_underruns, tx_packets, tx_peak, tx_clips;
            portENTER_CRITICAL(&s_tx_mux);
            tx_used = (s_tx_w + AUDIO_TX_Q - s_tx_r) % AUDIO_TX_Q;
            tx_dropped = s_tx_dropped; tx_underruns = s_tx_underruns; tx_packets = s_tx_packets;
            tx_peak = s_tx_input_peak; tx_clips = s_tx_input_clips;
            s_tx_dropped = s_tx_underruns = s_tx_packets = 0;
            s_tx_input_peak = s_tx_input_clips = 0;
            portEXIT_CRITICAL(&s_tx_mux);
            ESP_LOGI(TAG, "speaker diag 5s: packets=%" PRIu32 " underruns=%" PRIu32 " dropped_samples=%" PRIu32 " queue_ms=%" PRIu32 " input_peak=%" PRIu32 " input_clips=%" PRIu32,
                     tx_packets, tx_underruns, tx_dropped, tx_used / 16u, tx_peak, tx_clips);
            ESP_LOGI(TAG, "mic diag 5s: L avg=%" PRIu32 " peak=%" PRId32 " nz=%" PRIu32 "/%" PRIu32 " clip=%" PRIu32
                     " R avg=%" PRIu32 " peak=%" PRId32 " nz=%" PRIu32 "/%" PRIu32 " clip=%" PRIu32,
                     (uint32_t)(sum_l / count), peak_l, nz_l, count, clip_l,
                     (uint32_t)(sum_r / count), peak_r, nz_r, count, clip_r);
            sum_l = sum_r = 0; count = nz_l = nz_r = clip_l = clip_r = 0;
            peak_l = peak_r = 0; last_diag = esp_timer_get_time();
        }

        if (s_mic_cb && net_n)
            s_mic_cb(net_pcm, net_n);

        if (frames) {
            size_t written = 0;
            err = i2s_channel_write(s_tx, out_buf,
                                    frames * 2u * sizeof(int32_t),
                                    &written, 1000);
            if (err != ESP_OK)
                ESP_LOGE(TAG, "I2S write failed: %s", esp_err_to_name(err));
        }
    }
}

int audio_i2s_init(audio_i2s_mic_cb_t mic_cb)
{
    const i2s_chan_config_t chan_cfg =
        I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    i2s_std_config_t cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = I2S_BCLK,
            .ws = I2S_WS,
            .dout = AMP_DOUT,
            .din = MIC_DIN,
        },
    };
    esp_err_t err;

    s_mic_cb = mic_cb;
    err = i2s_new_channel(&chan_cfg, &s_tx, &s_rx);
    if (err != ESP_OK)
        return (int)err;
    err = i2s_channel_init_std_mode(s_tx, &cfg);
    if (err != ESP_OK)
        return (int)err;
    err = i2s_channel_init_std_mode(s_rx, &cfg);
    if (err != ESP_OK)
        return (int)err;
    err = i2s_channel_enable(s_tx);
    if (err != ESP_OK)
        return (int)err;
    err = i2s_channel_enable(s_rx);
    if (err != ESP_OK)
        return (int)err;

    if (xTaskCreatePinnedToCore(audio_task, "audio_i2s", 4096, NULL, 4,
                                NULL, 0) != pdPASS)
        return -1;

    ESP_LOGI(TAG, "I2S ready: 16 kHz 32-bit RX/TX, mic GPIO%d, amp GPIO%d",
             MIC_DIN, AMP_DOUT);
    return 0;
}
