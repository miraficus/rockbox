/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "bluetooth/bt.h"
#include "bluetooth/codecs.h"
#include "stack/a2d_m24.h"
#include "tick.h"
#include "voAAC.h"
#include <stdio.h>
#include <string.h>

#define AAC_RATE 44100
#define AAC_BITRATE 128000
#define AAC_SAMPLES 1024
#define AAC_CHANNELS 2
#define AAC_OUTPUT_BYTES 1536
#define AAC_ENCODER_MEMORY (96 * 1024)
#define AAC_MIN_MTU 512

static const unsigned long aac_rates[] = { SAMPR_44 };
static VO_AUDIO_CODECAPI encoder_api;
static VO_HANDLE encoder;
static unsigned char encoder_memory[AAC_ENCODER_MEMORY] __attribute__((aligned(32)));
static size_t encoder_memory_used;
static int16_t pcm[AAC_SAMPLES * AAC_CHANNELS];
static unsigned char encoded[AAC_OUTPUT_BYTES];
static esp_a2d_conn_hdl_t aac_connection;
static uint32_t timestamp;
static unsigned int mtu;
static size_t pcm_filled;
static long last_tick;
static unsigned long sample_credit;
static bool clock_started;
static esp_a2d_mcc_t aac_config;

static VO_U32 aac_alloc(VO_S32 id, VO_MEM_INFO *info)
{
    (void)id;
    size_t size = (size_t)info->Size;
    if (size > sizeof(encoder_memory) - encoder_memory_used)
        return VO_ERR_OUTOF_MEMORY;

    info->VBuffer = encoder_memory + encoder_memory_used;
    encoder_memory_used += (size + 31) & ~(size_t)31;
    return VO_ERR_NONE;
}

static VO_U32 aac_free(VO_S32 id, VO_PTR memory)
{
    /* The encoder owns this arena for the whole connection. */
    (void)id;
    (void)memory;
    return VO_ERR_NONE;
}

static VO_U32 aac_memset(VO_S32 id, VO_PTR dst, VO_U8 value, VO_U32 size)
{
    (void)id;
    memset(dst, value, size);
    return VO_ERR_NONE;
}

static VO_U32 aac_memcpy(VO_S32 id, VO_PTR dst, VO_PTR src, VO_U32 size)
{
    (void)id;
    memcpy(dst, src, size);
    return VO_ERR_NONE;
}

static VO_MEM_OPERATOR memory_ops = {
    .Alloc = aac_alloc,
    .Free = aac_free,
    .Set = aac_memset,
    .Copy = aac_memcpy,
};

void bt_aac_capabilities(esp_a2d_mcc_t *mcc)
{
    *mcc = (esp_a2d_mcc_t) {
        .losc = A2D_M24_INFO_LEN,
        .media_type = A2D_MEDIA_TYPE_AUDIO,
        .codec_type = ESP_A2D_MCT_M24,
        .cie.m24_info = {
            .obj_type = ESP_A2D_M24_CIE_OBJ_TYPE_2_AAC_LC |
                        ESP_A2D_M24_CIE_OBJ_TYPE_4_AAC_LC,
            .samp_freq1 = ESP_A2D_M24_CIE_SF1_44K,
            .ch = ESP_A2D_M24_CIE_CH_2,
            .br1 = AAC_BITRATE >> 16,
            .br2 = (AAC_BITRATE >> 8) & 0xff,
            .br3 = AAC_BITRATE & 0xff,
        },
    };
}

static bool aac_is_acceptable(const esp_a2d_mcc_t *mcc)
{
    if (mcc->losc != A2D_M24_INFO_LEN || mcc->media_type != A2D_MEDIA_TYPE_AUDIO ||
        mcc->codec_type != ESP_A2D_MCT_M24)
        return false;

    const esp_a2d_cie_m24_t *info = &mcc->cie.m24_info;
    unsigned int bitrate = ((unsigned int)info->br1 << 16) | (info->br2 << 8) | info->br3;
    return (info->obj_type & (ESP_A2D_M24_CIE_OBJ_TYPE_2_AAC_LC |
                              ESP_A2D_M24_CIE_OBJ_TYPE_4_AAC_LC)) &&
           (info->samp_freq1 & ESP_A2D_M24_CIE_SF1_44K) &&
           (info->ch & ESP_A2D_M24_CIE_CH_2) &&
           (bitrate == 0 || bitrate >= AAC_BITRATE);
}

static void aac_deinit(void)
{
    if (encoder) {
        encoder_api.Uninit(encoder);
        encoder = NULL;
    }
}

static void aac_feeding_reset(void)
{
    pcm_filled = 0;
    sample_credit = 0;
    clock_started = false;
}

static void aac_init(struct pcm_sink_caps *caps, const struct a2dp_peer_info *peer,
                     esp_a2d_mcc_t *pref_mcc)
{
    aac_deinit();
    if (peer->peer_mtu < AAC_MIN_MTU)
        return;

    VO_CODEC_INIT_USERDATA init = { .memflag = VO_IMF_USERMEMOPERATOR, .memData = &memory_ops };
    AACENC_PARAM params = { .sampleRate = AAC_RATE, .bitRate = AAC_BITRATE,
                           .nChannels = AAC_CHANNELS, .adtsUsed = 0 };
    encoder_memory_used = 0;

    if (voGetAACEncAPI(&encoder_api) != VO_ERR_NONE ||
        encoder_api.Init(&encoder, VO_AUDIO_CodingAAC, &init) != VO_ERR_NONE)
        return;
    if (encoder_api.SetParam(encoder, VO_PID_AAC_ENCPARAM, &params) != VO_ERR_NONE) {
        aac_deinit();
        return;
    }

    bt_aac_capabilities(&aac_config);
    unsigned int peer_objects = peer->peer_caps->cie.m24_info.obj_type;
    aac_config.cie.m24_info.obj_type = (peer_objects & ESP_A2D_M24_CIE_OBJ_TYPE_4_AAC_LC) ?
        ESP_A2D_M24_CIE_OBJ_TYPE_4_AAC_LC : ESP_A2D_M24_CIE_OBJ_TYPE_2_AAC_LC;
    *pref_mcc = aac_config;

    caps->samprs = aac_rates;
    caps->num_samprs = 1;
    caps->default_freq = 0;
    caps->volume_type = PCM_SINK_HWVOL;
    aac_connection = peer->conn_hdl;
    mtu = peer->peer_mtu;
    timestamp = 0;
    aac_feeding_reset();
}

bool bt_aac_ready(void)
{
    return encoder != NULL;
}

static void aac_set_freq(uint32_t rate, esp_a2d_mcc_t *pref_mcc)
{
    (void)rate;
    *pref_mcc = aac_config;
}

static uint64_t aac_period(void)
{
    return 20;
}

static void aac_tick(void)
{
    long now = current_tick;
    unsigned long elapsed = clock_started ? (unsigned long)now - (unsigned long)last_tick : 0;
    clock_started = true;
    last_tick = now;

    /* Allow two frames of catch-up after scheduling delays. */
    if (elapsed > HZ / 10)
        elapsed = HZ / 10;
    sample_credit += elapsed * AAC_RATE;
    if (sample_credit > 2 * AAC_SAMPLES * HZ)
        sample_credit = 2 * AAC_SAMPLES * HZ;

    while (sample_credit >= AAC_SAMPLES * HZ) {
        pcm_filled += bt_read_pcm((uint8_t *)pcm + pcm_filled, sizeof(pcm) - pcm_filled);
        if (pcm_filled < sizeof(pcm))
            return;

        VO_CODECBUFFER input = { .Buffer = (uint8_t *)pcm, .Length = sizeof(pcm) };
        VO_CODECBUFFER output = { .Buffer = encoded, .Length = sizeof(encoded) };
        VO_AUDIO_OUTPUTINFO info;
        pcm_filled = 0;
        sample_credit -= AAC_SAMPLES * HZ;
        uint32_t frame_timestamp = timestamp;
        timestamp += AAC_SAMPLES;
        if (encoder_api.SetInputData(encoder, &input) != VO_ERR_NONE ||
            encoder_api.GetOutputData(encoder, &output, &info) != VO_ERR_NONE ||
            output.Length == 0 || output.Length > sizeof(encoded) || output.Length > mtu)
            continue;

        esp_a2d_audio_buff_t *packet = esp_a2d_audio_buff_alloc(output.Length);
        if (!packet)
            return;
        memcpy(packet->data, encoded, output.Length);
        packet->data_len = output.Length;
        packet->number_frame = 1;
        packet->timestamp = frame_timestamp;
        if (esp_a2d_source_audio_data_send(aac_connection, packet) != ESP_OK)
            esp_a2d_audio_buff_free(packet);
    }
}

static void aac_debug_info(char *buffer, size_t size)
{
    snprintf(buffer, size, "AAC-LC 128 kb/s MTU %u", mtu);
}

struct a2dp_codec a2dp_codec_aac = {
    .codec_id = A2D_CODEC_AAC,
    .is_acceptable = aac_is_acceptable,
    .init = aac_init,
    .deinit = aac_deinit,
    .feeding_reset = aac_feeding_reset,
    .feeding_flush = aac_feeding_reset,
    .get_period = aac_period,
    .tick = aac_tick,
    .set_freq = aac_set_freq,
    .debug_info = aac_debug_info,
};
