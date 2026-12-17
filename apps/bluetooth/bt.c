#include "bluetooth/bt.h"
#include "bluetooth/bt_sw_volume.h"
#include "settings.h"
#include "sound.h"
#define LOGF_ENABLE
#include "action.h"
#include "asm/thread.h"
#include "bluetooth/codecs.h"
#include "bt_hci.h"
#include "btc_av.h"
#include "btc/btc_config.h"
#include "button.h"
#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"
#include "esp_bt_defs.h"
#include "esp_bt_device.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "list.h"
#include "lang.h"
#include "logf.h"
#include "panic.h"
#include "pcm-internal.h"
#include "pcm.h"
#include "pcm_sink.h"
#include "queue.h"
#include "semaphore.h"
#include "splash.h"
#include "stack/a2d_api.h"
#include "stack/a2d_sbc.h"
#include "system.h"
#include "thread.h"
#include "tick.h"
#include "tlsf.h"
#include "misc.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BT_MAX_NAME_LEN 64
#define BT_MAX_ENTRIES 64

typedef struct {
    bool valid;
    esp_bd_addr_t addr;
    int8_t rssi;
    char name[BT_MAX_NAME_LEN];
} bt_list_entry_t;

static bt_list_entry_t bt_entries[BT_MAX_ENTRIES + 1];
static esp_bd_addr_t bt_peer_addr;
static volatile esp_a2d_connection_state_t bt_connection_state;
static volatile bool bt_discovering;
static volatile bool bt_shutting_down;
static volatile bool bt_connect_after_discovery;
static struct semaphore bt_profile_stopped;

static bool prefer_aac;
static bool aac_setup_pending;
static bool retrying_sbc;

bool bt_codec_preference_menu(void)
{
    static const struct opt_items options[] = {
        { "Usual codec order", -1 },
        { "Prefer AAC (experimental)", -1 },
    };
    bool previous = prefer_aac;
    bool usb = set_option("Bluetooth codec", &prefer_aac, RB_BOOL,
                          options, ARRAYLEN(options), NULL);
    if (!usb && prefer_aac != previous)
        splash(2 * HZ, "Reconnect headphones to apply");
    return usb;
}

static bool bt_enabled(void)
{
    return esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_ENABLED;
}

static void bt_stop_playback(void);

static struct a2dp_codec *current_codec = NULL;

#define NUM_CODECS 4

static struct a2dp_codec *codec_list[NUM_CODECS] = {
    &a2dp_codec_ldac,
    &a2dp_codec_aptx_hd,
    &a2dp_codec_aptx,
    &a2dp_codec_sbc,
};

static void bt_app_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param);
static void bt_app_a2d_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param);
static void bt_app_avrc_tg_cb(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t *param);

static bool bluetooth_enable(void)
{
    esp_err_t ret;
    if (esp_bluedroid_get_status() != ESP_BLUEDROID_STATUS_ENABLED) {
        splashf(0, "Enabling bluetooth...");
        const char *error = bt_hci_enable();
        if (error) {
            splashf(HZ * 3, "%s", error);
            return false;
        }
        esp_bluedroid_config_t cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
        cfg.sc_en = true;
        if ((ret = esp_bluedroid_init_with_cfg(&cfg)) != ESP_OK) {
            panicf("%s initialize bluedroid failed: %d", __func__, ret);
        }
        if ((ret = esp_bluedroid_enable()) != ESP_OK) {
            panicf("%s enable bluedroid failed: %d", __func__, ret);
        }
        esp_bt_sp_param_t param_type = ESP_BT_SP_IOCAP_MODE;
        esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_IO;
        if ((ret = esp_bt_gap_set_security_param(param_type, &iocap, sizeof(uint8_t))) != ESP_OK) {
            panicf("%s set security param failed: %d", __func__, ret);
        }
        esp_bt_pin_type_t pin_type = ESP_BT_PIN_TYPE_VARIABLE;
        esp_bt_pin_code_t pin_code;
        esp_bt_gap_set_pin(pin_type, 0, pin_code);
        if ((ret = esp_bt_gap_register_callback(bt_app_gap_cb)) != ESP_OK) {
            panicf("%s set gap cb failed: %d", __func__, ret);
        }
        char device_name[32] = "Rockbox";
        int fd = open_utf8(ROCKBOX_DIR "/playername.txt", O_RDONLY);
        if (fd >= 0) {
            read_line(fd, device_name, sizeof(device_name));
            close(fd);
            device_name[sizeof(device_name)-1] = 0;
        }
        if ((ret = esp_bt_gap_set_device_name(device_name)) != ESP_OK) {
            panicf("%s set device name failed: %d", __func__, ret);
        }
        if ((ret = esp_avrc_ct_init()) != ESP_OK) {
            panicf("%s avrcp ct init failed: %d", __func__, ret);
        }
        if ((ret = esp_avrc_tg_init()) != ESP_OK) {
            panicf("%s avrcp tg init failed: %d", __func__, ret);
        }
        if ((ret = esp_avrc_tg_register_callback(bt_app_avrc_tg_cb)) != ESP_OK) {
            panicf("%s avrcp tg init failed: %d", __func__, ret);
        }

        esp_avrc_psth_bit_mask_t psth = {0};
        esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &psth, ESP_AVRC_PT_CMD_PLAY);
        esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &psth, ESP_AVRC_PT_CMD_PAUSE);
        esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &psth, ESP_AVRC_PT_CMD_STOP);
        esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &psth, ESP_AVRC_PT_CMD_FORWARD);
        esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &psth, ESP_AVRC_PT_CMD_BACKWARD);
        esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &psth, ESP_AVRC_PT_CMD_FAST_FORWARD);
        esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &psth, ESP_AVRC_PT_CMD_REWIND);
        ret = esp_avrc_tg_set_psth_cmd_filter(ESP_AVRC_PSTH_FILTER_SUPPORTED_CMD,
                                                &psth);
        if (ret != ESP_OK) {
            panicf("%s avrcp tg init failed: %d", __func__, ret);
        }

        // esp_avrc_rn_evt_cap_mask_t evt_set = {0};
        // esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &evt_set,
        //                                     ESP_AVRC_RN_PLAY_STATUS_CHANGE);
        // ret = esp_avrc_tg_set_rn_evt_cap(&evt_set);
        // if (ret != ESP_OK) {
        //     panicf("%s avrcp tg init failed: %d", __func__, ret);
        // }

        if ((ret = esp_a2d_source_init()) != ESP_OK) {
            panicf("%s a2dp source init failed: %d", __func__, ret);
        }
        if ((ret = esp_a2d_register_callback(bt_app_a2d_cb)) != ESP_OK) {
            panicf("%s a2dp register callback failed: %d", __func__, ret);
        }
        esp_a2d_mcc_t mcc;
        mcc.losc = A2D_SBC_INFO_LEN;
        mcc.media_type = A2D_MEDIA_TYPE_AUDIO;
        mcc.codec_type = ESP_A2D_MCT_SBC;
        mcc.cie.sbc_info.samp_freq    = ESP_A2D_SBC_CIE_SF_44K | ESP_A2D_SBC_CIE_SF_48K;
        mcc.cie.sbc_info.ch_mode      = ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO;
        mcc.cie.sbc_info.block_len    = ESP_A2D_SBC_CIE_BLOCK_LEN_16;
        mcc.cie.sbc_info.num_subbands = ESP_A2D_SBC_CIE_NUM_SUBBANDS_8;
        mcc.cie.sbc_info.alloc_mthd   = ESP_A2D_SBC_CIE_ALLOC_MTHD_LOUDNESS;
        mcc.cie.sbc_info.min_bitpool  = 3;
        mcc.cie.sbc_info.max_bitpool  = 53;
        if ((ret = esp_a2d_source_register_stream_endpoint(0, &mcc)) != ESP_OK) {
            panicf("%s a2dp register stream endpoint failed: %d", __func__, ret);
        }
        bt_aac_capabilities(&mcc);
        if ((ret = esp_a2d_source_register_stream_endpoint(1, &mcc)) != ESP_OK) {
            panicf("%s AAC endpoint registration failed: %d", __func__, ret);
        }
        if ((ret = esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE)) != ESP_OK) {
            panicf("%s set scan mode failed: %d", __func__, ret);
        }
        esp_bd_addr_t bonded_addrs[BT_MAX_ENTRIES];
        int num_bonded_addrs = BT_MAX_ENTRIES;
        if (esp_bt_gap_get_bond_device_list(&num_bonded_addrs, bonded_addrs) != ESP_OK)
            num_bonded_addrs = 0;
        for (int i = 0; i < num_bonded_addrs; i++) {
            memcpy(bt_entries[i].addr, (bonded_addrs + i), ESP_BD_ADDR_LEN);
            size_t len = BT_MAX_NAME_LEN - 1;
            if (esp_bt_gap_get_bond_device_property(bt_entries[i].addr, "RbDeviceName", bt_entries[i].name, &len) == ESP_OK) {
                bt_entries[i].name[len] = 0;
            } else {
                strncpy(bt_entries[i].name, "Unknown Paired Device", BT_MAX_NAME_LEN);
            }
            bt_entries[i].rssi = -128;
            bt_entries[i].valid = true;
        }
        bt_entries[num_bonded_addrs].valid = false;
    }
    return true;
}

static void bt_start_discovery(void)
{
    if (bt_discovering)
        return;

    bt_discovering = true;
    if (esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 5, 0) != ESP_OK) {
        bt_discovering = false;
        splash(HZ, "Bluetooth search failed");
    }
}

static void bluetooth_disable(void)
{
    semaphore_init(&bt_profile_stopped, 1, 0);
    bt_shutting_down = true;
    aac_setup_pending = false;
    retrying_sbc = false;
    bt_connect_after_discovery = false;
    splash(0, "Disabling Bluetooth...");
    if (bt_discovering)
        esp_bt_gap_cancel_discovery();
    bt_stop_playback();
    bt_save_volume();

    /* Source deinit closes an active stream asynchronously. */
    if (esp_a2d_source_deinit() == ESP_OK &&
        semaphore_wait(&bt_profile_stopped, 5 * HZ) != OBJ_WAIT_SUCCEEDED)
        logf("Bluetooth: A2DP shutdown timed out");
    esp_avrc_ct_deinit();
    esp_avrc_tg_deinit();
    if (esp_bluedroid_disable() != ESP_OK || esp_bluedroid_deinit() != ESP_OK) {
        bt_shutting_down = false;
        splash(HZ, "Bluetooth shutdown failed");
        return;
    }
    bt_hci_disable();
    bt_discovering = false;
    bt_connection_state = ESP_A2D_CONNECTION_STATE_DISCONNECTED;
    bt_shutting_down = false;
}

static int bt_menu_count(void)
{
    if (!bt_enabled())
        return 1;

    int size = 0;
    while (size < BT_MAX_ENTRIES && bt_entries[size].valid)
        size++;
    return size + 2;
}

static bool bt_is_current_peer(const uint8_t *addr)
{
    return bt_connection_state != ESP_A2D_CONNECTION_STATE_DISCONNECTED &&
           memcmp(bt_peer_addr, addr, ESP_BD_ADDR_LEN) == 0;
}

static void bt_connect_peer(void)
{
    if (esp_a2d_source_connect(bt_peer_addr) != ESP_OK) {
        bt_connection_state = ESP_A2D_CONNECTION_STATE_DISCONNECTED;
        logf("Bluetooth: could not queue connection");
        button_queue_post(BUTTON_REDRAW, 0);
    }
}

static void bt_toggle_peer(bt_list_entry_t *entry)
{
    switch (bt_connection_state) {
        case ESP_A2D_CONNECTION_STATE_DISCONNECTED:
            retrying_sbc = false;
            memcpy(bt_peer_addr, entry->addr, ESP_BD_ADDR_LEN);
            bt_connection_state = ESP_A2D_CONNECTION_STATE_CONNECTING;
            if (bt_discovering) {
                bt_connect_after_discovery = true;
                if (esp_bt_gap_cancel_discovery() == ESP_OK)
                    break;
                bt_connect_after_discovery = false;
                bt_connection_state = ESP_A2D_CONNECTION_STATE_DISCONNECTED;
                splash(HZ, "Bluetooth search could not stop");
                break;
            }
            bt_connect_peer();
            break;
        case ESP_A2D_CONNECTION_STATE_CONNECTED:
            if (!bt_is_current_peer(entry->addr)) {
                splash(HZ, "Disconnect the current device first");
                break;
            }
            aac_setup_pending = false;
            bt_connection_state = ESP_A2D_CONNECTION_STATE_DISCONNECTING;
            if (esp_a2d_source_disconnect(entry->addr) != ESP_OK) {
                bt_connection_state = ESP_A2D_CONNECTION_STATE_CONNECTED;
                splash(HZ, "Bluetooth disconnect failed");
            }
            break;
        default:
            break;
    }
}

static int bt_action_callback(int action, struct gui_synclist *lists)
{
    if (action == ACTION_STD_OK) {
        int selected = gui_synclist_get_sel_pos(lists);
        if (selected == 0) {
            if (bt_enabled())
                bluetooth_disable();
            else
                bluetooth_enable();
        } else if (selected == 1 && bt_enabled()) {
            if (bt_connection_state == ESP_A2D_CONNECTION_STATE_DISCONNECTED ||
                bt_connection_state == ESP_A2D_CONNECTION_STATE_CONNECTED)
                bt_start_discovery();
        } else if (selected >= 2 && selected < bt_menu_count()) {
            bt_toggle_peer(&bt_entries[selected - 2]);
        }
        action = ACTION_REDRAW;
    }

    if (action == ACTION_REDRAW)
        gui_synclist_set_nb_items(lists, bt_menu_count());
    return action;
}

static const char *bt_getname(int selected, void *data, char *buffer, size_t buffer_len)
{
    (void)data;
    if (selected == 0)
        return bt_enabled() ? "Bluetooth: On" : "Bluetooth: Off";
    if (selected == 1)
        return bt_discovering ? "Searching..." : "Search devices";

    const bt_list_entry_t *entry = &bt_entries[selected - 2];
    if (!bt_is_current_peer(entry->addr)) {
        if (entry->rssi == -128)
            return entry->name;
        snprintf(buffer, buffer_len, "%s (%d dBm)", entry->name, entry->rssi);
        return buffer;
    }

    const char *status = "Connected";
    if (bt_connection_state == ESP_A2D_CONNECTION_STATE_CONNECTING)
        status = "Connecting";
    else if (bt_connection_state == ESP_A2D_CONNECTION_STATE_DISCONNECTING)
        status = "Disconnecting";
    snprintf(buffer, buffer_len, "%s: %s", status, entry->name);
    return buffer;
}

bool bt_scan(void)
{
    struct simplelist_info info;
    simplelist_info_init(&info, str(LANG_BLUETOOTH), bt_menu_count(), NULL);
    info.scroll_all = false;
    info.action_callback = bt_action_callback;
    info.get_name = bt_getname;

    push_activity_without_refresh(ACTIVITY_BLUETOOTH);
    bool usb = simplelist_show_list(&info);
    pop_current_activity();
    return usb;
}

static void process_inquiry_scan_result(esp_bt_gap_cb_param_t *param)
{
    uint32_t cod = 0;     /* class of device */
    uint8_t *eir = NULL;
    esp_bt_gap_dev_prop_t *p;
    int8_t rssi;

    for (int i = 0; i < param->disc_res.num_prop; i++) {
        p = param->disc_res.prop + i;
        switch (p->type) {
        case ESP_BT_GAP_DEV_PROP_COD:
            cod = *(uint32_t *)(p->val);
            break;
        case ESP_BT_GAP_DEV_PROP_EIR:
            eir = (uint8_t *)(p->val);
            break;
        case ESP_BT_GAP_DEV_PROP_RSSI:
            rssi = *(uint8_t *)(p->val);
        default:
            break;
        }
    }

    // /* search for device with MAJOR service class as "rendering" and "audio" in COD */
    // if (!esp_bt_gap_is_valid_cod(cod) ||
    //         !(esp_bt_gap_get_cod_srvc(cod) & ESP_BT_COD_SRVC_RENDERING) ||
    //         !(esp_bt_gap_get_cod_srvc(cod) & ESP_BT_COD_SRVC_AUDIO)) {
    //     return;
    // }

    if (!esp_bt_gap_is_valid_cod(cod) || eir == NULL) {
        return;
    }

    uint8_t *rmt_bdname = NULL;
    uint8_t rmt_bdname_len = 0;

    /* get complete or short local name from eir data */
    rmt_bdname = esp_bt_gap_resolve_eir_data(eir, ESP_BT_EIR_TYPE_CMPL_LOCAL_NAME, &rmt_bdname_len);
    if (!rmt_bdname) {
        rmt_bdname = esp_bt_gap_resolve_eir_data(eir, ESP_BT_EIR_TYPE_SHORT_LOCAL_NAME, &rmt_bdname_len);
    }
    if (!rmt_bdname) {
        return; // Don't show nameless devices
    }

    int bdname_len = MIN(rmt_bdname_len, BT_MAX_NAME_LEN - 1);

    int i = 0;
    while (i < BT_MAX_ENTRIES && (bt_entries[i].valid && (memcmp(bt_entries[i].addr, param->disc_res.bda, ESP_BD_ADDR_LEN) != 0))) {
        i++;
    }
    if (i < BT_MAX_ENTRIES) {
        memcpy(bt_entries[i].addr, param->disc_res.bda, ESP_BD_ADDR_LEN);
        memcpy(bt_entries[i].name, rmt_bdname, bdname_len);
        bt_entries[i].name[bdname_len] = '\0';
        bt_entries[i].rssi = rssi;
        bt_entries[i].valid = true;
        button_queue_post(BUTTON_REDRAW, 0);
    }
}

static void bt_app_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    if (bt_shutting_down)
        return;

    switch (event) {
        case ESP_BT_GAP_DISC_RES_EVT:
            logf("gap %d " ESP_BD_ADDR_STR, event, ESP_BD_ADDR_HEX(param->disc_res.bda));
            process_inquiry_scan_result(param);
            return;
        case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
            bt_discovering = param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STARTED;
            if (!bt_discovering && bt_connect_after_discovery) {
                bt_connect_after_discovery = false;
                bt_connect_peer();
            }
            button_queue_post(BUTTON_REDRAW, 0);
            return;
        case ESP_BT_GAP_CFM_REQ_EVT:
            logf("gap %d %d", event, param->cfm_req.num_val);
            esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
            break;
        case ESP_BT_GAP_PIN_REQ_EVT: {
            logf("gap %d %d", event, param->pin_req.min_16_digit);
            if (param->pin_req.min_16_digit) {
                esp_bt_pin_code_t pin_code = {0};
                esp_bt_gap_pin_reply(param->pin_req.bda, true, 16, pin_code);
            } else {
                esp_bt_pin_code_t pin_code;
                pin_code[0] = '0';
                pin_code[1] = '0';
                pin_code[2] = '0';
                pin_code[3] = '0';
                esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin_code);
            }
            break;
        }
        case ESP_BT_GAP_READ_REMOTE_NAME_EVT: {
            logf("gap %d %d", event, param->read_rmt_name.stat);
            if (param->read_rmt_name.stat == ESP_BT_STATUS_SUCCESS) {
                param->read_rmt_name.rmt_name[BT_MAX_NAME_LEN - 1] = 0;
                esp_bt_gap_set_bond_device_property(param->read_rmt_name.bda, "RbDeviceName", param->read_rmt_name.rmt_name, strlen(param->read_rmt_name.rmt_name));
            }
            break;
        }
        default:
            logf("gap %d", event);
            return;
    }
}

extern unsigned char btbuf[];

int bt_heap_info_action_callback(int action, struct gui_synclist *lists)
{
    switch (action) {
        case ACTION_NONE:
            return ACTION_REDRAW;
        default:
            return action;
    }
}

const char * bt_heap_info_getname(int selected_item, void * data, char * buffer, size_t buffer_len)
{
    switch (selected_item) {
        case 0:
#ifndef SIMULATOR
            snprintf(buffer, buffer_len, "heap usage: %d/%d", get_used_size(btbuf), get_max_size(btbuf));
            return buffer;
#else
            return "this is sim build you dummy";
#endif
        case 1: {
            const uint8_t *addr = esp_bt_dev_get_address();
            if (addr) {
                snprintf(buffer, buffer_len, "MAC addr: " ESP_BD_ADDR_STR, ESP_BD_ADDR_HEX(addr));
                return buffer;
            } else {
                return "MAC addr: unknown";
            }
        }
        case 2:
            if (current_codec == &a2dp_codec_ldac) {
                return "current codec: LDAC";
            } else if (current_codec == &a2dp_codec_aptx_hd) {
                return "current codec: aptX HD";
            } else if (current_codec == &a2dp_codec_aptx) {
                return "current codec: aptX";
            } else if (current_codec == &a2dp_codec_sbc) {
                return "current codec: SBC";
            } else if (current_codec == &a2dp_codec_aac) {
                return "current codec: AAC-LC";
            } else {
                return "current codec: unknown";
            }
        case 3:
            if (current_codec != NULL && current_codec->debug_info != NULL) {
                strcpy(buffer, "codec info: ");
                current_codec->debug_info(buffer + 12, buffer_len - 12);
                return buffer;
            } else {
                return "codec info: N/A";
            }
        case 4:
            snprintf(buffer, buffer_len, "real sink sampr: %lu", pcm_current_sink_caps()->samprs[pcm_get_current_sink()->configured_freq]);
            return buffer;
        case 5:
            snprintf(buffer, buffer_len, "A2DP queue drops: %lu",
                     (unsigned long)esp_a2d_source_audio_queue_drops());
            return buffer;
        default:
            return "Unknown item!!";
    }
}

bool bt_heap_info(void)
{
    struct simplelist_info info;

    simplelist_info_init(&info, "Bluetooth debug info:", 6, NULL);
    info.scroll_all = false;
    info.action_callback = bt_heap_info_action_callback;
    info.get_name = bt_heap_info_getname;
    return simplelist_show_list(&info);
}

static volatile esp_a2d_audio_state_t bt_current_state = ESP_A2D_AUDIO_STATE_SUSPEND;

uint32_t bt_codec_stack[(DEFAULT_STACK_SIZE + 8192) / sizeof(uint32_t)];
static unsigned int bt_codec_thread;


static void bt_codec_task(void)
{
    int64_t next_ms = (((int64_t)current_tick) * 1000) / HZ;
    while (esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_ENABLED && bt_current_state == ESP_A2D_AUDIO_STATE_STARTED) {
        uint64_t ticked = 0;
        do {
            if (ticked > (1000 / HZ)) {
                ticked %= (1000 / HZ);
                yield();
            }
            if (current_codec == NULL) {
                thread_exit();
                return;
            }
            current_codec->tick();
            next_ms += current_codec->get_period();
            ticked += current_codec->get_period();
        } while (bt_current_state == ESP_A2D_AUDIO_STATE_STARTED &&
                 (next_ms * HZ) / 1000 <= current_tick);
        if (bt_current_state == ESP_A2D_AUDIO_STATE_STARTED)
            sleep(((next_ms * HZ) / 1000) - current_tick);
    }
    if (current_codec == NULL) {
        thread_exit();
        return;
    }
    current_codec->feeding_flush();
    thread_exit();
}

static esp_a2d_conn_hdl_t conn_hdl;
static bool sampr_switch_ongoing = false;
static struct semaphore sink_control_sem;
static struct event_queue sink_control_queue;
static esp_a2d_mcc_t new_pref_mcc;
struct pcm_sink bt_pcm_sink;
static esp_a2d_mcc_t peer_caps;
static esp_a2d_mcc_t sbc_fallback_caps;
static struct a2dp_peer_info bt_peer_info;
static bool have_sbc_fallback;

static int sink_suspended = 1;

#define BT_VOLUME_MAX 127
#define BT_VOLUME_DEFAULT 64
#define BT_VOLUME_KEY "RockboxVolume"

static int bt_volume = BT_VOLUME_DEFAULT;
static int bt_balance;
static int bt_saved_volume = BT_VOLUME_DEFAULT;
static char bt_volume_peer[18];

static void bt_update_volume(bool imm);

static void bt_load_volume(const uint8_t *addr)
{
    btc_config_lock();
    snprintf(bt_volume_peer, sizeof(bt_volume_peer), ESP_BD_ADDR_STR,
             ESP_BD_ADDR_HEX(addr));
    int volume = BT_VOLUME_DEFAULT;
    btc_config_get_int(bt_volume_peer, BT_VOLUME_KEY, &volume);
    if (volume < 0 || volume > BT_VOLUME_MAX)
        volume = BT_VOLUME_DEFAULT;
    bt_saved_volume = bt_volume = volume;
    btc_config_unlock();
}

void bt_save_volume(void)
{
    if (esp_bluedroid_get_status() != ESP_BLUEDROID_STATUS_ENABLED)
        return;

    btc_config_lock();
    int volume = bt_volume;
    if (bt_volume_peer[0] && volume != bt_saved_volume) {
        btc_config_set_int(bt_volume_peer, BT_VOLUME_KEY, volume);
        btc_config_flush();
        bt_saved_volume = volume;
    }
    btc_config_unlock();
}

bool bt_sink_suspend(void) {
    if (++sink_suspended == 1) {
        logf("suspending playback: sink locked");
        if (semaphore_wait(&sink_control_sem, TIMEOUT_NOBLOCK) == OBJ_WAIT_SUCCEEDED) {
            esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_SUSPEND);
        } else {
            queue_post(&sink_control_queue, 1, ESP_A2D_MEDIA_CTRL_SUSPEND);
        }
        return true;
    }
    return false;
}
bool bt_sink_resume(void) {
    if (--sink_suspended == 0) {
        logf("starting playback: sink unlocked");
        if (semaphore_wait(&sink_control_sem, TIMEOUT_NOBLOCK) == OBJ_WAIT_SUCCEEDED) {
            esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_START);
        } else {
            queue_post(&sink_control_queue, 1, ESP_A2D_MEDIA_CTRL_START);
        }
        return true;
    }
    return false;
}

static void bt_join_codec(void)
{
    bt_current_state = ESP_A2D_AUDIO_STATE_SUSPEND;
    if (bt_codec_thread) {
        thread_wait(bt_codec_thread);
        bt_codec_thread = 0;
    }
}

static void bt_stop_playback(void)
{
    bt_join_codec();
    if (current_codec != NULL) {
        pcm_switch_sink(PCM_SINK_BUILTIN);
        sound_set_balance(global_settings.balance);
        current_codec->deinit();
        current_codec = NULL;
    }
}

static bool bt_configure_codec(void)
{
    esp_a2d_mcc_t config = {0};
    current_codec->init(&bt_pcm_sink.caps, &bt_peer_info, &config);
    if (current_codec == &a2dp_codec_aac && !bt_aac_ready())
        return false;
    return esp_a2d_source_set_pref_mcc(conn_hdl, &config) == ESP_OK;
}

static bool bt_fallback_to_sbc(void)
{
    aac_setup_pending = false;
    if (!have_sbc_fallback)
        return false;

    logf("AAC setup failed, falling back to SBC");
    bt_stop_playback();
    current_codec = &a2dp_codec_sbc;
    peer_caps = sbc_fallback_caps;
    return bt_configure_codec();
}

static void bt_app_a2d_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param) {
    if (bt_shutting_down) {
        if (event == ESP_A2D_PROF_STATE_EVT &&
            param->a2d_prof_stat.init_state == ESP_A2D_DEINIT_SUCCESS)
            semaphore_release(&bt_profile_stopped);
        return;
    }
    switch (event) {
        case ESP_A2D_CONNECTION_STATE_EVT:
            logf("a2d %d %d", event, param->conn_stat.state);
            if (bt_connection_state != ESP_A2D_CONNECTION_STATE_DISCONNECTED &&
                !bt_is_current_peer(param->conn_stat.remote_bda))
                return;

            memcpy(bt_peer_addr, param->conn_stat.remote_bda, ESP_BD_ADDR_LEN);
            if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
                semaphore_init(&sink_control_sem, 1, 0);
                queue_init(&sink_control_queue, false);
                sink_suspended = 1;
                sampr_switch_ongoing = false;
                bt_current_state = ESP_A2D_AUDIO_STATE_SUSPEND;
                bt_load_volume(param->conn_stat.remote_bda);
                bt_balance = global_settings.balance;
                bt_update_volume(true);
                esp_bt_gap_read_remote_name(param->conn_stat.remote_bda);
            } else if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED || param->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTING) {
                bt_stop_playback();
                bt_save_volume();
                btc_config_lock();
                bt_volume_peer[0] = '\0';
                btc_config_unlock();
            }
            bt_connection_state = param->conn_stat.state;
            if (bt_connection_state == ESP_A2D_CONNECTION_STATE_DISCONNECTED &&
                aac_setup_pending && !retrying_sbc) {
                aac_setup_pending = false;
                retrying_sbc = true;
                if (esp_a2d_source_connect(bt_peer_addr) == ESP_OK)
                    bt_connection_state = ESP_A2D_CONNECTION_STATE_CONNECTING;
            }
            button_queue_post(BUTTON_REDRAW, 0);
            return;
        case ESP_A2D_MEDIA_CTRL_ACK_EVT:
            if (bt_connection_state != ESP_A2D_CONNECTION_STATE_CONNECTED || current_codec == NULL)
                return;
            logf("a2d %d %d %d", event, param->media_ctrl_stat.cmd, param->media_ctrl_stat.status);
            if (param->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY) {
                bt_balance = global_settings.balance;
                bt_update_volume(true);
                pcm_switch_sink(PCM_SINK_BLUETOOTH);
                
            } else if (sampr_switch_ongoing && param->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_SUSPEND) {
                esp_a2d_source_set_pref_mcc(conn_hdl, &new_pref_mcc);
            }
            if (param->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_SUSPEND && param->media_ctrl_stat.status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) {
                bt_join_codec();
            } else if (param->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_START && param->media_ctrl_stat.status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) {
                bt_join_codec();
                current_codec->feeding_reset();
                bt_current_state = ESP_A2D_AUDIO_STATE_STARTED;
                bt_codec_thread = create_thread(bt_codec_task, bt_codec_stack,
                                               sizeof(bt_codec_stack), 0, "bt_codec"
                                               IF_PRIO(, PRIORITY_BLUETOOTH));
            }
            struct queue_event ev;
            queue_wait_w_tmo(&sink_control_queue, &ev, TIMEOUT_NOBLOCK);
            if (ev.id == 1) {
                esp_a2d_media_ctrl(ev.data);
            } else if (ev.id == SYS_TIMEOUT) {
                semaphore_release(&sink_control_sem);
            }
            return;
        case ESP_A2D_REPORT_SNK_CODEC_CAPS_EVT:
            if (!current_codec)
                return;
            conn_hdl = param->a2d_report_snk_codec_caps_stat.conn_hdl;
            bt_peer_info = (struct a2dp_peer_info) {
                .peer_mtu = param->a2d_report_snk_codec_caps_stat.mtu,
                .peer_caps = &peer_caps,
                .conn_hdl = conn_hdl,
                .is_edr = btc_av_is_peer_edr(),
            };
            aac_setup_pending = current_codec == &a2dp_codec_aac;
            if (!bt_configure_codec() &&
                (!aac_setup_pending || !bt_fallback_to_sbc()))
                esp_a2d_source_disconnect(bt_peer_addr);
            return;
        case ESP_A2D_REPORT_SNK_ALL_CODEC_CAPS_EVT: {
            if (bt_connection_state == ESP_A2D_CONNECTION_STATE_CONNECTED && current_codec)
                return;
            unsigned int count = param->a2d_report_snk_all_codec_caps_stat.sep_num;
            const esp_a2d_sep_mcc_t *seps = param->a2d_report_snk_all_codec_caps_stat.sep_mcc;
            have_sbc_fallback = false;
            aac_setup_pending = false;
            current_codec = NULL;
            for (unsigned int i = 0; i < count; i++) {
                if (a2dp_codec_sbc.is_acceptable(&seps[i].mcc)) {
                    sbc_fallback_caps = seps[i].mcc;
                    have_sbc_fallback = true;
                    break;
                }
            }

            if (retrying_sbc && have_sbc_fallback) {
                current_codec = &a2dp_codec_sbc;
                peer_caps = sbc_fallback_caps;
                return;
            }
            if (prefer_aac && !retrying_sbc) {
                for (unsigned int i = 0; i < count; i++) {
                    if (a2dp_codec_aac.is_acceptable(&seps[i].mcc)) {
                        current_codec = &a2dp_codec_aac;
                        peer_caps = seps[i].mcc;
                        return;
                    }
                }
            }
            if (prefer_aac && have_sbc_fallback) {
                current_codec = &a2dp_codec_sbc;
                peer_caps = sbc_fallback_caps;
                return;
            }
            for (int codec_idx = 0; codec_idx < NUM_CODECS; codec_idx++) {
                for (unsigned int i = 0; i < count; i++) {
                    if (codec_list[codec_idx]->is_acceptable(&seps[i].mcc)) {
                        current_codec = codec_list[codec_idx];
                        peer_caps = seps[i].mcc;
                        return;
                    }
                }
            }
            return;
        }
        case ESP_A2D_SRC_SET_PREF_MCC_EVT:
            if (bt_connection_state != ESP_A2D_CONNECTION_STATE_CONNECTED)
                return;
            logf("a2d codec configuration status %d", param->a2d_set_pref_mcc_stat.set_status);
            if (param->a2d_set_pref_mcc_stat.set_status != ESP_BT_STATUS_SUCCESS && aac_setup_pending) {
                if (!bt_fallback_to_sbc())
                    esp_a2d_source_disconnect(bt_peer_addr);
                return;
            }
            aac_setup_pending = false;
            if (sampr_switch_ongoing) {
                sampr_switch_ongoing = false;
                logf("starting playback: sampr switch done");
                bt_sink_resume();
            } else if (param->a2d_set_pref_mcc_stat.set_status == ESP_BT_STATUS_SUCCESS) {
                esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
            } else {
                esp_a2d_source_disconnect(bt_peer_addr);
            }
            return;
        case ESP_A2D_AUDIO_STATE_EVT:
            logf("a2d %d %d\n", event, param->audio_stat.state);
        default:
            logf("a2d %d\n", event);
        return;
    }
}

static void bt_app_avrc_tg_cb(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t *param) {
    switch (event) {
        case ESP_AVRC_TG_CONNECTION_STATE_EVT:
            logf("avrc-tg %d %d", event, param->conn_stat.connected);
            break;
        case ESP_AVRC_TG_REMOTE_FEATURES_EVT:
            logf("avrc-tg %d %d %d", event, param->rmt_feats.ct_feat_flag, param->rmt_feats.feat_mask);
            break;
        case ESP_AVRC_TG_PASSTHROUGH_CMD_EVT:
            logf("avrc-tg %d %d %d", event, param->psth_cmd.key_code, param->psth_cmd.key_state);
            if (param->psth_cmd.key_state == 1) {
                switch (param->psth_cmd.key_code) {
                    case ESP_AVRC_PT_CMD_PLAY:
                    case ESP_AVRC_PT_CMD_PAUSE:
                        button_queue_post(BUTTON_MULTIMEDIA_PLAYPAUSE, 0);
                        break;
                    case ESP_AVRC_PT_CMD_STOP:
                        button_queue_post(BUTTON_MULTIMEDIA_STOP, 0);
                        break;
                    case ESP_AVRC_PT_CMD_FORWARD:
                        button_queue_post(BUTTON_MULTIMEDIA_NEXT, 0);
                        break;
                    case ESP_AVRC_PT_CMD_BACKWARD:
                        button_queue_post(BUTTON_MULTIMEDIA_PREV, 0);
                        break;
                    case ESP_AVRC_PT_CMD_REWIND:
                        button_queue_post(BUTTON_MULTIMEDIA_REW, 0);
                        break;
                    case ESP_AVRC_PT_CMD_FAST_FORWARD:
                        button_queue_post(BUTTON_MULTIMEDIA_FFWD, 0);
                        break;
                }
            }
            break;
        case ESP_AVRC_TG_REGISTER_NOTIFICATION_EVT:
            logf("avrc-tg %d %d", event, param->reg_ntf.event_id);
            break;
        default:
            logf("avrc-tg %d", event);
            return;
    }
}

static const void *pcm_data_start = NULL;
static size_t  pcm_data_size = 0;
static int     audio_locked = 0;
struct pcm_sink bt_pcm_sink;

void bt_sink_init(void) {
}

void bt_sink_postinit(void) {
}

void bt_sink_lock(void) {
    audio_locked++;
}

void bt_sink_unlock(void) {
    audio_locked--;
}

void bt_sink_set_freq(uint16_t freq) {
    /* The experimental AAC endpoint always uses 44.1 kHz. */
    if (current_codec == &a2dp_codec_aac)
        return;

    sampr_switch_ongoing = true;

    logf("suspending playback: sampr switch start, to %d", freq);

    bt_sink_suspend();
    current_codec->set_freq(bt_pcm_sink.caps.samprs[freq], &new_pref_mcc);

    if (bt_current_state == ESP_A2D_AUDIO_STATE_SUSPEND) {
        esp_a2d_source_set_pref_mcc(conn_hdl, &new_pref_mcc);
    }
}

void bt_sink_play(const void* addr, size_t size) {
    pcm_data_start = addr;
    pcm_data_size = size;
    logf("starting playback: starting to play");
    bt_sink_resume();
    pcm_play_dma_status_callback(PCM_DMAST_STARTED);
}

void bt_sink_stop(void) {
    pcm_data_start = NULL;
    pcm_data_size = 0;
    logf("suspending playback: stopped playing");
    bt_sink_suspend();
}

static bool get_new_buf_maybe(void) {
    bool ret = pcm_play_dma_complete_callback(PCM_DMAST_OK, &pcm_data_start, &pcm_data_size);
    if (ret) {
        pcm_play_dma_status_callback(PCM_DMAST_STARTED);
    }
    return ret;
}

size_t bt_read_pcm(uint8_t *buf, size_t len) {
    if (len <= 0 || buf == NULL) {
        return 0;
    }
    size_t written = 0;
    if (pcm_data_start != NULL && audio_locked == 0) {
        while (len > 0 && (pcm_data_size > 0 || get_new_buf_maybe())) {
            size_t sent = MIN(pcm_data_size, len);
            bt_sw_volume_copy_buffer(buf, pcm_data_start, sent);
            pcm_data_start += sent;
            pcm_data_size -= sent;
            buf += sent;
            len -= sent;
            written += sent;
        }
    } else {
        // Transmit digital silence
        written = len;
        memset(buf, 0, len);
    }
    return written;
}

static void bt_update_volume(bool imm)
{
    /* Attenuate the PCM from the first packet, regardless of the headset's
     * reported absolute volume or the order of its AVRCP notifications. */
    if (bt_volume == 0) {
        bt_sw_volume_set_volume(-730, -730, imm);
        return;
    }

    int volume = (bt_volume - BT_VOLUME_MAX) * 5;
    int l = volume, r = volume;
    if (bt_balance > 0) {
        l -= (l + 730) * bt_balance / 100;
    } else if (bt_balance < 0) {
        r += (r + 730) * bt_balance / 100;
    }
    bt_sw_volume_set_volume(l, r, imm);
}

static int bt_get_volume(void)
{
    return bt_volume - BT_VOLUME_MAX;
}

static void bt_set_volume(int volume)
{
    bt_volume = MIN(MAX(volume + BT_VOLUME_MAX, 0), BT_VOLUME_MAX);
    bt_update_volume(false);
}

static void bt_set_balance(int balance)
{
    bt_balance = balance;
    bt_update_volume(false);
}

static void bt_adjust_volume(int steps)
{
    bt_set_volume(bt_get_volume() + steps);
}

struct pcm_sink_volume bt_pcm_sink_volume = {
    .volume_min = -BT_VOLUME_MAX,
    .volume_max = 0,
    .volume_default = BT_VOLUME_DEFAULT - BT_VOLUME_MAX,
    .volume_step = 1,
    .volume_numdecimals = 0,
    .volume_unit = "",
    .get_volume = bt_get_volume,
    .set_volume = bt_set_volume,
    .set_balance = bt_set_balance,
    .adjust_volume = bt_adjust_volume,
};

struct pcm_sink bt_pcm_sink = {
    .caps = {
        .samprs       = NULL,
        .num_samprs   = -1,
        .default_freq = -1,
        .volume_type  = -1,
    },
    .ops = {
        .init     = bt_sink_init,
        .postinit = bt_sink_postinit,
        .set_freq = bt_sink_set_freq,
        .lock     = bt_sink_lock,
        .unlock   = bt_sink_unlock,
        .play     = bt_sink_play,
        .stop     = bt_sink_stop,
    },
    .volume = &bt_pcm_sink_volume,
};