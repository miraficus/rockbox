#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

bool bt_scan(void);
void bt_save_volume(void);
bool bt_heap_info(void);
bool bt_sbc_bitrate_menu(void);
bool bt_codec_preference_menu(void);
size_t bt_read_pcm(uint8_t *buf, size_t len);