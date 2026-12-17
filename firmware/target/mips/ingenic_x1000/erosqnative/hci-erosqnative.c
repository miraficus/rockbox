/***************************************************************************
 *             __________               __   ___.
 *   Open      \______   \ ____   ____ |  | _\_ |__   _______  ___
 *   Source     |       _//  _ \_/ ___\|  |/ /| __ \ /  _ \  \/  /
 *   Jukebox    |    |   (  <_> )  \___|    < | \_\ (  <_> > <  <
 *   Firmware   |____|_  /\____/ \___  >__|_ \|___  /\____/__/\_ \
 *                     \/            \/     \/    \/            \/
 * $Id$
 *
 * Copyright (C) 2026 Skye Green
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This software is distributed on an "AS IS" basis, WITHOUT WARRANTY OF ANY
 * KIND, either express or implied.
 *
 ****************************************************************************/

#include <stdint.h>
#include "bt_hci.h"
#include "devicedata.h"
#include "esp_bluedroid_hci.h"
#include "esp_bt_main.h"
#include "fcntl.h"
#include "file.h"
#include "gpio-ingenic.h"
#include "kernel.h"
#include "panic.h"
#include "thread.h"
#include "uart-x1000.h"
#include "semaphore.h"

const char *erosqnative_csr8811_boot(void);

#ifdef BT_DEBUG_PCAP
#include "mutex.h"
#include "tick.h"

static int hci_log_fd = -1;
static struct mutex hci_log_mutex;

typedef struct {
    uint32_t seconds;
    uint32_t microseconds;
    uint32_t captured_packet_length;
    uint32_t original_packet_length;
    uint32_t direction;
} pcap_header_t;

#define HCI_STACK_SIZE (DEFAULT_STACK_SIZE + HCI_RECV_BUF_SIZE + 1024)
#else
#define HCI_STACK_SIZE (DEFAULT_STACK_SIZE + HCI_RECV_BUF_SIZE)
#endif

static volatile bool hci_running;
static unsigned int hci_thread;

static bool hci_read_uart(uint8_t *data, size_t len)
{
    while (len > 0 && hci_running) {
        size_t received = uart_rx_timeout(PORT_UART0, data, len, HZ / 5);
        data += received;
        len -= received;
    }
    return len == 0;
}

void hci_send_uart(uint8_t *data, uint16_t len) {
#ifdef BT_DEBUG_PCAP
    if (hci_log_fd != -1) {
        mutex_lock(&hci_log_mutex);
        pcap_header_t header = {
            .seconds = current_tick,
            .microseconds = 0,
            .captured_packet_length = len + 4,
            .original_packet_length = len + 4,
            .direction = 0x01000000,
        };
        write(hci_log_fd, &header, 20);
        write(hci_log_fd, data, len);
        fsync(hci_log_fd);
        mutex_unlock(&hci_log_mutex);
    }
#endif
    uart_tx(PORT_UART0, data, len);
}

size_t hci_recv_uart(uint8_t *data, size_t len) {
    if (len == 0) {
        panicf("hci recv buffer too small, got %u but wanted at least 1", len);
    }
    size_t recvd = hci_read_uart(data, 1) ? 1 : 0;
    if (recvd > 0) {
        size_t expected;
        if (data[0] == 0x01) {
            if (len < 4) {
                panicf("hci recv buffer too small, got %u but wanted at least 4", len);
            }
            if (!hci_read_uart(data + recvd, 4 - recvd))
                return 0;
            recvd = 4;
            expected = (((size_t) data[3]) & 0xFF) + 4;
        } else if (data[0] == 0x02) {
            if (len < 5) {
                panicf("hci recv buffer too small, got %u but wanted at least 5", len);
            }
            if (!hci_read_uart(data + recvd, 5 - recvd))
                return 0;
            recvd = 5;
            expected = ((size_t)data[3] | ((size_t)data[4] << 8)) + 5;
        } else if (data[0] == 0x03) {
            if (len < 4) {
                panicf("hci recv buffer too small, got %u but wanted at least 4", len);
            }
            if (!hci_read_uart(data + recvd, 4 - recvd))
                return 0;
            recvd = 4;
            expected = (((size_t) data[3]) & 0xFF) + 4;
        } else if (data[0] == 0x04) {
            if (len < 3) {
                panicf("hci recv buffer too small, got %u but wanted at least 3", len);
            }
            if (!hci_read_uart(data + recvd, 3 - recvd))
                return 0;
            recvd = 3;
            expected = (((size_t) data[2]) & 0xFF) + 3;
        } else if (data[0] == 0x05) {
            if (len < 5) {
                panicf("hci recv buffer too small, got %u but wanted at least 5", len);
            }
            if (!hci_read_uart(data + recvd, 5 - recvd))
                return 0;
            recvd = 5;
            expected = ((size_t)data[3] | ((size_t)data[4] << 8)) + 5;
        } else {
            // Unknown frame type.
            // Panic.
            panicf("hci got unknown frame type %d", data[0]);
        }
        if (len < expected) {
            panicf("hci recv buffer too small, got %u but wanted at least %u", len, expected);
        }
        if (!hci_read_uart(data + recvd, expected - recvd))
            return 0;
        recvd = expected;
#ifdef BT_DEBUG_PCAP
        if (hci_log_fd != -1) {
            mutex_lock(&hci_log_mutex);
            pcap_header_t header = {
                .seconds = current_tick,
                .microseconds = 0,
                .captured_packet_length = recvd + 4,
                .original_packet_length = recvd + 4,
                .direction = 0x00000000,
            };
            write(hci_log_fd, &header, 20);
            write(hci_log_fd, data, recvd);
            fsync(hci_log_fd);
            mutex_unlock(&hci_log_mutex);
        }
#endif
    }
    return recvd;
}

bool hci_check_send_available_uart(void) {
    return true;
}

const esp_bluedroid_hci_driver_callbacks_t *hci_callbacks;
struct semaphore hci_callbacks_sem;

esp_err_t hci_register_host_callback_uart(const esp_bluedroid_hci_driver_callbacks_t *callback) {
    if (hci_callbacks != NULL) {
        return ESP_FAIL;
    }
    hci_callbacks = callback;
    semaphore_release(&hci_callbacks_sem);
    return ESP_OK;
}

#define HCI_RECV_BUF_SIZE 1026

uint32_t hci_stack[HCI_STACK_SIZE / sizeof(uint32_t)];

void bluetooth_hci_task(void)
{
    uint8_t buf[HCI_RECV_BUF_SIZE];

    semaphore_wait(&hci_callbacks_sem, TIMEOUT_BLOCK);

    while (hci_running) {
        size_t recvd = hci_recv_uart(buf, HCI_RECV_BUF_SIZE);
        if (!hci_running ||
            esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_UNINITIALIZED)
            break;
        if (recvd != 0)
            hci_callbacks->notify_host_recv(buf, recvd);
    }
    hci_callbacks = NULL;
}

static void hci_start_hw4(int hcd_file)
{
    uint8_t buf[HCI_RECV_BUF_SIZE];

    // HCI_Reset
    hci_send_uart((uint8_t[]){0x01, 0x03, 0x0c, 0x00}, 4);
    hci_recv_uart(buf, HCI_RECV_BUF_SIZE);

    // Download_Minidriver
    hci_send_uart((uint8_t[]){0x01, 0x2e, 0xfc, 0x00}, 4);
    hci_recv_uart(buf, HCI_RECV_BUF_SIZE);

    sleep(HZ / 20);

    while (read(hcd_file, buf + 1, 3) > 0) {
        read(hcd_file, buf + 4, buf[3]);
        buf[0] = 0x01;
        hci_send_uart(buf, ((size_t) buf[3]) + 4);
        hci_recv_uart(buf, HCI_RECV_BUF_SIZE);
    }

    close(hcd_file);

    // HCI_Reset
    hci_send_uart((uint8_t[]){0x01, 0x03, 0x0c, 0x00}, 4);
    hci_recv_uart(buf, HCI_RECV_BUF_SIZE);

    // Update_UART_Baud_Rate
    // Encoded_Baud_Rate: 0x0000 (unused)
    // Explicit_Baud_Rate: 0x002dc6c0 (DEC 3000000)
    hci_send_uart((uint8_t[]){0x01, 0x18, 0xfc, 0x06, 0x00, 0x00, 0xc0, 0xc6, 0x2d, 0x00}, 10);
    hci_recv_uart(buf, HCI_RECV_BUF_SIZE);

    uart_set_baud(PORT_UART0, 3000000);
}

static void hci_power(bool enabled)
{
    if (device_data.hw_rev == 4) {
        gpio_set_level(GPIO_BT_REG_ON_HW4, enabled);
        return;
    }

    /* F20 V3.3 stock rfkill sequence: switch the module supply, pulse
     * REG_ON, then route the RTC's 32 kHz output to PB26. */
    if (enabled) {
        gpio_set_level(GPIO_BT_PWR, 1);
        sleep(1);
        gpio_set_level(GPIO_BT_REG_ON_HW1, 0);
        sleep(1);
        gpio_set_level(GPIO_BT_REG_ON_HW1, 1);
        gpio_set_function(GPIO_BT_CLK32K_HW3, GPIOF_DEVICE(0));
    } else {
        gpio_set_function(GPIO_BT_CLK32K_HW3, GPIOF_INPUT);
        gpio_set_level(GPIO_BT_REG_ON_HW1, 0);
        gpio_set_level(GPIO_BT_PWR, 0);
    }
}

unsigned int bt_hci_sbc_bitrate_limit(void)
{
    return device_data.hw_rev == 3 ? 229 : 0;
}

const char *bt_hci_enable(void)
{
    if (device_data.hw_rev != 3 && device_data.hw_rev != 4)
        return "Bluetooth: unsupported hardware revision";

    int hcd_file = -1;
    if (device_data.hw_rev == 4) {
        hcd_file = open(ROCKBOX_DIR "/fw/erosqnative_hw4.hcd", O_RDONLY);
        if (hcd_file < 0)
            return "Bluetooth: missing HW4 chip firmware";
    }

    uart_init(PORT_UART0, 115200);
    hci_running = true;
    hci_power(true);
    if (device_data.hw_rev == 3) {
        sleep(HZ / 10);
        const char *error = erosqnative_csr8811_boot();
        if (error) {
            hci_running = false;
            hci_power(false);
            uart_deinit(PORT_UART0);
            return error;
        }
    } else {
        hci_start_hw4(hcd_file);
    }

#ifdef BT_DEBUG_PCAP
    hci_log_fd = open("/hci_log.pcap", O_WRONLY | O_CREAT | O_TRUNC, 0666);
    write(hci_log_fd, (uint8_t[]){0xD4, 0xC3, 0xB2, 0xA1, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff, 0xc9, 0x00, 0x00, 0x00}, 24);
    mutex_init(&hci_log_mutex);
#endif

    hci_callbacks = NULL;
    semaphore_init(&hci_callbacks_sem, 1, 0);

    esp_bluedroid_hci_driver_operations_t operations = {
        .send = hci_send_uart,
        .check_send_available = hci_check_send_available_uart,
        .register_host_callback = hci_register_host_callback_uart,
    };
    esp_bluedroid_attach_hci_driver(&operations);
    hci_thread = create_thread(bluetooth_hci_task, hci_stack, sizeof(hci_stack),
                               0, "bt_hci" IF_PRIO(, PRIORITY_BLUETOOTH));
    if (!hci_thread) {
        bt_hci_disable();
        return "Bluetooth: unable to start HCI thread";
    }
    return NULL;
}

void bt_hci_disable(void)
{
    hci_running = false;
    semaphore_release(&hci_callbacks_sem);
    if (hci_thread) {
        thread_wait(hci_thread);
        hci_thread = 0;
    }
    uart_deinit(PORT_UART0);
    hci_power(false);
#ifdef BT_DEBUG_PCAP
    int old_fd = hci_log_fd;
    hci_log_fd = -1;
    if (old_fd != -1)
        close(old_fd);
#endif
}