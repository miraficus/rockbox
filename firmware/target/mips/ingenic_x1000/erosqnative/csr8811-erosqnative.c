/***************************************************************************
 *             __________               __   ___.
 *   Open      \______   \ ____   ____ |  | _\_ |__   _______  ___
 *   Source     |       _//  _ \_/ ___\|  |/ /| __ \ /  _ \  \/  /
 *   Jukebox    |    |   (  <_> )  \___|    < | \_\ (  <_> > <  <
 *   Firmware   |____|_  /\____/ \___  >__|_ \|___  /\____/__/\_ \
 *                     \/            \/     \/    \/            \/
 * $Id$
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
#include <string.h>
#include "fcntl.h"
#include "file.h"
#include "kernel.h"
#include "system.h"
#include "thread.h"
#include "uart-x1000.h"

#define CSR_PS_FILE ROCKBOX_DIR "/fw/erosqnative_hw3.psr.bin"
#define CSR_TRACE_FILE ROCKBOX_DIR "/csr8811.log"
#define CSR_TRACE_BYTES 96
#define BCSP_LINK 1
#define BCSP_HCI 5
#define BCSP_CRC 0x40
#define BCSP_RELIABLE 0x80
#define BCSP_DELIMITER 0xc0
#define BCSP_ESCAPE 0xdb
#define BCSP_ATTEMPTS 4
#define BCSP_TIMEOUT (HZ / 3)
#define CSR_MAX_WORDS 119
#define CSR_VARID_PS 0x7003
#define CSR_VARID_WARM_RESET 0x4002
#define CSR_STORE_PSRAM 0x0008

static const uint8_t link_sync[] = {0xda, 0xdc, 0xed, 0xed};
static const uint8_t link_sync_response[] = {0xac, 0xaf, 0xef, 0xee};
static const uint8_t link_config[] = {0xad, 0xef, 0xac, 0xed};
static const uint8_t link_config_response[] = {0xde, 0xad, 0xd0, 0xd0};

struct csr_trace {
    unsigned int length;
    uint8_t bytes[CSR_TRACE_BYTES];
    uint8_t line_status[CSR_TRACE_BYTES];
    const char *phase;
    const char *result;
};

struct bcsp_state {
    uint8_t tx_seq;
    uint8_t rx_seq;
    uint16_t command_seq;
    unsigned int received_bytes;
    struct csr_trace *trace;
};

struct bcsp_frame {
    uint8_t bytes[4 + 258 + 2];
    size_t length;
};

static uint16_t get_le16(const uint8_t *p)
{
    return p[0] | (p[1] << 8);
}

static void put_le16(uint8_t *p, uint16_t value)
{
    p[0] = value;
    p[1] = value >> 8;
}

static uint16_t bcsp_crc_byte(uint16_t crc, uint8_t byte)
{
    crc ^= byte;
    for (unsigned int bit = 0; bit < 8; bit++)
        crc = (crc >> 1) ^ ((crc & 1) ? 0x8408 : 0);
    return crc;
}

static uint16_t bcsp_crc_reverse(uint16_t crc)
{
    uint16_t reversed = 0;
    for (unsigned int bit = 0; bit < 16; bit++) {
        reversed = (reversed << 1) | (crc & 1);
        crc >>= 1;
    }
    return reversed;
}

static void bcsp_slip_byte(uint8_t *wire, size_t *size, uint8_t byte)
{
    if (byte == BCSP_DELIMITER || byte == BCSP_ESCAPE) {
        wire[(*size)++] = BCSP_ESCAPE;
        wire[(*size)++] = byte == BCSP_DELIMITER ? 0xdc : 0xdd;
    } else {
        wire[(*size)++] = byte;
    }
}

static bool bcsp_send(const struct bcsp_state *state, uint8_t channel,
                      const uint8_t *payload, size_t length)
{
    uint8_t wire[2 + 2 * sizeof(((struct bcsp_frame *)0)->bytes)];
    uint8_t header[4] = {
        BCSP_CRC | (state->rx_seq << 3),
        channel | ((length & 0x0f) << 4),
        length >> 4,
        0,
    };
    if (channel == BCSP_HCI)
        header[0] |= BCSP_RELIABLE | state->tx_seq;
    header[3] = 0xff - header[0] - header[1] - header[2];

    uint16_t crc = 0xffff;
    size_t size = 0;
    wire[size++] = BCSP_DELIMITER;
    for (size_t i = 0; i < sizeof(header); i++) {
        crc = bcsp_crc_byte(crc, header[i]);
        bcsp_slip_byte(wire, &size, header[i]);
    }
    for (size_t i = 0; i < length; i++) {
        crc = bcsp_crc_byte(crc, payload[i]);
        bcsp_slip_byte(wire, &size, payload[i]);
    }
    crc = bcsp_crc_reverse(crc);
    bcsp_slip_byte(wire, &size, crc >> 8);
    bcsp_slip_byte(wire, &size, crc);
    wire[size++] = BCSP_DELIMITER;
    return uart_tx_timeout(PORT_UART0, wire, size, BCSP_TIMEOUT);
}

static bool bcsp_validate(struct bcsp_frame *frame, size_t size)
{
    const uint8_t *bytes = frame->bytes;
    if (size < 4 || (uint8_t)(bytes[0] + bytes[1] + bytes[2] + bytes[3]) != 0xff)
        return false;

    frame->length = (bytes[1] >> 4) | (bytes[2] << 4);
    size_t data_end = 4 + frame->length;
    bool has_crc = bytes[0] & BCSP_CRC;
    if (size != data_end + (has_crc ? 2 : 0))
        return false;
    if (has_crc) {
        uint16_t crc = 0xffff;
        for (size_t i = 0; i < data_end; i++)
            crc = bcsp_crc_byte(crc, bytes[i]);
        if (bcsp_crc_reverse(crc) != ((bytes[data_end] << 8) | bytes[data_end + 1]))
            return false;
    }
    return true;
}

static void csr_trace_byte(struct csr_trace *trace, uint8_t byte, uint8_t status)
{
    if (trace && trace->length < CSR_TRACE_BYTES) {
        unsigned int i = trace->length++;
        trace->bytes[i] = byte;
        trace->line_status[i] = status;
    }
}

static bool bcsp_receive(struct bcsp_state *state, struct bcsp_frame *frame,
                         long deadline)
{
    size_t size = 0;
    bool escaped = false;
    bool discard = false;
    while (current_tick - deadline < 0) {
        uint8_t byte, line_status;
        if (!uart_rx_polled(PORT_UART0, &byte, &line_status)) {
            yield();
            continue;
        }
        state->received_bytes++;
        csr_trace_byte(state->trace, byte, line_status);

        if (byte == BCSP_DELIMITER) {
            if (!discard && !escaped && bcsp_validate(frame, size))
                return true;
            escaped = false;
            discard = false;
            size = 0;
        } else if (!discard) {
            if (escaped) {
                escaped = false;
                if (byte == 0xdc)
                    byte = BCSP_DELIMITER;
                else if (byte == 0xdd)
                    byte = BCSP_ESCAPE;
                else {
                    discard = true;
                    continue;
                }
            } else if (byte == BCSP_ESCAPE) {
                escaped = true;
                continue;
            }

            if (size < sizeof(frame->bytes))
                frame->bytes[size++] = byte;
            else
                discard = true;
        }
    }
    return false;
}

static const char *bcsp_link_exchange(struct bcsp_state *state)
{
    struct bcsp_frame frame;
    bool configuring = false;
    bool peer_configured = false;
    unsigned int attempts = 0;
    while (attempts++ < BCSP_ATTEMPTS) {
        const uint8_t *request = configuring ? link_config : link_sync;
        if (!bcsp_send(state, BCSP_LINK, request, 4))
            return "CSR8811: UART transmit timeout";

        long deadline = current_tick + BCSP_TIMEOUT;
        while (bcsp_receive(state, &frame, deadline)) {
            uint8_t channel = frame.bytes[1] & 0x0f;
            const uint8_t *message = frame.bytes + 4;
            if (channel == BCSP_LINK && frame.length == 4) {
                if (!memcmp(message, link_sync, 4)) {
                    if (!bcsp_send(state, BCSP_LINK, link_sync_response, 4))
                        return "CSR8811: UART transmit timeout";
                } else if (!memcmp(message, link_config, 4)) {
                    if (!bcsp_send(state, BCSP_LINK, link_config_response, 4))
                        return "CSR8811: UART transmit timeout";
                    peer_configured = true;
                } else if (configuring &&
                           !memcmp(message, link_config_response, 4)) {
                    return NULL;
                }

                /* The controller can send CONFIG without a preceding SYNC RESP. */
                if (!configuring && (peer_configured ||
                    !memcmp(message, link_sync_response, 4))) {
                    configuring = true;
                    attempts = 0;
                    break;
                }
            } else if (peer_configured && channel == BCSP_HCI &&
                       (frame.bytes[0] & (BCSP_RELIABLE | 7)) == BCSP_RELIABLE &&
                       frame.length >= 2 && frame.length == 2u + message[1]) {
                /* A reliable HCI event confirms the controller is already active. */
                state->rx_seq = 1;
                return bcsp_send(state, 0, NULL, 0) ? NULL :
                    "CSR8811: UART transmit timeout";
            }
        }
    }

    if (configuring)
        return "CSR8811: CONFIG handshake failed";
    return state->received_bytes ? "CSR8811: SYNC invalid UART reply" :
        "CSR8811: SYNC no UART reply";
}

static bool csr_write(struct bcsp_state *state, uint16_t varid,
                      const uint8_t *data, size_t length)
{
    uint8_t packet[4 + 10 + 6 + CSR_MAX_WORDS * 2] = {0};
    uint16_t words = 5 + (length < 8 ? 4 : length / 2);
    uint16_t sequence = state->command_seq++;
    packet[1] = 0xfc;
    packet[2] = words * 2 + 1;
    packet[3] = 0xc2;
    put_le16(packet + 4, 2); /* BCCMD SETREQ */
    put_le16(packet + 6, words);
    put_le16(packet + 8, sequence);
    put_le16(packet + 10, varid);
    if (length)
        memcpy(packet + 14, data, length);

    struct bcsp_frame frame;
    uint8_t next_tx = (state->tx_seq + 1) & 7;
    bool acknowledged = false;
    unsigned int attempts = varid == CSR_VARID_WARM_RESET ? 1 : BCSP_ATTEMPTS;
    for (unsigned int attempt = 0; attempt < attempts; attempt++) {
        if (!acknowledged && !bcsp_send(state, BCSP_HCI, packet, 4 + words * 2))
            return false;
        long deadline = current_tick + BCSP_TIMEOUT;
        while (bcsp_receive(state, &frame, deadline)) {
            uint8_t flags = frame.bytes[0];
            if (((flags >> 3) & 7) == next_tx)
                acknowledged = true;
            bool in_sequence = (flags & 7) == state->rx_seq;
            if (flags & BCSP_RELIABLE) {
                if (in_sequence)
                    state->rx_seq = (state->rx_seq + 1) & 7;
                if (!bcsp_send(state, 0, NULL, 0))
                    return false;
            }

            /* Warm reset may switch UART modes immediately after the ACK. */
            if (acknowledged && varid == CSR_VARID_WARM_RESET)
                return true;

            const uint8_t *event = frame.bytes + 4;
            if ((frame.bytes[1] & 0x0f) == BCSP_HCI && (flags & BCSP_RELIABLE) &&
                in_sequence && frame.length >= 13 && event[0] == 0xff &&
                event[2] == 0xc2 && get_le16(event + 7) == sequence &&
                get_le16(event + 9) == varid) {
                state->tx_seq = next_tx;
                return get_le16(event + 11) == 0;
            }
        }
    }
    return false;
}

static bool csr_load_psram(struct bcsp_state *state, int fd)
{
    /* Entries contain the little-endian key, word count, and values. */
    uint8_t entry[6 + CSR_MAX_WORDS * 2];
    int loaded = 0;
    ssize_t bytes;
    while ((bytes = read(fd, entry, 4)) == 4) {
        uint16_t count = get_le16(entry + 2);
        if (!count || count > CSR_MAX_WORDS || get_le16(entry) == 0x0001)
            return false;
        put_le16(entry + 4, CSR_STORE_PSRAM);
        size_t length = count * 2;
        if (read(fd, entry + 6, length) != (ssize_t)length ||
            !csr_write(state, CSR_VARID_PS, entry, 6 + length))
            return false;
        loaded++;
    }
    return bytes == 0 && loaded > 0;
}

static const char *csr_probe_h4(struct csr_trace *trace)
{
    const uint8_t reset[] = {0x01, 0x03, 0x0c, 0x00};
    uint8_t byte, status;
    /* Discard stale BCSP and boot bytes already in the receive FIFO. */
    long deadline = current_tick + BCSP_TIMEOUT;
    while (TIME_BEFORE(current_tick, deadline) &&
           uart_rx_polled(PORT_UART0, &byte, &status))
        ;

    if (!uart_tx_timeout(PORT_UART0, reset, sizeof(reset), HZ))
        return "CSR8811: H4 UART TX timeout";

    /* Read whole events across FIFO arrivals. Other startup events may
     * precede Command Complete. The command credit is controller-defined. */
    unsigned int pos = 0;
    uint8_t code = 0, length = 0, params[4];
    deadline = current_tick + 2 * HZ;
    while (TIME_BEFORE(current_tick, deadline)) {
        if (!uart_rx_polled(PORT_UART0, &byte, &status)) {
            yield();
            continue;
        }
        csr_trace_byte(trace, byte, status);
        if (pos == 0 && byte != 0x04)
            continue;
        if (pos == 1)
            code = byte;
        else if (pos == 2)
            length = byte;
        else if (pos >= 3 && pos < 3 + sizeof(params))
            params[pos - 3] = byte;
        pos++;
        if (pos >= 3 && pos == 3u + length) {
            if (code == 0x0e && length == sizeof(params) &&
                get_le16(params + 1) == 0x0c03)
                return params[3] ? "CSR8811: H4 reset rejected" : NULL;
            pos = 0;
        }
    }
    return trace->length ? "CSR8811: H4 reset reply missing" :
        "CSR8811: H4 no UART reply";
}

static const char *csr_establish_link(struct bcsp_state *state,
                                      struct csr_trace *trace,
                                      uart_parity_t parity)
{
    struct bcsp_state initial = { .trace = trace };
    *state = initial;
    uart_set_parity(PORT_UART0, parity);

    return bcsp_link_exchange(state);
}

static void csr_save_trace(const struct csr_trace *traces, unsigned int count,
                            const char *result)
{
    int fd = open(CSR_TRACE_FILE, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (fd < 0)
        return;

    fdprintf(fd, "F20 HW3 CSR8811, startup trace. RX byte:line status in hex.\n");
    fdprintf(fd, "Status bits: 80 FIFO error, 10 break, 08 framing, 04 parity, 02 overrun.\n");
    for (unsigned int i = 0; i < count; i++) {
        const struct csr_trace *trace = &traces[i];
        fdprintf(fd, "%s: %s (%u sampled bytes)\n", trace->phase,
                 trace->result ? trace->result : "link established", trace->length);
        for (unsigned int j = 0; j < trace->length; j++) {
            fdprintf(fd, "%02x:%02x%s", trace->bytes[j], trace->line_status[j],
                     j % 8 == 7 ? "\n" : " ");
        }
        fdprintf(fd, "\n");
    }
    fdprintf(fd, "%s\n", result ? result : "CSR8811: HCI Reset acknowledged");
    close(fd);
}

/* UART0 is already powered and configured for 115200 baud. */
const char *erosqnative_csr8811_boot(void)
{
    int fd = open(CSR_PS_FILE, O_RDONLY);
    if (fd < 0)
        return "Bluetooth: missing HW3 chip settings";

    struct csr_trace traces[3] = {
        { .phase = "BCSP 115200 8E1" },
        { .phase = "BCSP 115200 8N1 (fallback)" },
    };
    unsigned int trace_count = 1;
    struct bcsp_state state;
    uart_set_flow_control(PORT_UART0, false);
    traces[0].result = csr_establish_link(&state, &traces[0], UART_PARITY_EVEN);
    const char *error = traces[0].result;
    if (error) {
        trace_count++;
        traces[1].result = csr_establish_link(&state, &traces[1], UART_PARITY_NONE);
        if (!traces[1].result || !traces[0].length)
            error = traces[1].result;
    }

    state.trace = NULL;
    if (!error && !csr_load_psram(&state, fd))
        error = "Bluetooth: CSR8811 setup failed";
    close(fd);

    if (!error) {
        /* Some controllers reset before transmitting the final BCSP ACK. */
        bool reset_ack = csr_write(&state, CSR_VARID_WARM_RESET, NULL, 0);
        uart_set_parity(PORT_UART0, UART_PARITY_NONE);
        uart_set_baud(PORT_UART0, 3000000);
        uart_set_flow_control(PORT_UART0, true);
        sleep(HZ);
        struct csr_trace *h4 = &traces[trace_count++];
        h4->phase = reset_ack ? "H4 3000000 8N1 RTS/CTS (warm reset ACK)" :
            "H4 3000000 8N1 RTS/CTS (no warm reset ACK)";
        error = csr_probe_h4(h4);
        h4->result = error ? error : "HCI Reset acknowledged";
    }

    csr_save_trace(traces, trace_count, error);
    return error;
}
