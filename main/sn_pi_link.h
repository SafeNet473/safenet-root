#pragma once
/* Root ESP <-> Raspberry Pi or thin client, sn_link.h framing, bodies with sn_hdr_t.
 *
 * CONFIG_SN_PI_LINK_CONSOLE (default): on UART0, the USB console, at
 * CONFIG_SN_PI_CONSOLE_BAUD. Frames and text share the wire both ways:
 *   root -> Pi: log text, and frames sent as 0x00 <cobs> 0x00. All output
 *     (printf, ESP_LOG, frames) goes through the UART driver, and each frame
 *     is one uart_write_bytes() call, so text never lands inside a frame. A
 *     frame may land between two halves of a log line; the Pi glues them.
 *   Pi -> root: text command lines ("call 64\n") and frames, same framing.
 *     Text lines go to the callback set with sn_pi_link_set_line_cb().
 * Otherwise: frames on UART1 (CONFIG_SN_PI_UART_BAUD), UART0 is only text.
 *
 * Root -> Pi: SN_T_CALL_EVENT, SN_T_VOICE_UP (audio frames only).
 * Pi -> root: SN_T_VOICE_DATA, SN_T_VOICE_CLOSE (hang up), both with
 * dest_id = wearable. A stream_id says which call.
 *
 * The Pi holds the keys and runs AES-128-CCM, LC3, packet-loss concealment,
 * echo cancellation and VoIP. It paces downlink at one frame per frame_us. */
#include <stddef.h>
#include <stdint.h>

#include "sdkconfig.h"
#include "safenet_proto.h"

#define SN_PI_LINK_BAUD CONFIG_SN_PI_UART_BAUD

/* Runs in the link's rx task; don't block. Header already checked. */
typedef void (*sn_pi_rx_cb_t)(const sn_hdr_t *h, const uint8_t *payload, size_t n);

void sn_pi_link_start(sn_pi_rx_cb_t cb);

/* Console mode: called with each text line (no CR/LF, NUL-terminated) from
 * the link's rx task. Set it before sn_pi_link_start(). No-op on UART1. */
typedef void (*sn_pi_line_cb_t)(const char *line);
void sn_pi_link_set_line_cb(sn_pi_line_cb_t cb);

/* Queues one message; never blocks. Returns 0, or -1 if the queue is full (counted). */
int sn_pi_link_send(uint8_t type, uint8_t wearable_id, const void *payload, uint8_t len);

/* Frames received (header checked), rejected (COBS, CRC or header), and sends
 * dropped because the TX buffer was full. */
void sn_pi_link_stats(uint32_t *rx, uint32_t *bad, uint32_t *tx_drop);
