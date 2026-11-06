#pragma once
/* Root ESP <-> Raspberry Pi or thin client over UART1 (CONFIG_SN_PI_UART_BAUD), sn_link.h
 * framing, bodies with sn_hdr_t. UART0 stays the text console for the dashboard.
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

/* Queues one message; never blocks. Returns 0, or -1 if the queue is full (counted). */
int sn_pi_link_send(uint8_t type, uint8_t wearable_id, const void *payload, uint8_t len);

/* Frames received (header checked), rejected (COBS, CRC or header), and sends
 * dropped because the TX buffer was full. */
void sn_pi_link_stats(uint32_t *rx, uint32_t *bad, uint32_t *tx_drop);
