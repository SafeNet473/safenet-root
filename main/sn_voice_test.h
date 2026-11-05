#pragma once
/* Root, test builds only (CONFIG_SN_VOICE_TEST): measures the voice path. Opens
 * a stream to the first SN_VOICE_TEST_STREAMS anchors heard and sends probe
 * frames at the call rate, stamped with the send time. Anchors echo them
 * (SN_VOICE_LOOPBACK on the nRF), and every 5 s the root prints, per anchor:
 *   SN t=<s> VTEST a=<anchor> state=<s> sent=<frames> rx=<frames> lost=<frames>
 *              send_err=<n> rtt avg=<ms> p99=<ms> max=<ms>
 * Totals are since the stream opened; rtt covers the last 5 s. Without the
 * option, these do nothing and voice from anchors is dropped. */
#include <stddef.h>
#include <stdint.h>

void sn_voice_test_start(void);
void sn_voice_test_hello(uint8_t anchor_id, const uint8_t mac[6]);
void sn_voice_test_rx(uint8_t anchor_id, uint8_t type, const uint8_t *payload, size_t n);
