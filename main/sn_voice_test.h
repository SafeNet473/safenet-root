#pragma once
/* Root, test builds only (CONFIG_SN_VOICE_TEST): measures the voice path to the
 * first SN_VOICE_TEST_STREAMS anchors heard, sending probe frames at the call
 * rate, stamped with the send time.
 *
 * An anchor's stream opens when it relays a FALL or SOS alert, and closes on a
 * CANCEL. While armed (ARM_MS after the alert, or streaming) it is reopened
 * whenever it goes quiet. Anchors either echo the probes (SN_VOICE_LOOPBACK on
 * the nRF, which never alerts: arm it with SN_VOICE_TEST_OPEN_ON_HELLO) or
 * carry them to a real wearable. Every 5 s, per anchor:
 *   SN t=<s> VTEST a=<anchor> state=<s> sent=<frames> rx=<frames> lost=<frames>
 *              audio=<frames> send_err=<n> wear_rx=<n> wear_miss=<n>
 *              rtt avg=<ms> p99=<ms> max=<ms>
 * rx counts probes, audio the encrypted frames (wearable live), lost the
 * counter gaps in both. wear_rx/wear_miss are what the wearable last said it
 * received. rtt is only for echoed probes. */
#include <stddef.h>
#include <stdint.h>

void sn_voice_test_start(void);
void sn_voice_test_hello(uint8_t anchor_id, const uint8_t mac[6]);
void sn_voice_test_alert(uint8_t anchor_id, uint8_t wearable_id, uint8_t kind);
void sn_voice_test_rx(uint8_t anchor_id, uint8_t type, const uint8_t *payload, size_t n);
