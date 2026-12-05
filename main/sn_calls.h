#pragma once
/* Root: decides which alerts become calls and over which anchor. Works through
 * the ops below, and the caller passes the time, so the rules can be
 * unit-tested on the PC like sn_locate.
 *
 * FALL   first ALERT starts the grace timer (SN_GRACE_FALL_MS) and takes a slot.
 *        When sn_locate settles (ALERTAT), probe the settled anchor.
 * SOS    start at once on the current location (sn_loc_get), SN_GRACE_SOS_MS.
 * CANCEL close any open link with SN_VOICE_R_CANCELLED and release the slot.
 *
 * Probing: VOICE_OPEN, then probe frames both ways through the mesh, so the
 * measurement includes the Wi-Fi traffic a real call makes. After SN_PROBE_MS:
 *   up loss     gaps in probe counters arriving at the root (CIS, UART and mesh)
 *   down loss   rx_ok / rx_missing reported inside the wearable's probes
 *   no STREAMING within SN_PROBE_JOIN_MS counts as failed
 * Pass: keep this anchor until the grace ends. Fail: close with
 * SN_VOICE_R_MOVING and try the next anchor from sn_loc_seen(), strongest first,
 * skipping busy anchors and those with a poor mesh link (sn_calls_hello). Near
 * the end of the grace, settle on the best anchor measured so far.
 *
 * Weak link: when the grace timer ends and no anchor passed its probe, and the
 * best loss measured (or one still being probed) is above
 * CONFIG_SN_CALLS_NOVOICE_LOSS_PCT, no voice opens: close any link, report
 * SN_CALL_PH_NO_VOICE and end the call. The alert stands (the Pi rings the
 * family without a voice line). With nothing measured yet, a short grace (SOS)
 * goes live and keeps looking as before; a grace long enough to have probed
 * (SN_NOVOICE_UNMEASURED_MS) with no anchor streaming is NO_VOICE too.
 *
 * Live: when the grace timer ends, report SN_CALL_PH_LIVE. Frames with an audio
 * session go to the Pi and the Pi's frames go down. The anchor is now pinned:
 * location changes are ignored. If it reports RECONNECTING, tell the Pi
 * (REPAIRING) and wait; it retries by itself. After CLOSED / LINK_LOST, open the
 * next anchor. Only the Pi ends a live call.
 *
 * Limits: SN_CALLS_MAX links, one per anchor. A live call or SOS takes the slot
 * or anchor of a probing fall if it has to, since most falls that probe will
 * be cancelled. With no slot or no anchor: SN_CALL_PH_NO_CALL. The alert stands. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "safenet_proto.h"
#include "sn_locate.h"

#define SN_CALLS_MAX 2

/* ESP-IDF builds take it from Kconfig; the PC tests use the default. */
#if __has_include("sdkconfig.h")
#include "sdkconfig.h"
#endif
#ifndef CONFIG_SN_CALLS_NOVOICE_LOSS_PCT
#define CONFIG_SN_CALLS_NOVOICE_LOSS_PCT 15
#endif

/* Starting values, to be tuned on real links. On the bench, 0.7% loss was a good
 * link and 7.8% a poor one. */
#define SN_PROBE_MS           2000
#define SN_PROBE_JOIN_MS      3000
#define SN_PROBE_MAX_LOSS_PCT 3
#define SN_CALLS_MIN_MESH_RSSI (-80) /* Test 2: LC3 stalls below about this */
#define SN_CALLS_HELLO_MAX_MS 10000
/* A grace at least this long with no probe measured at all ends NO_VOICE: one
 * join timeout and one probe, plus a margin. Shorter (SOS) goes live unmeasured. */
#define SN_NOVOICE_UNMEASURED_MS (SN_PROBE_JOIN_MS + SN_PROBE_MS + 1000)

struct sn_calls_ops {
	/* Reliable mesh send to one anchor ESP. */
	void (*open)(const uint8_t anchor_mac[6], uint8_t wearable_id, const sn_voice_open_t *o);
	void (*close)(const uint8_t anchor_mac[6], uint8_t wearable_id, uint8_t stream_id,
		      uint8_t reason);
	/* Best-effort mesh send of one VOICE_DATA body's frames (probes or Pi audio). */
	void (*down)(const uint8_t anchor_mac[6], uint8_t wearable_id, const uint8_t *payload,
		     size_t n);
	/* To the Pi: one VOICE_UP payload holding one audio frame. */
	void (*up)(uint8_t wearable_id, const uint8_t *payload, size_t n);
	void (*event)(const sn_call_event_t *e);
};

void sn_calls_init(const struct sn_calls_ops *ops);

/* From root.c's handle(), in the order things arrive. kind is enum sn_event_kind;
 * repeats of one (wearable, event_seq) are ignored. */
void sn_calls_alert(uint8_t wearable_id, uint16_t event_seq, uint8_t kind, int64_t now_us);
void sn_calls_alert_at(const struct sn_loc_alert_at *at, int64_t now_us);
void sn_calls_voice_state(uint8_t anchor_id, const uint8_t anchor_mac[6],
			  const sn_voice_state_t *s, int64_t now_us);
void sn_calls_voice_up(uint8_t anchor_id, const uint8_t *payload, size_t n, int64_t now_us);
void sn_calls_hello(uint8_t anchor_id, const uint8_t anchor_mac[6], const sn_hello_t *h,
		    int64_t now_us);

/* Test only (walk tests): call a wearable that raised no alert, as an SOS with
 * its grace, and end it. The wearable must be built with CONFIG_SN_REMOTE_CALL
 * to be connectable while idle. False if w already has a call (call) or has
 * none (end). */
bool sn_calls_remote_call(uint8_t wearable_id, int64_t now_us);
bool sn_calls_remote_end(uint8_t wearable_id, int64_t now_us);

/* From the Pi link. */
void sn_calls_pi_data(const uint8_t *payload, size_t n, int64_t now_us);
void sn_calls_pi_close(uint8_t stream_id, int64_t now_us);

/* Call every ~10 ms: runs timers and paces probe frames. */
void sn_calls_tick(int64_t now_us);

/* For console lines and tests. */
struct sn_calls_status {
	uint8_t stream_id, wearable_id, anchor_id;
	bool live, repairing;
	uint8_t vstate;      /* enum sn_voice_state, as last reported */
	uint32_t probe_rx, probe_lost, up_audio, pi_rx, pi_gaps;
	uint16_t wear_rx, wear_miss;
	uint8_t n_tried;     /* anchors tried since the last fresh start */
};

size_t sn_calls_status(struct sn_calls_status *out, size_t max);
