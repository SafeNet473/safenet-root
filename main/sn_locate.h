#pragma once
/* Root: where is each wearable, from the anchors' RSSI sightings.
 *
 * Every anchor that hears a wearable sends one SN_T_SIGHTING per
 * SN_SIGHT_WINDOW_MS (rssi_avg, rssi_max, n_heard, event_seq). This module
 * keeps the latest sighting per (wearable, anchor) and decides which anchor
 * the wearable is at. The rule (plan 2026-10-10, W1 walk test):
 *
 *   usable     a sighting younger than SN_LOC_EXPIRE_MS with
 *              n_heard >= SN_LOC_MIN_HEARD (one lucky packet is not a location)
 *   FOUND      no current anchor and a usable sighting: take the strongest
 *              rssi_avg at once
 *   MOVED      another anchor's rssi_avg beats the current one by at least
 *              SN_LOC_HYST_DB in every window for SN_LOC_HOLD_MS; or the
 *              current anchor's sighting expired and another one is usable
 *              (at once, no hold)
 *   LOST       no usable sighting from any anchor
 *
 * So a MOVE means "the person is now clearly nearer another anchor", not "two
 * anchors raced" as with the W1 connection-based ATTACH/MOVE lines.
 *
 * Where an alert happened is decided separately: the location above lags a
 * walking person by the hold, and the first ALERT to arrive is mesh timing.
 * The first ALERT of an event_seq opens a window of SN_LOC_ALERT_WINDOW_MS; when
 * it ends, the anchor with the strongest mean rssi_avg (from at least
 * SN_LOC_ALERT_MIN_WINDOWS usable sightings) is the answer. If no anchor has
 * that many, the strongest ALERT packet is used instead (n_windows = 0).
 *
 * The location does not move a call: sn_calls.h pins each call to its anchor
 * until that link fails, and uses sn_loc_seen() to choose the next anchor. The
 * wearable stops beaconing during a call, so sn_calls reports the live link
 * instead (sn_loc_link): the call's anchor stays the location, at the RSSI last
 * heard there, and the other anchors' sightings expire.
 *
 * Plain C, no ESP-IDF calls: the caller passes the time, so the rule can be
 * unit-tested on the PC with made-up sightings. Internally locked; safe from
 * the mesh rx task and a timer at the same time. Replaces the ATTACH/DETACH
 * wearable table in root.c once implemented. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "safenet_proto.h"

#define SN_LOC_EXPIRE_MS   3000 /* 3 missed windows */
#define SN_LOC_MIN_HEARD   2    /* advertisements per window (5 sent at 200 ms) */
#define SN_LOC_HYST_DB     5
#define SN_LOC_HOLD_MS     2000
#define SN_LOC_MAX_ANCHORS 8    /* anchors remembered per wearable; the weakest is replaced */
#define SN_LOC_ALERT_WINDOW_MS   5000 /* replay of 2026-10-31: 10 s catches them walking away */
#define SN_LOC_ALERT_MIN_WINDOWS 2

/* A wearable's current location. anchor_id 0 = not located (LOST or never seen). */
struct sn_loc {
	uint8_t  wearable_id;
	uint8_t  anchor_id;
	uint8_t  anchor_mac[6]; /* STA MAC of that anchor's ESP: downlink target */
	int8_t   rssi_avg;      /* latest from the current anchor */
	uint16_t event_seq;     /* newest seen from any anchor */
	int64_t  since_us;      /* when anchor_id last changed */
	int64_t  last_us;       /* newest usable sighting from any anchor */
};

/* One anchor's latest view of a wearable, for the dashboard. */
struct sn_loc_seen {
	uint8_t  anchor_id;
	int8_t   rssi_avg;
	int8_t   rssi_max;
	uint8_t  n_heard;
	int64_t  t_us;
	bool     usable;
};

enum sn_loc_change {
	SN_LOC_FOUND = 1,
	SN_LOC_MOVED = 2,
	SN_LOC_LOST  = 3,
};

/* Called with the lock released, from whichever of sn_loc_sighting() or
 * sn_loc_tick() made the decision. prev_anchor is 0 for FOUND. */
typedef void (*sn_loc_cb_t)(enum sn_loc_change what, const struct sn_loc *loc,
			    uint8_t prev_anchor);

/* The anchor an alert settled on. */
struct sn_loc_alert_at {
	uint8_t  wearable_id;
	uint16_t event_seq;
	uint8_t  anchor_id;
	uint8_t  anchor_mac[6];
	int8_t   rssi;      /* mean rssi_avg, or the ALERT packet's if n_windows is 0 */
	uint8_t  n_windows; /* sightings behind the mean */
};

/* Called with the lock released, once per event_seq. */
typedef void (*sn_loc_alert_cb_t)(const struct sn_loc_alert_at *at);

void sn_loc_init(sn_loc_cb_t cb, sn_loc_alert_cb_t alert_cb);

/* One SN_T_SIGHTING after the root's (src_id, seq) de-duplication. anchor_id
 * is the header's src_id; anchor_mac the relaying ESP (sn_mesh rx callback).
 * Fields of s are little-endian as received. May decide FOUND or MOVED. */
void sn_loc_sighting(uint8_t anchor_id, const uint8_t anchor_mac[6],
		     const sn_sighting_t *s, int64_t now_us);

/* One SN_T_ALERT, from each anchor that relays it. Opens the window on the first
 * copy of a new event_seq; a newer event_seq settles the open one at once. */
void sn_loc_alert(uint8_t anchor_id, const uint8_t anchor_mac[6], uint8_t wearable_id,
		  uint16_t event_seq, int8_t rssi, int64_t now_us);

/* Call every ~500 ms: expires sightings and completes holds even when no new
 * sighting arrives (LOST is only ever decided here). Also settles alerts. */
void sn_loc_tick(int64_t now_us);

/* The anchor holds a streaming voice link to the wearable (each VOICE_STATE
 * report while STREAMING): counts as a usable sighting there, at the RSSI last
 * heard from that anchor (or the wearable's current one). No alert tallying. */
void sn_loc_link(uint8_t wearable_id, uint8_t anchor_id, const uint8_t anchor_mac[6],
		 int64_t now_us);

/* Returns false if the wearable has never been seen. */
bool sn_loc_get(uint8_t wearable_id, struct sn_loc *out);

/* Every anchor's latest sighting of the wearable, strongest rssi_avg first.
 * Returns how many were written (<= max). */
size_t sn_loc_seen(uint8_t wearable_id, int64_t now_us, struct sn_loc_seen *out, size_t max);

/* Console lines for the PC viewer, printed by root.c (replacing ATTACH,
 * DETACH, MOVE, STALE and TABLE):
 *   SN t=<s> SIGHT w=<id> a=<anchor> avg=<dBm> max=<dBm> n=<heard> seq=<event_seq>
 *   SN t=<s> LOC   FOUND|MOVED|LOST w=<id> a=<anchor> from=<prev> rssi=<dBm> mac=<anchor ESP>
 *   SN t=<s> WHERE w=<id> a=<anchor> rssi=<dBm> age=<s> seen=<a>:<avg>[x],<a>:<avg>[x],...
 *                (x marks a sighting too old to use)
 */
