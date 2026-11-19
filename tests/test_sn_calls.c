/* PC test for the root's call manager with simulated anchors. No hardware.
 *   tests/run.sh */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "safenet_proto.h"
#include "sn_calls.h"
#include "sn_locate.h"

static int64_t now;
static const uint8_t MAC[4][6] = {{0}, {0, 0, 0, 0, 0, 1}, {0, 0, 0, 0, 0, 2}, {0, 0, 0, 0, 0, 3}};

static struct {
	int opens, closes, downs, ups, events;
	uint8_t open_anchor, close_anchor, close_reason, stream;
	sn_call_event_t last_event;
	uint8_t phases[64];
	int n_phases;
	uint8_t down_first_session; /* of the last downlink packet's first frame */
} rec;

static uint8_t anchor_of(const uint8_t mac[6])
{
	return mac[5];
}

static void op_open(const uint8_t mac[6], uint8_t w, const sn_voice_open_t *o)
{
	rec.opens++;
	rec.open_anchor = anchor_of(mac);
	rec.stream = o->stream_id;
	assert(o->octets == SN_VOICE_FRAME_OCTETS && o->dirs == 3);
}

static void op_close(const uint8_t mac[6], uint8_t w, uint8_t stream, uint8_t reason)
{
	rec.closes++;
	rec.close_anchor = anchor_of(mac);
	rec.close_reason = reason;
}

static void op_down(const uint8_t mac[6], uint8_t w, const uint8_t *p, size_t n)
{
	sn_voice_data_t d;

	memcpy(&d, p, sizeof(d));
	assert(n == sizeof(d) + d.n_frames * d.frame_len);
	rec.downs++;
	rec.down_first_session = p[sizeof(d)];
}

static void op_up(uint8_t w, const uint8_t *p, size_t n)
{
	rec.ups++;
}

static void op_event(const sn_call_event_t *e)
{
	rec.events++;
	rec.last_event = *e;
	if (rec.n_phases < 64) {
		rec.phases[rec.n_phases++] = e->phase;
	}
}

static const struct sn_calls_ops ops = {
	.open = op_open, .close = op_close, .down = op_down, .up = op_up, .event = op_event,
};

static void hello(uint8_t a)
{
	sn_hello_t h = {.layer = 2, .parent_rssi = -50};

	sn_calls_hello(a, MAC[a], &h, now);
}

static void sight(uint8_t w, uint8_t a, int8_t rssi)
{
	sn_sighting_t s = {.wearable_id = w, .rssi_avg = rssi, .rssi_max = rssi, .n_heard = 5};

	sn_loc_sighting(a, MAC[a], &s, now);
}

static void state(uint8_t a, uint8_t stream, uint8_t st, uint8_t reason)
{
	sn_voice_state_t s = {.stream_id = stream, .state = st, .reason = reason};

	sn_calls_voice_state(a, MAC[a], &s, now);
}

/* One uplink frame from anchor a: a probe (session 0) or audio. */
static void up(uint8_t a, uint8_t stream, uint32_t session, uint16_t counter)
{
	uint8_t p[sizeof(sn_voice_data_t) + SN_VOICE_FRAME_OCTETS] = {0};
	sn_voice_data_t d = {.stream_id = stream, .n_frames = 1, .frame_len = SN_VOICE_FRAME_OCTETS};
	sn_voice_probe_t probe = {.session = session, .counter = counter};

	memcpy(p, &d, sizeof(d));
	memcpy(p + sizeof(d), &probe, sizeof(probe));
	sn_calls_voice_up(a, p, sizeof(p), now);
}

/* Run the clock for ms, with anchor a streaming probes (every loss_every-th lost, 0 = none). */
static void run(int ms, uint8_t a, uint8_t stream, int loss_every, uint32_t session)
{
	static uint16_t counter;

	for (int t = 0; t < ms; t += 10) {
		now += 10000;
		if (a) {
			counter++;
			if (!loss_every || counter % loss_every) {
				up(a, stream, session, counter);
			}
			if (t % 1000 == 0) {
				state(a, stream, SN_VOICE_STREAMING, 0);
				hello(2);
				hello(3);
			}
		}
		sn_calls_tick(now);
	}
}

static void reset(void)
{
	memset(&rec, 0, sizeof(rec));
	sn_calls_init(&ops);
	now += 100000000; /* everything from before has expired */
	sn_loc_tick(now);
	hello(2);
	hello(3);
}

static bool had_phase(uint8_t ph)
{
	for (int i = 0; i < rec.n_phases; i++) {
		if (rec.phases[i] == ph) {
			return true;
		}
	}
	return false;
}

int main(void)
{
	setvbuf(stdout, NULL, _IONBF, 0);
	sn_loc_init(NULL, NULL);

	/* 1. SOS: strongest anchor first; a bad probe moves to the other; live at
	 * the grace end; a lost live link fails over and comes back live. */
	reset();
	for (int i = 0; i < 3; i++) {
		sight(90, 2, -60);
		sight(90, 3, -50);
		now += 1000000;
	}
	sn_calls_alert(90, 1, SN_EVT_SOS, now);
	assert(rec.last_event.phase == SN_CALL_PH_GRACE);
	assert(rec.opens == 1 && rec.open_anchor == 3);
	uint8_t st = rec.stream;

	state(3, st, SN_VOICE_STREAMING, 0);
	run(2100, 3, st, 10, 0); /* 10% loss: fails */
	assert(rec.closes == 1 && rec.close_anchor == 3 && rec.close_reason == SN_VOICE_R_MOVING);
	assert(rec.opens == 2 && rec.open_anchor == 2);
	state(2, st, SN_VOICE_STREAMING, 0);
	run(1500, 2, st, 0, 0);
	assert(had_phase(SN_CALL_PH_LIVE) && rec.last_event.anchor_id == 2);
	assert(rec.downs > 0 && rec.down_first_session == 0); /* probes until the Pi talks */

	struct sn_calls_status cs[2];

	assert(sn_calls_status(cs, 2) == 1 && cs[0].live && cs[0].anchor_id == 2);

	/* The Pi's audio replaces the probes once 4 frames wait. */
	uint8_t pi[sizeof(sn_voice_data_t) + 2 * SN_VOICE_FRAME_OCTETS];
	sn_voice_data_t pd = {.stream_id = st, .n_frames = 2, .frame_len = SN_VOICE_FRAME_OCTETS};

	memset(pi, 0xAA, sizeof(pi));
	memcpy(pi, &pd, sizeof(pd));
	for (int i = 0; i < 4; i++) {
		sn_calls_pi_data(pi, sizeof(pi), now);
	}
	run(30, 2, st, 0, 0);
	assert(rec.down_first_session == 0xAA);
	/* Audio from the wearable goes to the Pi. */
	int ups = rec.ups;

	run(100, 2, st, 0, 0x12345678);
	assert(rec.ups > ups);

	/* Live link lost for good on anchor 2: REPAIRING, then anchor 3. */
	state(2, st, SN_VOICE_CLOSED, SN_VOICE_R_LINK_LOST);
	assert(rec.last_event.phase == SN_CALL_PH_REPAIRING);
	assert(rec.open_anchor == 3);
	state(3, st, SN_VOICE_STREAMING, 0);
	assert(rec.last_event.phase == SN_CALL_PH_LIVE && rec.last_event.anchor_id == 3);

	/* The Pi hangs up. */
	sn_calls_pi_close(st, now);
	assert(rec.last_event.phase == SN_CALL_PH_ENDED);
	assert(sn_calls_status(cs, 2) == 0);
	puts("ok: SOS, probe failover, live, Pi audio, live failover, hang-up");

	/* 2. Cancel during the grace closes the link; the same alert again is ignored. */
	reset();
	sight(90, 3, -50);
	now += 1000000;
	sight(90, 3, -50);
	sn_calls_alert(90, 2, SN_EVT_SOS, now);
	assert(rec.opens == 1);
	sn_calls_alert(90, 3, SN_EVT_CANCEL, now);
	assert(rec.closes == 1 && rec.close_reason == SN_VOICE_R_CANCELLED);
	assert(rec.last_event.phase == SN_CALL_PH_CANCELLED);
	sn_calls_alert(90, 3, SN_EVT_CANCEL, now); /* relayed twice */
	assert(rec.events == 2);
	puts("ok: cancel during grace");

	/* 3. Two calls take different anchors; a third gets NO_CALL. */
	reset();
	for (int i = 0; i < 2; i++) {
		sight(90, 3, -50);
		sight(90, 2, -60);
		sight(91, 3, -55);
		sight(91, 2, -58);
		now += 1000000;
	}
	sn_calls_alert(90, 4, SN_EVT_SOS, now);
	assert(rec.open_anchor == 3);
	sn_calls_alert(91, 1, SN_EVT_SOS, now);
	assert(rec.open_anchor == 2); /* 3 is busy */
	sn_calls_alert(92, 1, SN_EVT_SOS, now);
	assert(rec.last_event.phase == SN_CALL_PH_NO_CALL && rec.last_event.wearable_id == 92);
	puts("ok: two calls, one per anchor, third refused");

	/* 4. A fall waits for the settled location. */
	reset();
	sight(93, 2, -50);
	now += 1000000;
	sight(93, 2, -50);
	sn_calls_alert(93, 1, SN_EVT_FALL, now);
	assert(rec.opens == 0);
	struct sn_loc_alert_at at = {.wearable_id = 93, .event_seq = 1, .anchor_id = 2};

	sn_calls_alert_at(&at, now);
	assert(rec.opens == 1 && rec.open_anchor == 2);
	puts("ok: fall waits for sn_locate");

	/* 4b. IDs outside the legal ranges (anchors 1-63, wearables 64-254) never
	 * index a table (review F-24). Build with -fsanitize=address to see the
	 * out-of-bounds reads that wears[255] and anchors[200] used to cause. */
	reset();
	{
		struct sn_loc l;
		struct sn_loc_seen ss[SN_LOC_MAX_ANCHORS];

		assert(!sn_loc_get(255, &l) && !sn_loc_get(10, &l));
		assert(sn_loc_seen(255, now, ss, SN_LOC_MAX_ANCHORS) == 0);
		assert(!sn_calls_remote_call(255, now) && !sn_calls_remote_call(10, now));
		assert(rec.opens == 0);
	}
	sight(96, 2, -50);
	now += 1000000;
	sight(96, 2, -50);
	sn_calls_alert(96, 1, SN_EVT_FALL, now);
	struct sn_loc_alert_at badat = {.wearable_id = 96, .event_seq = 1, .anchor_id = 200};

	sn_calls_alert_at(&badat, now);
	assert(rec.opens == 0 || rec.open_anchor != 200);
	puts("ok: out-of-range ids are refused");

	/* 5. During a fall's grace, an anchor that never connects is left after
	 * SN_PROBE_JOIN_MS. */
	reset();
	for (int i = 0; i < 2; i++) {
		sight(94, 3, -50);
		sight(94, 2, -60);
		now += 1000000;
	}
	sn_calls_alert(94, 1, SN_EVT_FALL, now);
	struct sn_loc_alert_at at5 = {.wearable_id = 94, .event_seq = 1, .anchor_id = 3};

	sn_calls_alert_at(&at5, now);
	assert(rec.open_anchor == 3);
	run(SN_PROBE_JOIN_MS + 100, 0, 0, 0, 0);
	assert(rec.close_anchor == 3 && rec.open_anchor == 2);
	puts("ok: join timeout moves on");

	/* 6. Once live (SOS), the anchor's own CONN_FAILED report moves the call. */
	reset();
	for (int i = 0; i < 2; i++) {
		sight(95, 3, -50);
		sight(95, 2, -60);
		now += 1000000;
	}
	sn_calls_alert(95, 1, SN_EVT_SOS, now);
	uint8_t st6 = rec.stream;

	run(SN_GRACE_SOS_MS + 100, 0, 0, 0, 0);
	assert(had_phase(SN_CALL_PH_LIVE));
	state(3, st6, SN_VOICE_CLOSED, SN_VOICE_R_CONN_FAILED);
	assert(rec.open_anchor == 2);
	puts("ok: live call follows the anchor's CONN_FAILED");

	/* 7. A new alert (the wearable rebooted) while the old call still runs:
	 * the old call ends and a new one starts. */
	int ends = 0, graces = 0;
	uint8_t old_stream = st6;

	rec.n_phases = 0;
	sn_calls_alert(95, 2, SN_EVT_FALL, now);
	for (int i = 0; i < rec.n_phases; i++) {
		ends += rec.phases[i] == SN_CALL_PH_ENDED;
		graces += rec.phases[i] == SN_CALL_PH_GRACE;
	}
	assert(ends == 1 && graces == 1);
	assert(sn_calls_status(cs, 2) == 1 && cs[0].stream_id != old_stream && !cs[0].live);
	puts("ok: new alert during an old call starts a new call");

	/* 8. Remote call (walk-test builds): the root calls a wearable with no
	 * alert, through the anchor that hears it best; it goes live after the
	 * SOS grace and ends from the root. The wearable's next real alert still
	 * starts a call, and a repeat of its old one does not. */
	reset();
	for (int i = 0; i < 3; i++) {
		sight(91, 2, -70);
		sight(91, 3, -55);
		now += 1000000;
	}
	sn_calls_alert(91, 4, SN_EVT_SOS, now); /* an earlier real alert, seq 4 */
	assert(sn_calls_remote_end(91, now));
	assert(!sn_calls_remote_end(91, now));
	memset(&rec, 0, sizeof(rec));
	assert(sn_calls_remote_call(91, now));
	assert(!sn_calls_remote_call(91, now)); /* already calling */
	assert(rec.last_event.phase == SN_CALL_PH_GRACE && rec.last_event.kind == SN_EVT_SOS);
	assert(rec.opens == 1 && rec.open_anchor == 3);
	uint8_t st8 = rec.stream;

	state(3, st8, SN_VOICE_STREAMING, 0);
	run(SN_GRACE_SOS_MS + 100, 3, st8, 0, 0);
	assert(had_phase(SN_CALL_PH_LIVE));
	assert(sn_calls_remote_end(91, now));
	assert(rec.last_event.phase == SN_CALL_PH_ENDED && rec.close_anchor == 3);
	assert(sn_calls_status(cs, 2) == 0);
	rec.n_phases = 0;
	sn_calls_alert(91, 4, SN_EVT_SOS, now);
	assert(rec.n_phases == 0); /* the old alert, relayed late: ignored */
	sn_calls_alert(91, 5, SN_EVT_SOS, now);
	assert(had_phase(SN_CALL_PH_GRACE));
	puts("ok: remote call starts, goes live, ends, and leaves alerts working");

	/* 9. A live link that drops and comes back keeps the call: the give-up
	 * clock restarts with each outage instead of running from the first one
	 * (walk 2026-11-07: a call ended 60 s after a 11 s drop, while streaming). */
	reset();
	for (int i = 0; i < 3; i++) {
		sight(92, 3, -50);
		now += 1000000;
	}
	assert(sn_calls_remote_call(92, now));
	uint8_t st9 = rec.stream;

	state(3, st9, SN_VOICE_STREAMING, 0);
	run(SN_GRACE_SOS_MS + 100, 3, st9, 0, 0);
	assert(had_phase(SN_CALL_PH_LIVE));
	state(3, st9, SN_VOICE_CLOSED, SN_VOICE_R_LINK_LOST);
	assert(rec.last_event.phase == SN_CALL_PH_REPAIRING);
	run(2000, 0, st9, 0, 0);
	uint8_t a9 = rec.open_anchor;

	state(a9, st9, SN_VOICE_STREAMING, 0);
	assert(rec.last_event.phase == SN_CALL_PH_LIVE);
	run(70000, a9, st9, 0, 0);
	assert(sn_calls_status(cs, 2) == 1 && cs[0].live);
	assert(rec.last_event.phase == SN_CALL_PH_LIVE);
	/* A lasting outage still ends it, 60 s after it began. */
	state(a9, st9, SN_VOICE_CLOSED, SN_VOICE_R_LINK_LOST);
	run(59000, 0, st9, 0, 0);
	assert(sn_calls_status(cs, 2) == 1);
	run(2000, 0, st9, 0, 0);
	assert(rec.last_event.phase == SN_CALL_PH_ENDED);
	assert(rec.last_event.reason == SN_VOICE_R_LINK_LOST);
	assert(sn_calls_status(cs, 2) == 0);
	puts("ok: a live call that recovers from a drop keeps going");

	/* 10. The wearable stops beaconing in a call: its streaming link keeps it
	 * located at the call's anchor instead of LOST (dashboard, 2026-11-07). */
	reset();
	for (int i = 0; i < 3; i++) {
		sight(93, 3, -47);
		now += 1000000;
	}
	sn_loc_tick(now);
	struct sn_loc loc10;

	assert(sn_loc_get(93, &loc10) && loc10.anchor_id == 3);
	assert(sn_calls_remote_call(93, now));
	uint8_t st10 = rec.stream;

	state(3, st10, SN_VOICE_STREAMING, 0);
	run(SN_GRACE_SOS_MS + 10000, 3, st10, 0, 0); /* no sightings for 13 s */
	sn_loc_tick(now);
	assert(sn_loc_get(93, &loc10) && loc10.anchor_id == 3 && loc10.rssi_avg == -47);
	/* The link gone and no beacons yet: LOST after the usual expiry. */
	assert(sn_calls_remote_end(93, now));
	now += (SN_LOC_EXPIRE_MS + 100) * 1000LL;
	sn_loc_tick(now);
	assert(sn_loc_get(93, &loc10) && loc10.anchor_id == 0);
	puts("ok: a wearable in a call stays located at the call's anchor");
	return 0;
}
