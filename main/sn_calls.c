/* Root call manager: see sn_calls.h. Plain C (pthread mutex, caller's clock),
 * so tools/test_sn_calls.c runs it on the PC with simulated anchors. Every op
 * is called with the lock held: ops must not block. */
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "sn_calls.h"

#define FRAME_US        10000
#define DOWN_BATCH      2
#define DOWN_PERIOD_US  (DOWN_BATCH * FRAME_US)
#define PREBUFFER       3     /* anchor jitter buffer: frames come in pairs */
#define PI_QUEUE        12
#define PI_PREBUFFER    4     /* the Pi's pacing jitters */
#define PI_FRESH_US     200000
#define RETRY_US        1000000LL /* no anchor to try: look again this much later */
#define LIVE_GIVEUP_US  60000000LL /* a live call with no link for this long ends */
/* An anchor that stops reporting (every SN_VOICE_STATE_MS) is gone. Bench,
 * 2026-11-05: at 5 s a halted anchor cost a 4.5 s audio gap before failover. */
#define STATE_STALE_US  2500000LL
#define MAX_TRIED       8
#define N_ANCHORS       (SN_ID_ANCHOR_MAX + 1)

struct anchor_info {
	bool known;
	uint8_t mac[6];
	int8_t parent_rssi;
	int64_t hello_us;
};

struct call {
	bool used;
	uint8_t wearable, kind, stream_id;
	uint16_t event_seq;
	bool live, repairing;
	int64_t start_us, grace_end_us, giveup_us, retry_us;
	bool waiting_location; /* FALL: until sn_locate settles */

	/* The link being tried or used. anchor 0 = none. */
	uint8_t anchor;
	uint8_t vstate;
	int64_t open_us, streaming_us, last_state_us;
	bool probe_done, probe_ok;
	uint32_t p_rx, p_lost;
	bool rx_started;
	uint32_t rx_session;
	uint16_t rx_next;
	uint16_t wear_rx, wear_miss;

	uint8_t tried[MAX_TRIED];
	uint8_t n_tried;
	uint8_t best_anchor;     /* best probe so far in this grace period */
	uint32_t best_loss_pm;

	/* Downlink. */
	uint16_t tx_counter;
	int64_t next_down_us;
	uint8_t pi_n;
	bool pi_playing;
	int64_t pi_last_us;
	uint8_t pi_frames[PI_QUEUE][SN_VOICE_FRAME_OCTETS];
	uint32_t up_audio, pi_rx, pi_gaps;
};

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static const struct sn_calls_ops *ops;
static struct anchor_info anchors[N_ANCHORS];
static struct call calls[SN_CALLS_MAX];
static uint8_t next_stream = 1;
static struct {
	bool known;
	uint16_t seq;
} last_alert[256];

/* ---- helpers ------------------------------------------------------------ */

static void event(const struct call *c, uint8_t phase, uint8_t reason)
{
	const sn_call_event_t e = {
		.stream_id = c->stream_id, .wearable_id = c->wearable, .anchor_id = c->anchor,
		.kind = c->kind, .phase = phase, .reason = reason,
	};

	if (ops->event) {
		ops->event(&e);
	}
}

static bool anchor_busy(uint8_t a, const struct call *except)
{
	for (int i = 0; i < SN_CALLS_MAX; i++) {
		if (calls[i].used && &calls[i] != except && calls[i].anchor == a) {
			return true;
		}
	}
	return false;
}

static bool anchor_healthy(uint8_t a, int64_t now)
{
	const struct anchor_info *ai = &anchors[a];

	return ai->known && now - ai->hello_us <= SN_CALLS_HELLO_MAX_MS * 1000LL &&
	       (ai->parent_rssi == 0 || ai->parent_rssi >= SN_CALLS_MIN_MESH_RSSI);
}

static bool tried(const struct call *c, uint8_t a)
{
	for (int i = 0; i < c->n_tried; i++) {
		if (c->tried[i] == a) {
			return true;
		}
	}
	return false;
}

/* Strongest usable anchor not tried yet, not busy, with a healthy mesh link. */
static uint8_t choose(const struct call *c, int64_t now)
{
	struct sn_loc_seen seen[SN_LOC_MAX_ANCHORS];
	size_t n = sn_loc_seen(c->wearable, now, seen, SN_LOC_MAX_ANCHORS);

	for (size_t pass = 0; pass < 2; pass++) {
		for (size_t i = 0; i < n; i++) {
			uint8_t a = seen[i].anchor_id;

			/* Usable sightings first; then any recent one: during a call the
			 * wearable stops beaconing and sightings go stale. */
			if ((pass == 0 && !seen[i].usable) || a < SN_ID_ANCHOR_MIN ||
			    a > SN_ID_ANCHOR_MAX || tried(c, a) || anchor_busy(a, c) ||
			    !anchor_healthy(a, now)) {
				continue;
			}
			return a;
		}
	}
	return 0;
}

static void open_link(struct call *c, uint8_t a, int64_t now)
{
	const sn_voice_open_t o = {
		.stream_id = c->stream_id,
		.codec = SN_VOICE_CODEC_LC3,
		.sample_rate_hz = 16000,
		.frame_us = FRAME_US,
		.octets = SN_VOICE_FRAME_OCTETS,
		.prebuffer = PREBUFFER,
		.dirs = SN_VOICE_DIR_DOWN | SN_VOICE_DIR_UP,
		.up_batch = DOWN_BATCH,
	};

	c->anchor = a;
	c->vstate = SN_VOICE_CONNECTING;
	c->open_us = c->last_state_us = now;
	c->streaming_us = 0;
	c->probe_done = c->probe_ok = false;
	c->p_rx = c->p_lost = 0;
	c->rx_started = false;
	if (c->n_tried < MAX_TRIED) {
		c->tried[c->n_tried++] = a;
	}
	ops->open(anchors[a].mac, c->wearable, &o);
}

static void close_link(struct call *c, uint8_t reason)
{
	if (c->anchor) {
		ops->close(anchors[c->anchor].mac, c->wearable, c->stream_id, reason);
	}
	c->anchor = 0;
	c->vstate = SN_VOICE_IDLE;
}

static void free_call(struct call *c)
{
	memset(c, 0, sizeof(*c));
}

/* The current link failed or failed its probe: try the next anchor. */
static void move_on(struct call *c, bool close_it, int64_t now)
{
	if (close_it) {
		close_link(c, SN_VOICE_R_MOVING);
	} else {
		c->anchor = 0;
		c->vstate = SN_VOICE_IDLE;
	}

	uint8_t a = choose(c, now);

	if (!a && !c->live && c->best_anchor && !anchor_busy(c->best_anchor, c)) {
		/* Everything failed its probe: settle on the least bad one. */
		a = c->best_anchor;
	}
	if (a) {
		open_link(c, a, now);
		return;
	}
	/* Nothing left: start the list over a little later. */
	c->n_tried = 0;
	c->retry_us = now + RETRY_US;
}

static struct call *by_anchor(uint8_t a, uint8_t stream_id)
{
	for (int i = 0; i < SN_CALLS_MAX; i++) {
		if (calls[i].used && calls[i].anchor == a && calls[i].stream_id == stream_id) {
			return &calls[i];
		}
	}
	return NULL;
}

static struct call *by_wearable(uint8_t w)
{
	for (int i = 0; i < SN_CALLS_MAX; i++) {
		if (calls[i].used && calls[i].wearable == w) {
			return &calls[i];
		}
	}
	return NULL;
}

static struct call *by_stream(uint8_t stream_id)
{
	for (int i = 0; i < SN_CALLS_MAX; i++) {
		if (calls[i].used && calls[i].stream_id == stream_id) {
			return &calls[i];
		}
	}
	return NULL;
}

static void go_live(struct call *c)
{
	/* Probe results were for picking an anchor: a live link that fails should
	 * try the others first, then come back to this one. */
	c->n_tried = 0;
	if (c->anchor) {
		c->tried[c->n_tried++] = c->anchor;
	}
	c->live = true;
	c->repairing = false;
	c->giveup_us = 0;
	event(c, SN_CALL_PH_LIVE, SN_VOICE_R_NONE);
}

/* Lock held, at the grace end. Loss (per mille) of the best link measured in
 * this grace: a passed probe counts as 0, a probe still running counts once it
 * has half its frames. UINT32_MAX: nothing measured. */
static uint32_t grace_best_loss_pm(const struct call *c)
{
	uint32_t best = c->best_anchor ? c->best_loss_pm : UINT32_MAX;

	if (c->anchor && c->probe_done && c->probe_ok) {
		return 0;
	}
	if (c->anchor && !c->probe_done && c->vstate == SN_VOICE_STREAMING) {
		uint32_t total = c->p_rx + c->p_lost;

		if (total >= SN_PROBE_MS / 40) {
			uint32_t loss_pm = c->p_lost * 1000 / total;

			if (loss_pm < best) {
				best = loss_pm;
			}
		}
	}
	return best;
}

/* Lock held, grace over. Every link measured was too weak, or a long grace
 * measured none: report NO_VOICE and end the call (the alert stands). True if
 * the call was ended. */
static bool no_voice(struct call *c, int64_t now)
{
	uint32_t loss_pm = grace_best_loss_pm(c);

	if (loss_pm == UINT32_MAX) {
		if (now - c->start_us < SN_NOVOICE_UNMEASURED_MS * 1000LL) {
			return false; /* short grace (SOS): go live and keep looking */
		}
	} else if (loss_pm <= CONFIG_SN_CALLS_NOVOICE_LOSS_PCT * 10) {
		return false;
	}
	close_link(c, SN_VOICE_R_ROOT_CLOSED);
	event(c, SN_CALL_PH_NO_VOICE,
	      loss_pm == UINT32_MAX ? SN_VOICE_R_CONN_FAILED : SN_VOICE_R_LINK_LOST);
	free_call(c);
	return true;
}

/* ---- API ---------------------------------------------------------------- */

void sn_calls_init(const struct sn_calls_ops *o)
{
	pthread_mutex_lock(&lock);
	ops = o;
	memset(calls, 0, sizeof(calls));
	memset(anchors, 0, sizeof(anchors));
	memset(last_alert, 0, sizeof(last_alert));
	pthread_mutex_unlock(&lock);
}

/* Lock held, no call for w. Starts one: GRACE, then LIVE at the grace end. */
static void begin_call(uint8_t w, uint16_t event_seq, uint8_t kind, int64_t now)
{
	struct call *c = NULL;

	for (int i = 0; i < SN_CALLS_MAX && !c; i++) {
		if (!calls[i].used) {
			c = &calls[i];
		}
	}
	if (!c) {
		struct call none = {.wearable = w, .kind = kind};

		event(&none, SN_CALL_PH_NO_CALL, SN_VOICE_R_BUSY);
		return;
	}
	free_call(c);
	c->used = true;
	c->wearable = w;
	c->kind = kind;
	c->event_seq = event_seq;
	c->stream_id = next_stream++;
	if (next_stream == 0) {
		next_stream = 1;
	}
	c->start_us = now;
	c->grace_end_us = now + (kind == SN_EVT_SOS ? SN_GRACE_SOS_MS : SN_GRACE_FALL_MS) * 1000LL;
	event(c, SN_CALL_PH_GRACE, SN_VOICE_R_NONE);
	if (kind == SN_EVT_SOS) {
		move_on(c, false, now); /* current location, now */
	} else {
		c->waiting_location = true;
	}
}

void sn_calls_alert(uint8_t w, uint16_t event_seq, uint8_t kind, int64_t now)
{
	pthread_mutex_lock(&lock);
	if (last_alert[w].known && last_alert[w].seq == event_seq) {
		goto out; /* relayed by another anchor */
	}
	last_alert[w].known = true;
	last_alert[w].seq = event_seq;

	struct call *c = by_wearable(w);

	if (kind == SN_EVT_CANCEL) {
		/* Honoured even once live. The wearable raises CANCEL only in its own
		 * grace (green does nothing in a live call there), so a cancel is
		 * always in time on the wearable, but it can reach us after our grace
		 * has ended: 2026-12-07, wearable 91's cancels arrived 5-9 s after the
		 * SOS, past SN_GRACE_SOS_MS, and the call rang the family anyway. The
		 * Pi hangs up its phone call when the phase goes CANCELLED. Only a
		 * cancel newer than the call's own event counts. */
		if (c && (int16_t)(event_seq - c->event_seq) > 0) {
			close_link(c, SN_VOICE_R_CANCELLED);
			event(c, SN_CALL_PH_CANCELLED, SN_VOICE_R_CANCELLED);
			free_call(c);
		}
		goto out;
	}
	if (kind != SN_EVT_FALL && kind != SN_EVT_SOS) {
		goto out;
	}
	if (c && !c->live && kind == SN_EVT_SOS) {
		/* Red during a fall's grace: the wearable goes live now; so do we. */
		c->kind = SN_EVT_SOS;
		c->grace_end_us = now;
		c->waiting_location = false;
		goto out;
	}
	if (c) {
		/* A new event from a wearable that still has a call: it rebooted
		 * (the old alarm is gone) or a new incident began. End the old call
		 * and start over, or the stale call keeps the new alert out
		 * (2026-11-06: a rebooted wearable's fall joined the old call, which
		 * then timed out). */
		close_link(c, SN_VOICE_R_ROOT_CLOSED);
		event(c, SN_CALL_PH_ENDED, SN_VOICE_R_NONE);
		free_call(c);
	}
	begin_call(w, event_seq, kind, now);
out:
	pthread_mutex_unlock(&lock);
}

bool sn_calls_remote_call(uint8_t w, int64_t now)
{
	pthread_mutex_lock(&lock);

	bool started = by_wearable(w) == NULL;

	if (started) {
		/* Keep the wearable's last event number, so its next real alert
		 * still counts as new. */
		begin_call(w, last_alert[w].known ? last_alert[w].seq : 0, SN_EVT_SOS, now);
	}
	pthread_mutex_unlock(&lock);
	return started;
}

bool sn_calls_remote_end(uint8_t w, int64_t now)
{
	(void)now;
	pthread_mutex_lock(&lock);

	struct call *c = by_wearable(w);

	if (c) {
		close_link(c, SN_VOICE_R_ROOT_CLOSED);
		event(c, SN_CALL_PH_ENDED, SN_VOICE_R_ROOT_CLOSED);
		free_call(c);
	}
	pthread_mutex_unlock(&lock);
	return c != NULL;
}

void sn_calls_alert_at(const struct sn_loc_alert_at *at, int64_t now)
{
	pthread_mutex_lock(&lock);

	struct call *c = by_wearable(at->wearable_id);

	if (c && c->waiting_location && c->event_seq == at->event_seq) {
		c->waiting_location = false;
		if (!c->anchor && anchor_healthy(at->anchor_id, now) &&
		    !anchor_busy(at->anchor_id, c)) {
			open_link(c, at->anchor_id, now);
		} else if (!c->anchor) {
			move_on(c, false, now);
		}
	}
	pthread_mutex_unlock(&lock);
}

void sn_calls_hello(uint8_t a, const uint8_t mac[6], const sn_hello_t *h, int64_t now)
{
	if (a < SN_ID_ANCHOR_MIN || a > SN_ID_ANCHOR_MAX) {
		return;
	}
	pthread_mutex_lock(&lock);
	anchors[a].known = true;
	memcpy(anchors[a].mac, mac, 6);
	anchors[a].parent_rssi = h->parent_rssi;
	anchors[a].hello_us = now;
	pthread_mutex_unlock(&lock);
}

void sn_calls_voice_state(uint8_t a, const uint8_t mac[6], const sn_voice_state_t *s,
			  int64_t now)
{
	pthread_mutex_lock(&lock);

	struct call *c = by_anchor(a, s->stream_id);

	if (!c) {
		goto out;
	}
	if (a >= SN_ID_ANCHOR_MIN && a <= SN_ID_ANCHOR_MAX) {
		memcpy(anchors[a].mac, mac, 6);
	}
	c->last_state_us = now;
	if (s->state == SN_VOICE_STREAMING) {
		/* The wearable stops beaconing in a call: the link is where it is. */
		sn_loc_link(c->wearable, a, mac, now);
	}
	if (s->state == SN_VOICE_STREAMING && c->vstate != SN_VOICE_STREAMING) {
		if (!c->streaming_us) {
			c->streaming_us = now;
			c->next_down_us = now;
		}
		/* Streaming again: the give-up clock is for an unbroken outage. */
		c->giveup_us = 0;
		if (c->live && c->repairing) {
			c->repairing = false;
			event(c, SN_CALL_PH_LIVE, SN_VOICE_R_NONE);
		}
	} else if (s->state == SN_VOICE_RECONNECTING && c->live && !c->repairing) {
		c->repairing = true;
		event(c, SN_CALL_PH_REPAIRING, SN_VOICE_R_NONE);
	} else if (s->state == SN_VOICE_CLOSED) {
		c->vstate = SN_VOICE_IDLE;
		if (s->reason != SN_VOICE_R_ROOT_CLOSED && s->reason != SN_VOICE_R_CANCELLED &&
		    s->reason != SN_VOICE_R_MOVING) {
			if (c->live && !c->repairing) {
				c->repairing = true;
				event(c, SN_CALL_PH_REPAIRING, s->reason);
			}
			if (c->live && !c->giveup_us) {
				c->giveup_us = now + LIVE_GIVEUP_US;
			}
			move_on(c, false, now);
		}
		goto out;
	}
	c->vstate = s->state;
out:
	pthread_mutex_unlock(&lock);
}

void sn_calls_voice_up(uint8_t a, const uint8_t *payload, size_t n, int64_t now)
{
	sn_voice_data_t d;

	(void)now;
	if (n < sizeof(d)) {
		return;
	}
	memcpy(&d, payload, sizeof(d));
	if (d.frame_len < sizeof(sn_voice_probe_t) ||
	    sizeof(d) + (size_t)d.n_frames * d.frame_len != n) {
		return;
	}
	pthread_mutex_lock(&lock);

	struct call *c = by_anchor(a, d.stream_id);

	for (int i = 0; c && i < d.n_frames; i++) {
		const uint8_t *f = payload + sizeof(d) + (size_t)i * d.frame_len;
		sn_voice_probe_t p;

		memcpy(&p, f, sizeof(p));
		if (c->rx_started && p.session != c->rx_session) {
			c->rx_started = false; /* went live, or a new session */
		}
		if (c->rx_started) {
			int16_t gap = (int16_t)(p.counter - c->rx_next);

			if (gap < 0) {
				continue;
			}
			if (p.session == SN_VOICE_SESSION_PROBE) {
				c->p_lost += gap;
			}
		}
		c->rx_started = true;
		c->rx_session = p.session;
		c->rx_next = p.counter + 1;
		if (p.session == SN_VOICE_SESSION_PROBE) {
			c->p_rx++;
			c->wear_rx = p.rx_ok;
			c->wear_miss = p.rx_missing;
			continue;
		}
		c->up_audio++;
		if (c->live && ops->up && d.frame_len == SN_VOICE_FRAME_OCTETS) {
			uint8_t one[sizeof(sn_voice_data_t) + SN_VOICE_FRAME_OCTETS];
			sn_voice_data_t od = d;

			od.n_frames = 1;
			od.first_frame = d.first_frame + i;
			memcpy(one, &od, sizeof(od));
			memcpy(one + sizeof(od), f, d.frame_len);
			ops->up(c->wearable, one, sizeof(one));
		}
	}
	pthread_mutex_unlock(&lock);
}

void sn_calls_pi_data(const uint8_t *payload, size_t n, int64_t now)
{
	sn_voice_data_t d;

	if (n < sizeof(d)) {
		return;
	}
	memcpy(&d, payload, sizeof(d));
	if (d.frame_len != SN_VOICE_FRAME_OCTETS ||
	    sizeof(d) + (size_t)d.n_frames * d.frame_len != n) {
		return;
	}
	pthread_mutex_lock(&lock);

	struct call *c = by_stream(d.stream_id);

	for (int i = 0; c && i < d.n_frames; i++) {
		if (c->pi_n == PI_QUEUE) {
			memmove(c->pi_frames[0], c->pi_frames[1],
				(PI_QUEUE - 1) * SN_VOICE_FRAME_OCTETS);
			c->pi_n--;
		}
		memcpy(c->pi_frames[c->pi_n++], payload + sizeof(d) + (size_t)i * d.frame_len,
		       d.frame_len);
		c->pi_rx++;
		c->pi_last_us = now;
	}
	pthread_mutex_unlock(&lock);
}

void sn_calls_pi_close(uint8_t stream_id, int64_t now)
{
	(void)now;
	pthread_mutex_lock(&lock);

	struct call *c = by_stream(stream_id);

	if (c) {
		close_link(c, SN_VOICE_R_ROOT_CLOSED);
		event(c, SN_CALL_PH_ENDED, SN_VOICE_R_ROOT_CLOSED);
		free_call(c);
	}
	pthread_mutex_unlock(&lock);
}

/* Lock held. One downlink packet: the Pi's audio when it is flowing, else probes. */
static void send_down(struct call *c, int64_t now)
{
	uint8_t p[sizeof(sn_voice_data_t) + DOWN_BATCH * SN_VOICE_FRAME_OCTETS];
	sn_voice_data_t d = {
		.stream_id = c->stream_id, .n_frames = DOWN_BATCH,
		.frame_len = SN_VOICE_FRAME_OCTETS, .first_frame = c->tx_counter,
	};
	bool pi = c->live && now - c->pi_last_us < PI_FRESH_US;

	memset(p, 0, sizeof(p));
	memcpy(p, &d, sizeof(d));
	for (int i = 0; i < DOWN_BATCH; i++) {
		uint8_t *f = p + sizeof(d) + i * SN_VOICE_FRAME_OCTETS;

		if (pi) {
			if (!c->pi_playing && c->pi_n >= PI_PREBUFFER) {
				c->pi_playing = true;
			}
			if (c->pi_playing && c->pi_n == 0) {
				c->pi_playing = false;
				c->pi_gaps++;
			}
			if (c->pi_playing) {
				memcpy(f, c->pi_frames[0], SN_VOICE_FRAME_OCTETS);
				memmove(c->pi_frames[0], c->pi_frames[1],
					(size_t)(--c->pi_n) * SN_VOICE_FRAME_OCTETS);
			}
			c->tx_counter++;
			continue;
		}

		sn_voice_probe_t probe = {.session = SN_VOICE_SESSION_PROBE, .counter = c->tx_counter++};

		memcpy(f, &probe, sizeof(probe));
	}
	ops->down(anchors[c->anchor].mac, c->wearable, p, sizeof(p));
}

static void tick_call(struct call *c, int64_t now)
{
	if (c->waiting_location &&
	    now - c->start_us > (SN_LOC_ALERT_WINDOW_MS + 1000) * 1000LL) {
		c->waiting_location = false; /* no settled location: use the current one */
	}
	if (!c->anchor && !c->waiting_location && now >= c->retry_us) {
		uint8_t a = choose(c, now);

		if (a) {
			open_link(c, a, now);
		} else {
			c->n_tried = 0;
			c->retry_us = now + RETRY_US;
		}
	}
	if (c->live && c->giveup_us && now >= c->giveup_us) {
		close_link(c, SN_VOICE_R_LINK_LOST);
		event(c, SN_CALL_PH_ENDED, SN_VOICE_R_LINK_LOST);
		free_call(c);
		return;
	}
	if (!c->live && now >= c->grace_end_us) {
		if (no_voice(c, now)) {
			return;
		}
		go_live(c);
	}
	if (!c->anchor) {
		return;
	}
	if (now - c->last_state_us > STATE_STALE_US) {
		/* The anchor stopped reporting: it rebooted or left the mesh. */
		if (c->live && !c->repairing) {
			c->repairing = true;
			event(c, SN_CALL_PH_REPAIRING, SN_VOICE_R_LINK_LOST);
		}
		if (c->live && !c->giveup_us) {
			c->giveup_us = now + LIVE_GIVEUP_US;
		}
		move_on(c, true, now);
		return;
	}
	if (c->vstate != SN_VOICE_STREAMING) {
		/* Probing only: once live, the anchor's own retry and its CLOSED
		 * report decide. */
		if (!c->live && now - c->open_us > SN_PROBE_JOIN_MS * 1000LL) {
			move_on(c, true, now);
		}
		return;
	}
	if (now - c->next_down_us > 5 * DOWN_PERIOD_US) {
		c->next_down_us = now; /* fell behind: don't burst */
	}
	while (now >= c->next_down_us) {
		send_down(c, now);
		c->next_down_us += DOWN_PERIOD_US;
	}
	if (!c->live && !c->probe_done && now - c->streaming_us >= SN_PROBE_MS * 1000LL) {
		uint32_t total = c->p_rx + c->p_lost;
		uint32_t loss_pm = total ? c->p_lost * 1000 / total : 1000;

		c->probe_done = true;
		c->probe_ok = total >= SN_PROBE_MS / 20 && loss_pm <= SN_PROBE_MAX_LOSS_PCT * 10;
		if (!c->best_anchor || loss_pm < c->best_loss_pm) {
			c->best_anchor = c->anchor;
			c->best_loss_pm = loss_pm;
		}
		if (!c->probe_ok) {
			move_on(c, true, now);
		}
	}
}

void sn_calls_tick(int64_t now)
{
	pthread_mutex_lock(&lock);
	for (int i = 0; i < SN_CALLS_MAX; i++) {
		if (calls[i].used) {
			tick_call(&calls[i], now);
		}
	}
	pthread_mutex_unlock(&lock);
}

size_t sn_calls_status(struct sn_calls_status *out, size_t max)
{
	size_t n = 0;

	pthread_mutex_lock(&lock);
	for (int i = 0; i < SN_CALLS_MAX && n < max; i++) {
		const struct call *c = &calls[i];

		if (!c->used) {
			continue;
		}
		out[n++] = (struct sn_calls_status){
			.stream_id = c->stream_id, .wearable_id = c->wearable, .anchor_id = c->anchor,
			.live = c->live, .repairing = c->repairing, .vstate = c->vstate,
			.probe_rx = c->p_rx, .probe_lost = c->p_lost, .up_audio = c->up_audio,
			.pi_rx = c->pi_rx, .pi_gaps = c->pi_gaps, .wear_rx = c->wear_rx,
			.wear_miss = c->wear_miss, .n_tried = c->n_tried,
		};
	}
	pthread_mutex_unlock(&lock);
	return n;
}
