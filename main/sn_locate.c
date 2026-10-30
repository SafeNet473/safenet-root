/* Root: wearable location from anchor sightings. See sn_locate.h for the rule. */
#include <pthread.h>
#include <stdlib.h>
#include <string.h>

#include "sn_locate.h"

#define EXPIRE_US ((int64_t)SN_LOC_EXPIRE_MS * 1000)
#define HOLD_US   ((int64_t)SN_LOC_HOLD_MS * 1000)

struct seen {
	bool     valid;
	uint8_t  anchor_id;
	uint8_t  mac[6];
	int8_t   rssi_avg, rssi_max;
	uint8_t  n_heard;
	int64_t  t_us;
};

struct wear {
	struct sn_loc loc;
	struct seen   seen[SN_LOC_MAX_ANCHORS];
	uint8_t       hold_anchor; /* 0 = no move pending */
	int64_t       hold_since_us;
};

/* Allocated on first sighting: most of the 191 wearable IDs are never used. */
static struct wear *wears[SN_ID_WEAR_MAX + 1];
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static sn_loc_cb_t user_cb;

struct decision {
	enum sn_loc_change what; /* 0 = none */
	struct sn_loc loc;
	uint8_t prev;
};

static bool usable(const struct seen *s, int64_t now)
{
	return s->valid && now - s->t_us < EXPIRE_US && s->n_heard >= SN_LOC_MIN_HEARD;
}

static struct seen *find(struct wear *w, uint8_t anchor_id)
{
	for (int i = 0; i < SN_LOC_MAX_ANCHORS; i++) {
		if (w->seen[i].valid && w->seen[i].anchor_id == anchor_id) {
			return &w->seen[i];
		}
	}
	return NULL;
}

/* A free slot, else the oldest expired one, else the weakest. */
static struct seen *slot_for(struct wear *w, int64_t now)
{
	struct seen *pick = NULL;

	for (int i = 0; i < SN_LOC_MAX_ANCHORS; i++) {
		struct seen *s = &w->seen[i];

		if (!s->valid) {
			return s;
		}
		if (now - s->t_us >= EXPIRE_US) {
			if (!pick || now - pick->t_us < EXPIRE_US || s->t_us < pick->t_us) {
				pick = s;
			}
		} else if (!pick || (now - pick->t_us < EXPIRE_US && s->rssi_avg < pick->rssi_avg)) {
			pick = s;
		}
	}
	return pick;
}

static struct seen *strongest(struct wear *w, int64_t now)
{
	struct seen *best = NULL;

	for (int i = 0; i < SN_LOC_MAX_ANCHORS; i++) {
		struct seen *s = &w->seen[i];

		if (usable(s, now) && (!best || s->rssi_avg > best->rssi_avg)) {
			best = s;
		}
	}
	return best;
}

static void set_anchor(struct wear *w, const struct seen *s, int64_t now)
{
	w->loc.anchor_id = s->anchor_id;
	memcpy(w->loc.anchor_mac, s->mac, 6);
	w->loc.rssi_avg = s->rssi_avg;
	w->loc.since_us = now;
	w->hold_anchor = 0;
}

/* The location rule. lost_ok: only sn_loc_tick() may decide LOST. */
static struct decision decide(struct wear *w, int64_t now, bool lost_ok)
{
	struct decision d = { .prev = w->loc.anchor_id };
	struct seen *best = strongest(w, now);

	if (w->loc.anchor_id == 0) {
		if (best) {
			set_anchor(w, best, now);
			d.what = SN_LOC_FOUND;
		}
	} else {
		struct seen *cur = find(w, w->loc.anchor_id);

		if (!cur || !usable(cur, now)) {
			if (best) {
				set_anchor(w, best, now);
				d.what = SN_LOC_MOVED;
			} else if (lost_ok) {
				w->loc.anchor_id = 0;
				w->loc.since_us = now;
				w->hold_anchor = 0;
				d.what = SN_LOC_LOST;
			}
		} else if (best != cur && best->rssi_avg >= cur->rssi_avg + SN_LOC_HYST_DB) {
			if (w->hold_anchor != best->anchor_id) {
				w->hold_anchor = best->anchor_id;
				w->hold_since_us = now;
			} else if (now - w->hold_since_us >= HOLD_US) {
				set_anchor(w, best, now);
				d.what = SN_LOC_MOVED;
			}
		} else {
			w->hold_anchor = 0; /* the candidate didn't stay clearly better */
		}
	}
	d.loc = w->loc;
	return d;
}

static void report(const struct decision *d)
{
	if (d->what && user_cb) {
		user_cb(d->what, &d->loc, d->what == SN_LOC_FOUND ? 0 : d->prev);
	}
}

void sn_loc_init(sn_loc_cb_t cb)
{
	user_cb = cb;
}

void sn_loc_sighting(uint8_t anchor_id, const uint8_t anchor_mac[6],
		     const sn_sighting_t *s, int64_t now_us)
{
	uint8_t id = s->wearable_id;

	if (id < SN_ID_WEAR_MIN || id > SN_ID_WEAR_MAX) {
		return;
	}
	pthread_mutex_lock(&lock);

	struct wear *w = wears[id];

	if (!w) {
		w = wears[id] = calloc(1, sizeof(*w));
		if (!w) {
			pthread_mutex_unlock(&lock);
			return;
		}
		w->loc.wearable_id = id;
		w->loc.event_seq = s->event_seq;
	}

	struct seen *e = find(w, anchor_id);

	if (!e) {
		e = slot_for(w, now_us);
	}
	*e = (struct seen){
		.valid = true, .anchor_id = anchor_id,
		.rssi_avg = s->rssi_avg, .rssi_max = s->rssi_max, .n_heard = s->n_heard,
		.t_us = now_us,
	};
	memcpy(e->mac, anchor_mac, 6);

	if (sn_seq_newer(s->event_seq, w->loc.event_seq)) {
		w->loc.event_seq = s->event_seq;
	}
	if (usable(e, now_us)) {
		w->loc.last_us = now_us;
	}
	if (anchor_id == w->loc.anchor_id) {
		w->loc.rssi_avg = s->rssi_avg;
		memcpy(w->loc.anchor_mac, anchor_mac, 6);
	}

	struct decision d = decide(w, now_us, false);

	pthread_mutex_unlock(&lock);
	report(&d);
}

void sn_loc_tick(int64_t now_us)
{
	for (int id = SN_ID_WEAR_MIN; id <= SN_ID_WEAR_MAX; id++) {
		pthread_mutex_lock(&lock);

		struct decision d = { 0 };

		if (wears[id]) {
			d = decide(wears[id], now_us, true);
		}
		pthread_mutex_unlock(&lock);
		report(&d);
	}
}

bool sn_loc_get(uint8_t wearable_id, struct sn_loc *out)
{
	pthread_mutex_lock(&lock);

	bool ok = wears[wearable_id] != NULL;

	if (ok) {
		*out = wears[wearable_id]->loc;
	}
	pthread_mutex_unlock(&lock);
	return ok;
}

static int by_rssi(const void *a, const void *b)
{
	return ((const struct sn_loc_seen *)b)->rssi_avg - ((const struct sn_loc_seen *)a)->rssi_avg;
}

size_t sn_loc_seen(uint8_t wearable_id, int64_t now_us, struct sn_loc_seen *out, size_t max)
{
	size_t n = 0;

	pthread_mutex_lock(&lock);

	struct wear *w = wears[wearable_id];

	for (int i = 0; w && i < SN_LOC_MAX_ANCHORS && n < max; i++) {
		const struct seen *s = &w->seen[i];

		if (s->valid) {
			out[n++] = (struct sn_loc_seen){
				.anchor_id = s->anchor_id, .rssi_avg = s->rssi_avg,
				.rssi_max = s->rssi_max, .n_heard = s->n_heard,
				.t_us = s->t_us, .usable = usable(s, now_us),
			};
		}
	}
	pthread_mutex_unlock(&lock);
	qsort(out, n, sizeof(*out), by_rssi);
	return n;
}
