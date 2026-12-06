/* Root reminder logic. See sn_remind_core.h. */
#include <errno.h>
#include <string.h>

#include "sn_remind_core.h"

struct pending {
	bool used;
	sn_cmd_remind_t c;
	int64_t until_us;
};

struct anchor {
	bool used;
	uint8_t mac[6];
	int64_t hello_us;
};

static const struct sn_remind_ops *ops;
static struct pending pend[SN_REMIND_MAX_PENDING];
static struct anchor anchors[SN_REMIND_MAX_ANCHORS];
static uint8_t last_ack[256]; /* latest remind_ack seen per wearable */
static uint8_t next_seq;

void sn_remind_init(const struct sn_remind_ops *o, uint8_t seq_start)
{
	ops = o;
	memset(pend, 0, sizeof(pend));
	memset(anchors, 0, sizeof(anchors));
	memset(last_ack, 0, sizeof(last_ack));
	next_seq = seq_start;
}

bool sn_remind_id_valid(uint8_t id)
{
	return id == SN_REMIND_MEDS || id == SN_REMIND_PHONE || id == SN_REMIND_STATION ||
	       id == SN_REMIND_WATER ||
	       id == SN_REMIND_NO_VOICE;
}

static bool anchor_live(const struct anchor *a, int64_t now)
{
	return a->used && now - a->hello_us <= SN_REMIND_ANCHOR_MAX_MS * 1000LL;
}

static void fail(struct pending *p)
{
	p->used = false;
	ops->failed(p->c.wearable_id, p->c.seq);
}

int sn_remind_send_at(uint8_t w, uint8_t id, int64_t now)
{
	struct pending *p = NULL;
	unsigned n = 0;

	if (w < SN_ID_WEAR_MIN || w > SN_ID_WEAR_MAX || !sn_remind_id_valid(id)) {
		return -EINVAL;
	}
	do {
		next_seq++;
	} while (next_seq == 0 || next_seq == last_ack[w]);

	for (size_t i = 0; i < SN_REMIND_MAX_PENDING; i++) {
		if (pend[i].used && pend[i].c.wearable_id == w) {
			fail(&pend[i]); /* superseded */
		}
	}
	for (size_t i = 0; i < SN_REMIND_MAX_PENDING && !p; i++) {
		if (!pend[i].used) {
			p = &pend[i];
		}
	}
	if (!p) {
		/* Full: the oldest gives way. */
		p = &pend[0];
		for (size_t i = 1; i < SN_REMIND_MAX_PENDING; i++) {
			if (pend[i].until_us < p->until_us) {
				p = &pend[i];
			}
		}
		fail(p);
	}
	*p = (struct pending){
		.used = true,
		.c = {.wearable_id = w, .id = id, .seq = next_seq},
		.until_us = now + SN_REMIND_TIMEOUT_MS * 1000LL,
	};
	for (size_t i = 0; i < SN_REMIND_MAX_ANCHORS; i++) {
		if (anchor_live(&anchors[i], now)) {
			ops->send(anchors[i].mac, &p->c);
			n++;
		}
	}
	ops->sent(w, id, p->c.seq, n);
	if (n == 0) {
		fail(p);
		return next_seq;
	}
	return p->c.seq;
}

void sn_remind_anchor(uint8_t anchor_id, const uint8_t mac[6], int64_t now)
{
	struct anchor *a = NULL, *free_slot = NULL, *oldest = NULL;

	(void)anchor_id; /* keyed on the MAC: the ID is unknown until the nRF talks */
	for (size_t i = 0; i < SN_REMIND_MAX_ANCHORS; i++) {
		struct anchor *x = &anchors[i];

		if (x->used && memcmp(x->mac, mac, 6) == 0) {
			a = x;
			break;
		}
		if (!x->used && !free_slot) {
			free_slot = x;
		}
		if (x->used && (!oldest || x->hello_us < oldest->hello_us)) {
			oldest = x;
		}
	}
	if (a && anchor_live(a, now)) {
		a->hello_us = now;
		return;
	}
	if (!a) {
		a = free_slot ? free_slot : oldest;
		a->used = true;
		memcpy(a->mac, mac, 6);
	}
	a->hello_us = now;
	/* New (or back after a silence): give it what is still pending. */
	for (size_t i = 0; i < SN_REMIND_MAX_PENDING; i++) {
		if (pend[i].used) {
			ops->send(a->mac, &pend[i].c);
		}
	}
}

void sn_remind_sighting(uint8_t anchor_id, uint8_t w, uint8_t ack)
{
	if (ack == 0) {
		return;
	}
	last_ack[w] = ack;
	for (size_t i = 0; i < SN_REMIND_MAX_PENDING; i++) {
		struct pending *p = &pend[i];

		if (p->used && p->c.wearable_id == w && p->c.seq == ack) {
			p->used = false;
			ops->acked(w, ack, anchor_id);
		}
	}
}

void sn_remind_tick(int64_t now)
{
	for (size_t i = 0; i < SN_REMIND_MAX_PENDING; i++) {
		if (pend[i].used && now >= pend[i].until_us) {
			fail(&pend[i]);
		}
	}
}

size_t sn_remind_pending(void)
{
	size_t n = 0;

	for (size_t i = 0; i < SN_REMIND_MAX_PENDING; i++) {
		n += pend[i].used;
	}
	return n;
}
