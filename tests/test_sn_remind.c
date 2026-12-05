/* PC test for the root's reminder logic (sn_remind). No hardware.
 *   tests/run.sh */
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "safenet_proto.h"
#include "sn_remind_core.h"

static const uint8_t MAC[4][6] = {{0}, {0, 0, 0, 0, 0, 1}, {0, 0, 0, 0, 0, 2}, {0, 0, 0, 0, 0, 3}};

static struct {
	int sends, sent, acked, failed;
	uint8_t send_to[16];
	sn_cmd_remind_t last_cmd;
	unsigned last_n;
	uint8_t ack_seq, ack_anchor, fail_seq;
} rec;

static void op_send(const uint8_t mac[6], const sn_cmd_remind_t *c)
{
	rec.send_to[rec.sends++ % 16] = mac[5];
	rec.last_cmd = *c;
}
static void op_sent(uint8_t w, uint8_t id, uint8_t seq, unsigned n)
{
	(void)w, (void)id, (void)seq;
	rec.sent++;
	rec.last_n = n;
}
static void op_acked(uint8_t w, uint8_t seq, uint8_t a)
{
	(void)w;
	rec.acked++;
	rec.ack_seq = seq;
	rec.ack_anchor = a;
}
static void op_failed(uint8_t w, uint8_t seq)
{
	(void)w;
	rec.failed++;
	rec.fail_seq = seq;
}

static const struct sn_remind_ops ops = {op_send, op_sent, op_acked, op_failed};

#define S(x) ((int64_t)(x) * 1000000LL)

int main(void)
{
	int seq, seq2;

	(void)seq2;

	/* No anchors: sent, then failed at once. */
	sn_remind_init(&ops, 0);
	memset(&rec, 0, sizeof(rec));
	seq = sn_remind_send_at(91, SN_REMIND_MEDS, S(1));
	assert(seq == 1 && rec.sent == 1 && rec.last_n == 0 && rec.failed == 1 && rec.sends == 0);
	assert(sn_remind_pending() == 0);

	/* Bad input. */
	assert(sn_remind_send_at(10, SN_REMIND_MEDS, S(1)) == -EINVAL);
	assert(sn_remind_send_at(91, 7, S(1)) == -EINVAL);
	assert(sn_remind_send_at(255, 1, S(1)) == -EINVAL);

	/* Two anchors: both get it; an ack from anchor 2's sighting confirms it. */
	sn_remind_init(&ops, 0);
	memset(&rec, 0, sizeof(rec));
	sn_remind_anchor(1, MAC[1], S(0));
	sn_remind_anchor(2, MAC[2], S(0));
	seq = sn_remind_send_at(91, SN_REMIND_PHONE, S(1));
	assert(seq == 1 && rec.sends == 2 && rec.last_n == 2);
	assert(rec.last_cmd.wearable_id == 91 && rec.last_cmd.id == 2 && rec.last_cmd.seq == 1);
	sn_remind_sighting(1, 91, 0);   /* old anchor: no field */
	sn_remind_sighting(1, 92, 1);   /* another wearable */
	assert(rec.acked == 0);
	sn_remind_sighting(2, 91, 1);
	assert(rec.acked == 1 && rec.ack_seq == 1 && rec.ack_anchor == 2 && sn_remind_pending() == 0);
	sn_remind_sighting(1, 91, 1);   /* repeats of the ack: nothing more */
	assert(rec.acked == 1);

	/* The next seq skips the wearable's current ack. Counter at 1, ack 1 for
	 * 91: next is 2. Make the ack 2 first, so it must skip to 3. */
	sn_remind_sighting(1, 91, 2);
	seq = sn_remind_send_at(91, SN_REMIND_STATION, S(2));
	assert(seq == 3);

	/* A newer one for the same wearable replaces it; the older fails. */
	seq2 = sn_remind_send_at(91, SN_REMIND_NO_VOICE, S(3));
	assert(seq2 == 4 && rec.failed == 1 && rec.fail_seq == 3 && sn_remind_pending() == 1);

	/* Timeout at 60 s. Anchors unseen for 30 s are no longer sent to. */
	sn_remind_tick(S(3) + SN_REMIND_TIMEOUT_MS * 1000LL - 1);
	assert(rec.failed == 1);
	sn_remind_tick(S(3) + SN_REMIND_TIMEOUT_MS * 1000LL);
	assert(rec.failed == 2 && rec.fail_seq == 4 && sn_remind_pending() == 0);
	rec.sends = 0;
	seq = sn_remind_send_at(93, 1, S(40));
	assert(rec.sends == 0 && rec.failed == 3);

	/* An anchor that appears while one is pending gets it. */
	sn_remind_anchor(1, MAC[1], S(41));
	seq = sn_remind_send_at(93, 1, S(41));
	assert(rec.sends == 1);
	sn_remind_anchor(3, MAC[3], S(42));
	assert(rec.sends == 2 && rec.send_to[1] == 3 && rec.last_cmd.seq == seq);
	sn_remind_anchor(3, MAC[3], S(45)); /* a repeat HELLO: no resend */
	assert(rec.sends == 2);

	/* Wrap: never 0. */
	sn_remind_init(&ops, 254);
	sn_remind_anchor(1, MAC[1], S(0));
	assert(sn_remind_send_at(91, 1, S(1)) == 255);
	assert(sn_remind_send_at(91, 1, S(1)) == 1);

	printf("sn_remind: all passed\n");
	return 0;
}
