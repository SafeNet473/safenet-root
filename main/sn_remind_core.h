#pragma once
/* Root: reminders to wearables (safenet_proto.h, "Reminders"). Pure logic like
 * sn_calls: the caller passes the time and does the I/O through the ops, so it
 * is unit-tested on the PC (tests/test_sn_remind.c). sn_remind.c is the glue
 * (mesh, console lines, its own task) and has the API (sn_remind.h).
 *
 *   send     seq = next of a global 8-bit counter, skipping 0 and the
 *            wearable's current remind_ack (so an old ack can't confirm a new
 *            reminder). SN_T_CMD to every anchor heard (HELLO) in the last
 *            SN_REMIND_ANCHOR_MAX_MS; an anchor that appears while it is
 *            pending gets it too. One pending reminder per wearable: a newer
 *            one replaces it, and the older is reported failed at once
 *            (anchors replace it as well).
 *   ack      a SIGHTING of that wearable, from any anchor, with remind_ack == seq.
 *   fail     no ack within SN_REMIND_TIMEOUT_MS, or no anchor to send it to. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "safenet_proto.h"

#define SN_REMIND_ANCHOR_MAX_MS 30000
#define SN_REMIND_MAX_PENDING   16
#define SN_REMIND_MAX_ANCHORS   32

struct sn_remind_ops {
	/* Reliable mesh send of SN_T_CMD (dest_id = c->wearable_id) to one anchor ESP. */
	void (*send)(const uint8_t anchor_mac[6], const sn_cmd_remind_t *c);
	void (*sent)(uint8_t wearable_id, uint8_t id, uint8_t seq, unsigned n_anchors);
	void (*acked)(uint8_t wearable_id, uint8_t seq, uint8_t anchor_id);
	void (*failed)(uint8_t wearable_id, uint8_t seq);
};

/* seq_start: where the counter starts (random at boot, so a rebooted root
 * doesn't reuse the seq a wearable last played). */
void sn_remind_init(const struct sn_remind_ops *ops, uint8_t seq_start);

/* Is id a reminder the wearables know (SN_REMIND_*)? */
bool sn_remind_id_valid(uint8_t id);

/* Returns the seq (1-255), or -EINVAL for a bad wearable or id. With no anchor
 * known it still returns the seq, after reporting it sent and failed. */
int sn_remind_send_at(uint8_t wearable_id, uint8_t id, int64_t now_us);

/* Every HELLO. */
void sn_remind_anchor(uint8_t anchor_id, const uint8_t anchor_mac[6], int64_t now_us);

/* Every SIGHTING; remind_ack 0 for anchors that don't send it. */
void sn_remind_sighting(uint8_t anchor_id, uint8_t wearable_id, uint8_t remind_ack);

/* About once a second: timeouts. */
void sn_remind_tick(int64_t now_us);

/* Pending reminders. */
size_t sn_remind_pending(void);
