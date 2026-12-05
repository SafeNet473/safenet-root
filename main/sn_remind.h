#pragma once
/* Root reminders (safenet_proto.h, "Reminders"): mesh sends, console lines,
 * timeouts; the rules are in sn_remind_core.h. CONFIG_SN_REMINDERS=n leaves
 * these as stubs. Lines (the contract with the Pi, safenet-rpi's dashboard
 * parses them):
 *   SN t=<s> REMIND w=<wid> id=<id> seq=<n> sent
 *   SN t=<s> REMINDACK w=<wid> seq=<n> a=<anchor>
 *   SN t=<s> REMINDFAIL w=<wid> seq=<n>       (no ack in 60 s, no anchor, or
 *                                              replaced by a newer reminder)
 *   SN t=<s> REMIND w=<wid> id=<id> bad       (refused: unknown wearable or id)
 * Console input: "remind <wid> <id>", id 1 meds, 2 phone, 3 nurse station,
 * 16 no voice. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "safenet_proto.h"

void sn_remind_root_start(void);

/* Sends a reminder (any task; never blocks on the mesh: the sends run in its
 * own task, independent of sn_calls' reliable queue). Returns its seq (1-255)
 * or a negative errno. For the call manager's NO_VOICE: sn_calls_root.c calls
 * sn_remind_send(w, SN_REMIND_NO_VOICE) after it queued the VOICE_CLOSE. */
int sn_remind_send(uint8_t wearable_id, uint8_t id);

/* A console line: true if it was "remind ..." (handled). */
bool sn_remind_root_line(const char *line);

/* From root.c's handle(). */
void sn_remind_root_hello(uint8_t anchor_id, const uint8_t mac[6]);
void sn_remind_root_sighting(uint8_t anchor_id, const sn_sighting_t *s);
