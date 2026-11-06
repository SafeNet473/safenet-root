#pragma once
/* Root: sn_calls wired to the mesh, the Pi link and the console. root.c calls
 * these; with CONFIG_SN_CALLS off they do nothing. */
#include <stddef.h>
#include <stdint.h>

#include "safenet_proto.h"
#include "sn_locate.h"

void sn_calls_root_start(void);
void sn_calls_root_alert(const sn_alert_t *al);
void sn_calls_root_alert_at(const struct sn_loc_alert_at *at);
void sn_calls_root_hello(uint8_t anchor_id, const uint8_t mac[6], const sn_hello_t *h);
/* VOICE_UP and VOICE_STATE from an anchor, payload only. */
void sn_calls_root_rx(uint8_t anchor_id, const uint8_t mac[6], uint8_t type, const uint8_t *p,
		      size_t n);
