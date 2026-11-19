/*
 * Root role: mesh -> wearable table -> USB console (the PC).
 *
 * Every SafeNet body that reaches the root is checked, de-duplicated on
 * (src_id, seq) and applied to the wearable table:
 *   ATTACH  accepted unless its conn_cnt is older than the one we hold;
 *           the newest connection wins even if an older anchor's ATTACH
 *           arrives late.
 *   DETACH  accepted only if it matches the current entry (same anchor,
 *           same conn_cnt): a late DETACH from the previous anchor must not
 *           erase the newer ATTACH.
 * Downlink later uses the table: wearable -> anchor MAC.
 *
 * Console lines meant for a PC viewer start with "SN ":
 *   SN t=<s> ATTACH w=<id> a=<anchor> cnt=<n> rssi=<dBm> mac=<anchor ESP>
 *   SN t=<s> MOVE   w=<id> a=<old>-><new> cnt=<n> rssi=<dBm> mac=<anchor ESP>
 *   SN t=<s> DETACH w=<id> a=<anchor> cnt=<n>
 *   SN t=<s> ALERT  w=<id> a=<anchor> seq=<event_seq> kind=FALL|SOS|CANCEL|? rssi=<dBm>
 *            (one per relaying anchor; the viewer de-duplicates on w + seq)
 *   SN t=<s> STALE  <type> w=<id> a=<anchor> cnt=<n> have a=<anchor> cnt=<n>
 *   SN t=<s> DUP    src=<id> seq=<n>
 *   SN t=<s> TABLE  w=<id> a=<anchor> state=attached|detached age=<s>
 *   SN t=<s> HELLO  mac=<anchor ESP> a=<id> layer=<n> rssi=<dBm> q=<n> up=<s> uok= ubad=
 *                   parent=<root|parent's MAC>
 *
 * Anchors on the scan-only firmware send SIGHTINGs instead of ATTACH/DETACH;
 * sn_locate turns them into a location (the ATTACH table above stays for
 * anchors still on the connect firmware):
 *   SN t=<s> SIGHT  w=<id> a=<anchor> avg=<dBm> max=<dBm> n=<heard> seq=<event_seq> [worn=0|1]
 *            [batt=<%> vbat=<mV> chg=discharging|charging|full|fault|unknown]
 *            (worn= only for a wearable with a touch sensor, via an anchor
 *            that sends the 7-byte sighting; batt= only for a wearable with
 *            a battery monitor, via an anchor that sends the 10-byte one)
 *   SN t=<s> LOC    FOUND|MOVED|LOST w=<id> a=<anchor> from=<prev> rssi=<dBm> mac=<anchor ESP>
 *   SN t=<s> WHERE  w=<id> a=<anchor> rssi=<dBm> age=<s> seen=<a>:<avg>,...
 *   SN t=<s> ALERTAT w=<id> seq=<event_seq> a=<anchor> rssi=<dBm> windows=<n> mac=<anchor ESP>
 *            (once per event, about 5 s after its first ALERT: where it happened)
 */
#include <stdio.h>
#include <stddef.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_mac.h"
#include "esp_mesh.h"
#include "esp_timer.h"
#include "esp_log.h"

#include "safenet_proto.h"
#include "sn_esp.h"
#include "sn_locate.h"
#include "sn_voice_test.h"
#include "sn_calls_root.h"

static const char *TAG = "root";

/* Mesh retransmissions and repeated broadcasts arrive within a few seconds;
 * a rebooted sender restarting at seq 0 must not be mistaken for them. */
#define DUP_SLOTS      8
#define DUP_WINDOW_MS  5000
#define TABLE_EVERY_MS 10000
#define LOC_TICK_MS    500

typedef struct {
	bool     valid, attached;
	uint8_t  anchor;
	uint8_t  mac[6];   /* anchor ESP that relayed it: downlink target */
	uint16_t conn_cnt;
	int8_t   rssi;
	int64_t  t_us;     /* last change */
} wearable_t;

typedef struct {
	uint16_t seq;
	uint32_t t_ms;     /* 0 = empty */
} seen_t;

static wearable_t wear[256];
static seen_t seen[256][DUP_SLOTS];
static uint8_t seen_next[256];
static uint32_t n_rx, n_bad, n_dup, n_stale, n_hello;

static double now_s(void)
{
	return esp_timer_get_time() / 1e6;
}

/* A SIGHTING or ALERT names its relaying anchor (the frame's src_id) and the
 * wearable. Both index tables sized for the legal ranges, so a frame with
 * anything else is dropped before it is printed or used. */
static bool ids_ok(uint8_t anchor, uint8_t wearable)
{
	return anchor >= SN_ID_ANCHOR_MIN && anchor <= SN_ID_ANCHOR_MAX &&
	       wearable >= SN_ID_WEAR_MIN && wearable <= SN_ID_WEAR_MAX;
}

static bool is_dup(uint8_t src, uint16_t seq)
{
	uint32_t now = (uint32_t)(esp_timer_get_time() / 1000) | 1; /* never 0 */

	for (int i = 0; i < DUP_SLOTS; i++) {
		seen_t *s = &seen[src][i];

		if (s->t_ms && s->seq == seq && now - s->t_ms < DUP_WINDOW_MS) {
			return true;
		}
	}
	seen[src][seen_next[src]] = (seen_t){ .seq = seq, .t_ms = now };
	seen_next[src] = (seen_next[src] + 1) % DUP_SLOTS;
	return false;
}

static void on_attach(uint8_t anchor, const uint8_t *mac, const sn_attach_t *a)
{
	wearable_t *w = &wear[a->wearable_id];
	uint16_t cnt = a->conn_cnt;

	if (w->valid && sn_seq_newer(w->conn_cnt, cnt)) {
		n_stale++;
		printf("SN t=%.1f STALE ATTACH w=%u a=%u cnt=%u have a=%u cnt=%u\n",
		       now_s(), a->wearable_id, anchor, cnt, w->anchor, w->conn_cnt);
		return;
	}

	bool moved = w->valid && w->attached && w->anchor != anchor;
	uint8_t prev = w->anchor;

	*w = (wearable_t){
		.valid = true, .attached = true, .anchor = anchor,
		.conn_cnt = cnt, .rssi = a->rssi, .t_us = esp_timer_get_time(),
	};
	memcpy(w->mac, mac, 6);

	if (moved) {
		printf("SN t=%.1f MOVE w=%u a=%u->%u cnt=%u rssi=%d mac=" MACSTR "\n",
		       now_s(), a->wearable_id, prev, anchor, cnt, a->rssi, MAC2STR(mac));
	} else {
		printf("SN t=%.1f ATTACH w=%u a=%u cnt=%u rssi=%d mac=" MACSTR "\n",
		       now_s(), a->wearable_id, anchor, cnt, a->rssi, MAC2STR(mac));
	}
}

static void on_detach(uint8_t anchor, const sn_attach_t *a)
{
	wearable_t *w = &wear[a->wearable_id];

	if (!w->valid || w->anchor != anchor || w->conn_cnt != a->conn_cnt) {
		n_stale++;
		printf("SN t=%.1f STALE DETACH w=%u a=%u cnt=%u have a=%u cnt=%u\n",
		       now_s(), a->wearable_id, anchor, a->conn_cnt, w->anchor, w->conn_cnt);
		return;
	}
	w->attached = false;
	w->t_us = esp_timer_get_time();
	printf("SN t=%.1f DETACH w=%u a=%u cnt=%u\n", now_s(), a->wearable_id, anchor, a->conn_cnt);
}

static void handle(const mesh_addr_t *from, const uint8_t *b, int n)
{
	sn_hdr_t h;

	if (n < (int)sizeof(h)) {
		n_bad++;
		return;
	}
	memcpy(&h, b, sizeof(h));
	if (h.ver != SN_PROTO_VER || (int)sizeof(h) + h.len != n) {
		n_bad++;
		ESP_LOGW(TAG, "bad frame from " MACSTR ": ver=%u len=%u size=%d",
			 MAC2STR(from->addr), h.ver, h.len, n);
		return;
	}
	if (h.dest_id != SN_ID_ROOT && h.dest_id != SN_ID_BCAST) {
		return; /* not for us (downlink isn't handled here) */
	}
	if (h.type == SN_T_HELLO) {
		/* Keepalive + health; its seq is the ESP's, not the nRF's: no dedup. */
		n_hello++;
		if (h.len == sizeof(sn_hello_t) || h.len == SN_HELLO_V1_SIZE) {
			sn_hello_t k = {0};
			char parent[24] = "?";
			static const uint8_t none[6];

			memcpy(&k, b + sizeof(h), h.len);
			if (memcmp(k.parent, none, 6) != 0) {
				uint8_t ap[6];

				/* The parent is named by its softAP BSSID; ESP-IDF derives
				 * that as the STA MAC with the last byte + 1, so - 1 gives
				 * the MAC its own HELLOs carry. */
				esp_read_mac(ap, ESP_MAC_WIFI_SOFTAP);
				if (memcmp(k.parent, ap, 6) == 0) {
					strcpy(parent, "root");
				} else {
					k.parent[5]--;
					snprintf(parent, sizeof(parent), MACSTR, MAC2STR(k.parent));
					k.parent[5]++;
				}
			}
			printf("SN t=%.1f HELLO mac=" MACSTR " a=%u layer=%u rssi=%d q=%u up=%" PRIu32
			       " uok=%u ubad=%u parent=%s\n", now_s(), MAC2STR(from->addr), h.src_id,
			       k.layer, k.parent_rssi, k.queued, k.uptime_s, k.uart_ok, k.uart_bad, parent);
			sn_voice_test_hello(h.src_id, from->addr);
			sn_calls_root_hello(h.src_id, from->addr, &k);
		}
		return;
	}
	if (h.type == SN_T_VOICE_UP || h.type == SN_T_VOICE_STATE) {
		/* Never de-duplicated: frame numbers order them. */
		sn_voice_test_rx(h.src_id, h.type, b + sizeof(h), h.len);
		sn_calls_root_rx(h.src_id, from->addr, h.type, b + sizeof(h), h.len);
		return;
	}
	if (is_dup(h.src_id, h.seq)) {
		n_dup++;
		printf("SN t=%.1f DUP src=%u seq=%u\n", now_s(), h.src_id, h.seq);
		return;
	}

	const uint8_t *p = b + sizeof(h);

	switch (h.type) {
	case SN_T_ATTACH:
	case SN_T_DETACH: {
		sn_attach_t a;

		if (h.len != sizeof(a)) {
			n_bad++;
			return;
		}
		memcpy(&a, p, sizeof(a));
		if (a.wearable_id < SN_ID_WEAR_MIN || a.wearable_id > SN_ID_WEAR_MAX) {
			n_bad++;
			return;
		}
		if (h.type == SN_T_ATTACH) {
			on_attach(h.src_id, from->addr, &a);
		} else {
			on_detach(h.src_id, &a);
		}
		break;
	}
	case SN_T_SIGHTING: {
		sn_sighting_t s = {0};

		/* 6 bytes: anchor firmware from before the flags byte (no worn info);
		 * 7: from before the battery bytes. Longer: a newer anchor; read the
		 * fields this root knows. */
		if (h.len < SN_SIGHTING_LEN_V1) {
			n_bad++;
			return;
		}
		s.batt_pct = SN_BATT_PCT_UNKNOWN;
		memcpy(&s, p, h.len < sizeof(s) ? h.len : sizeof(s));
		if (!ids_ok(h.src_id, s.wearable_id)) {
			n_bad++;
			return;
		}
		printf("SN t=%.1f SIGHT w=%u a=%u avg=%d max=%d n=%u seq=%u", now_s(),
		       s.wearable_id, h.src_id, s.rssi_avg, s.rssi_max, s.n_heard, s.event_seq);
		if (s.flags & SN_WEAR_F_TOUCH) {
			printf(" worn=%d", !!(s.flags & SN_WEAR_F_WORN));
		}
		if (s.batt_pct != SN_BATT_PCT_UNKNOWN) {
			static const char *const chg[] = {"unknown", "discharging", "charging",
							  "full", "fault"};

			printf(" batt=%u vbat=%u chg=%s", s.batt_pct, s.batt_vbat20 * 20u,
			       s.batt_state < sizeof(chg) / sizeof(chg[0]) ? chg[s.batt_state] : "unknown");
		}
		printf("\n");
		sn_loc_sighting(h.src_id, from->addr, &s, esp_timer_get_time());
		break;
	}
	case SN_T_ALERT: {
		sn_alert_t al;

		if (h.len != sizeof(al)) {
			n_bad++;
			return;
		}
		memcpy(&al, p, sizeof(al));
		if (!ids_ok(h.src_id, al.wearable_id)) {
			n_bad++;
			return;
		}
		/* Anchors from before 2026-11-05 pass the wearable's status bits
		 * along with the kind. */
		al.kind &= SN_EVT_KIND_MASK;
		printf("SN t=%.1f ALERT w=%u a=%u seq=%u kind=%s rssi=%d\n", now_s(),
		       al.wearable_id, h.src_id, al.event_seq,
		       al.kind == SN_EVT_FALL ? "FALL" : al.kind == SN_EVT_SOS ? "SOS"
		       : al.kind == SN_EVT_CANCEL ? "CANCEL" : "?",
		       al.rssi);
		sn_voice_test_alert(h.src_id, al.wearable_id, al.kind);
		sn_calls_root_alert(&al);
		sn_loc_alert(h.src_id, from->addr, al.wearable_id, al.event_seq, al.rssi,
			     esp_timer_get_time());
		break;
	}
	default:
		printf("SN t=%.1f MSG type=%u src=%u seq=%u len=%u\n",
		       now_s(), h.type, h.src_id, h.seq, h.len);
		break;
	}
}

static void rx_task(void *arg)
{
	static uint8_t buf[MESH_MTU];
	mesh_addr_t from;
	mesh_data_t d;
	int flag;

	while (1) {
		d.data = buf;
		d.size = sizeof(buf);
		if (esp_mesh_recv(&from, &d, portMAX_DELAY, &flag, NULL, 0) != ESP_OK) {
			continue;
		}
		n_rx++;
		handle(&from, buf, d.size);
	}
}

static void on_loc(enum sn_loc_change what, const struct sn_loc *loc, uint8_t prev)
{
	static const char *const name[] = {
		[SN_LOC_FOUND] = "FOUND", [SN_LOC_MOVED] = "MOVED", [SN_LOC_LOST] = "LOST",
	};

	printf("SN t=%.1f LOC %s w=%u a=%u from=%u rssi=%d mac=" MACSTR "\n", now_s(),
	       name[what], loc->wearable_id, loc->anchor_id, prev, loc->rssi_avg,
	       MAC2STR(loc->anchor_mac));
}

static void on_alert_at(const struct sn_loc_alert_at *at)
{
	sn_calls_root_alert_at(at);
	printf("SN t=%.1f ALERTAT w=%u seq=%u a=%u rssi=%d windows=%u mac=" MACSTR "\n", now_s(),
	       at->wearable_id, at->event_seq, at->anchor_id, at->rssi, at->n_windows,
	       MAC2STR(at->anchor_mac));
}

static void loc_task(void *arg)
{
	while (1) {
		vTaskDelay(pdMS_TO_TICKS(LOC_TICK_MS));
		sn_loc_tick(esp_timer_get_time());
	}
}

static void print_where(int64_t now)
{
	for (int i = SN_ID_WEAR_MIN; i <= SN_ID_WEAR_MAX; i++) {
		struct sn_loc loc;
		struct sn_loc_seen seen[SN_LOC_MAX_ANCHORS];
		char list[SN_LOC_MAX_ANCHORS * 10] = "";
		size_t len = 0;

		if (!sn_loc_get(i, &loc)) {
			continue;
		}
		size_t n = sn_loc_seen(i, now, seen, SN_LOC_MAX_ANCHORS);

		for (size_t k = 0; k < n && len < sizeof(list); k++) {
			len += snprintf(list + len, sizeof(list) - len, "%s%u:%d%s", k ? "," : "",
					seen[k].anchor_id, seen[k].rssi_avg, seen[k].usable ? "" : "x");
		}
		printf("SN t=%.1f WHERE w=%d a=%u rssi=%d age=%.0f seen=%s\n", now / 1e6, i,
		       loc.anchor_id, loc.rssi_avg, loc.last_us ? (now - loc.last_us) / 1e6 : -1.0,
		       n ? list : "-");
	}
}

static void table_task(void *arg)
{
	while (1) {
		vTaskDelay(pdMS_TO_TICKS(TABLE_EVERY_MS));

		int64_t now = esp_timer_get_time();

		for (int i = SN_ID_WEAR_MIN; i <= SN_ID_WEAR_MAX; i++) {
			wearable_t *w = &wear[i];

			if (w->valid) {
				printf("SN t=%.1f TABLE w=%d a=%u state=%s cnt=%u rssi=%d age=%.0f\n",
				       now / 1e6, i, w->anchor, w->attached ? "attached" : "detached",
				       w->conn_cnt, w->rssi, (now - w->t_us) / 1e6);
			}
		}
		print_where(now);
		printf("STAT t=%" PRIu32 "s role=ROOT anchors=%d rt=%d rx=%" PRIu32 " bad=%" PRIu32
		       " dup=%" PRIu32 " stale=%" PRIu32 " hello=%" PRIu32 "\n",
		       (uint32_t)(now / 1000000), sn_child_count, esp_mesh_get_routing_table_size(),
		       n_rx, n_bad, n_dup, n_stale, n_hello);
	}
}

void root_start(void)
{
	ESP_LOGI(TAG, "root ready: waiting for anchors");
	sn_voice_test_start(); /* before rx_task, which calls into it */
	sn_calls_root_start();
	xTaskCreate(rx_task, "root_rx", 4096, NULL, 5, NULL);
	sn_loc_init(on_loc, on_alert_at);
	xTaskCreate(table_task, "table", 3072, NULL, 2, NULL);
	xTaskCreate(loc_task, "loc", 3072, NULL, 4, NULL);
}

/* This image is the root (sn_esp.h): the core calls this once the mesh is up. */
const bool sn_image_is_root = true;

void sn_image_start(void)
{
	root_start();
}
