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
 *   SN t=<s> ALERT  w=<id> a=<anchor> seq=<event_seq> kind=FALL|SOS|? rssi=<dBm>
 *            (one per relaying anchor; the viewer de-duplicates on w + seq)
 *   SN t=<s> STALE  <type> w=<id> a=<anchor> cnt=<n> have a=<anchor> cnt=<n>
 *   SN t=<s> DUP    src=<id> seq=<n>
 *   SN t=<s> TABLE  w=<id> a=<anchor> state=attached|detached age=<s>
 *   SN t=<s> HELLO  mac=<anchor ESP> a=<id> layer=<n> rssi=<dBm> q=<n> up=<s> uok= ubad=
 */
#include <stdio.h>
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

static const char *TAG = "root";

/* Mesh retransmissions and repeated broadcasts arrive within a few seconds;
 * a rebooted sender restarting at seq 0 must not be mistaken for them. */
#define DUP_SLOTS      8
#define DUP_WINDOW_MS  5000
#define TABLE_EVERY_MS 10000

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
		if (h.len == sizeof(sn_hello_t)) {
			sn_hello_t k;

			memcpy(&k, b + sizeof(h), sizeof(k));
			printf("SN t=%.1f HELLO mac=" MACSTR " a=%u layer=%u rssi=%d q=%u up=%" PRIu32
			       " uok=%u ubad=%u\n", now_s(), MAC2STR(from->addr), h.src_id, k.layer,
			       k.parent_rssi, k.queued, k.uptime_s, k.uart_ok, k.uart_bad);
		}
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
	case SN_T_ALERT: {
		sn_alert_t al;

		if (h.len != sizeof(al)) {
			n_bad++;
			return;
		}
		memcpy(&al, p, sizeof(al));
		printf("SN t=%.1f ALERT w=%u a=%u seq=%u kind=%s rssi=%d\n", now_s(),
		       al.wearable_id, h.src_id, al.event_seq,
		       al.kind == SN_EVT_FALL ? "FALL" : al.kind == SN_EVT_SOS ? "SOS" : "?",
		       al.rssi);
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
		printf("STAT t=%" PRIu32 "s role=ROOT anchors=%d rt=%d rx=%" PRIu32 " bad=%" PRIu32
		       " dup=%" PRIu32 " stale=%" PRIu32 " hello=%" PRIu32 "\n",
		       (uint32_t)(now / 1000000), sn_child_count, esp_mesh_get_routing_table_size(),
		       n_rx, n_bad, n_dup, n_stale, n_hello);
	}
}

void root_start(void)
{
	ESP_LOGI(TAG, "root ready: waiting for anchors");
	xTaskCreate(rx_task, "root_rx", 4096, NULL, 5, NULL);
	xTaskCreate(table_task, "table", 3072, NULL, 2, NULL);
}
