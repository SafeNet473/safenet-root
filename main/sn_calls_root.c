/* Root glue for sn_calls: mesh and Pi link ops, its 10 ms tick, console lines.
 *   SN t=<s> CALL <GRACE|LIVE|REPAIRING|ENDED|CANCELLED|NO_CALL|NO_VOICE> w=<id>
 *              a=<anchor> stream=<id> kind=<FALL|SOS> reason=<n>
 *   NO_VOICE: the grace ended with every link too weak for voice; the call is
 *   over, the alert stands. The wearable is told with reminder id 16.
 *   SN t=<s> CALLSTAT stream=<id> w=<id> a=<anchor> live=<0|1> vstate=<n>
 *              probe_rx=<n> probe_lost=<n> audio=<n> pi_rx=<n> pi_gaps=<n> tried=<n>
 *   SN t=<s> REMOTE <call|end> w=<id> <ok|busy|none>
 *
 * Console input (test only, for walk tests): "call <id>" calls a wearable that
 * raised no alert, "end <id>" ends its call. The dashboard sends them. */
#include "sn_prov_esp.h"
#include "sdkconfig.h"
#include "sn_calls_root.h"

#if !defined(CONFIG_SN_CALLS)

void sn_calls_root_start(void) {}
void sn_calls_root_alert(const sn_alert_t *al) {}
void sn_calls_root_alert_at(const struct sn_loc_alert_at *at) {}
void sn_calls_root_hello(uint8_t a, const uint8_t mac[6], const sn_hello_t *h) {}
void sn_calls_root_rx(uint8_t a, const uint8_t mac[6], uint8_t type, const uint8_t *p, size_t n) {}

#else

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_mac.h"
#include "esp_mesh.h"
#ifdef CONFIG_SN_REMINDERS
#include "sn_remind.h" /* sn_remind_send(wearable_id, reminder_id) */
#endif
#include "esp_timer.h"
#include "esp_log.h"
#include "driver/uart.h"

#include "sn_calls.h"
#include "sn_pi_link.h"

/* The reminder id that tells a wearable "no voice line" (contract 2026-12-05). */
#define NO_VOICE_REMIND_ID 16

static const char *TAG = "calls";

struct rel_item {
	uint8_t mac[6];
	uint8_t len;
	uint8_t body[sizeof(sn_hdr_t) + 16];
};

static QueueHandle_t rel_q;
static uint16_t seq;

static double now_s(void)
{
	return esp_timer_get_time() / 1e6;
}

static size_t body(uint8_t *out, uint8_t w, uint8_t type, const void *p, size_t n)
{
	sn_hdr_t h = {
		.ver = SN_PROTO_VER, .src_id = SN_ID_ROOT, .dest_id = w,
		.type = type, .seq = seq++, .len = n,
	};

	memcpy(out, &h, sizeof(h));
	memcpy(out + sizeof(h), p, n);
	return sizeof(h) + n;
}

/* OPEN and CLOSE must arrive: MESH_TOS_P2P, which blocks, so in its own task. */
static void queue_reliable(const uint8_t mac[6], uint8_t w, uint8_t type, const void *p, size_t n)
{
	struct rel_item it;

	memcpy(it.mac, mac, 6);
	it.len = body(it.body, w, type, p, n);
	if (xQueueSend(rel_q, &it, 0) != pdTRUE) {
		ESP_LOGW(TAG, "reliable queue full, dropped type %u", type);
	}
}

static void rel_task(void *arg)
{
	struct rel_item it;

	while (1) {
		xQueueReceive(rel_q, &it, portMAX_DELAY);

		mesh_addr_t to;
		mesh_data_t d = {
			.data = it.body, .size = it.len, .proto = MESH_PROTO_BIN, .tos = MESH_TOS_P2P,
		};

		memcpy(to.addr, it.mac, 6);
		if (esp_mesh_send(&to, &d, MESH_DATA_P2P, NULL, 0) != ESP_OK) {
			ESP_LOGW(TAG, "reliable send to " MACSTR " failed", MAC2STR(it.mac));
		}
	}
}

static void op_open(const uint8_t mac[6], uint8_t w, const sn_voice_open_t *o)
{
	printf("SN t=%.1f CALLOPEN w=%u stream=%u mac=" MACSTR "\n", now_s(), w, o->stream_id,
	       MAC2STR(mac));
	queue_reliable(mac, w, SN_T_VOICE_OPEN, o, sizeof(*o));
}

static void op_close(const uint8_t mac[6], uint8_t w, uint8_t stream, uint8_t reason)
{
	const sn_voice_close_t c = {.stream_id = stream, .reason = reason};

	printf("SN t=%.1f CALLCLOSE w=%u stream=%u reason=%u mac=" MACSTR "\n", now_s(), w, stream,
	       reason, MAC2STR(mac));
	queue_reliable(mac, w, SN_T_VOICE_CLOSE, &c, sizeof(c));
}

static void op_down(const uint8_t mac[6], uint8_t w, const uint8_t *p, size_t n)
{
	static uint8_t b[sizeof(sn_hdr_t) + 255];
	mesh_addr_t to;
	mesh_data_t d = {.data = b, .proto = MESH_PROTO_BIN, .tos = MESH_TOS_DEF};

	d.size = body(b, w, SN_T_VOICE_DATA, p, n);
	memcpy(to.addr, mac, 6);
	(void)esp_mesh_send(&to, &d, MESH_DATA_P2P | MESH_DATA_NONBLOCK, NULL, 0);
}

static void op_up(uint8_t w, const uint8_t *p, size_t n)
{
	(void)sn_pi_link_send(SN_T_VOICE_UP, w, p, n);
}

static void op_event(const sn_call_event_t *e)
{
	static const char *const ph[] = {"?", "GRACE", "LIVE", "REPAIRING", "ENDED", "CANCELLED",
					 "NO_CALL", "NO_VOICE"};

	printf("SN t=%.1f CALL %s w=%u a=%u stream=%u kind=%s reason=%u\n", now_s(),
	       e->phase < sizeof(ph) / sizeof(ph[0]) ? ph[e->phase] : "?", e->wearable_id, e->anchor_id,
	       e->stream_id, e->kind == SN_EVT_FALL ? "FALL" : e->kind == SN_EVT_SOS ? "SOS" : "?",
	       e->reason);
	(void)sn_pi_link_send(SN_T_CALL_EVENT, e->wearable_id, e, sizeof(*e));
	if (e->phase == SN_CALL_PH_NO_VOICE) {
		/* HOOK (reminders branch): tell the wearable no call is coming, so it
		 * plays its NO_VOICE clip ("Help has been told, but I can't connect a
		 * call here..."). Reminder id 16 = NO_VOICE (contract 2026-12-05). */
#ifdef CONFIG_SN_REMINDERS
		sn_remind_send(e->wearable_id, NO_VOICE_REMIND_ID);
#endif
	}
}

static const struct sn_calls_ops ops = {
	.open = op_open, .close = op_close, .down = op_down, .up = op_up, .event = op_event,
};

static void from_pi(const sn_hdr_t *h, const uint8_t *p, size_t n)
{
	if (h->type == SN_T_VOICE_DATA) {
		sn_calls_pi_data(p, n, esp_timer_get_time());
	} else if (h->type == SN_T_VOICE_CLOSE && n == sizeof(sn_voice_close_t)) {
		sn_voice_close_t c;

		memcpy(&c, p, sizeof(c));
		sn_calls_pi_close(c.stream_id, esp_timer_get_time());
	}
}

static void tick_task(void *arg)
{
	TickType_t wake = xTaskGetTickCount();
	int64_t next_stat = esp_timer_get_time() + 5000000LL;

	while (1) {
		vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));

		int64_t now = esp_timer_get_time();

		sn_calls_tick(now);
		if (now >= next_stat) {
			struct sn_calls_status st[SN_CALLS_MAX];
			size_t n = sn_calls_status(st, SN_CALLS_MAX);
			uint32_t prx, pbad, pdrop;

			next_stat += 5000000LL;
			for (size_t i = 0; i < n; i++) {
				printf("SN t=%.1f CALLSTAT stream=%u w=%u a=%u live=%u vstate=%u "
				       "probe_rx=%lu probe_lost=%lu audio=%lu pi_rx=%lu pi_gaps=%lu "
				       "wear_rx=%u wear_miss=%u tried=%u\n", now / 1e6, st[i].stream_id,
				       st[i].wearable_id, st[i].anchor_id, st[i].live, st[i].vstate,
				       (unsigned long)st[i].probe_rx, (unsigned long)st[i].probe_lost,
				       (unsigned long)st[i].up_audio, (unsigned long)st[i].pi_rx,
				       (unsigned long)st[i].pi_gaps, st[i].wear_rx, st[i].wear_miss,
				       st[i].n_tried);
			}
			if (n) {
				sn_pi_link_stats(&prx, &pbad, &pdrop);
				printf("SN t=%.1f PIUART rx=%lu bad=%lu tx_drop=%lu\n", now / 1e6,
				       (unsigned long)prx, (unsigned long)pbad, (unsigned long)pdrop);
			}
		}
	}
}

#if CONFIG_ESP_CONSOLE_UART_NUM == 0
/* One console line: "call <id>" or "end <id>". */
static void console_line(const char *line)
{
	char cmd[8];
	unsigned w;

	if (sn_prov_esp_line(line)) {
		return; /* "SN ..." provisioning command from the totem */
	}
#ifdef CONFIG_SN_REMINDERS
	if (sn_remind_root_line(line)) {
		return; /* "remind <wid> <id>" (sn_remind.h) */
	}
#endif
	if (sscanf(line, "%7s %u", cmd, &w) != 2 || w > 255) {
		return;
	}
	int64_t now = esp_timer_get_time();

	if (strcmp(cmd, "call") == 0) {
		printf("SN t=%.1f REMOTE call w=%u %s\n", now / 1e6, w,
		       sn_calls_remote_call(w, now) ? "ok" : "busy");
	} else if (strcmp(cmd, "end") == 0) {
		printf("SN t=%.1f REMOTE end w=%u %s\n", now / 1e6, w,
		       sn_calls_remote_end(w, now) ? "ok" : "none");
	}
}

#if CONFIG_SN_PI_LINK_CONSOLE
/* The Pi link owns UART0 and hands us its text lines. */
static void console_start(void)
{
	sn_pi_link_set_line_cb(console_line);
}
#else
/* Reads the console UART's RX. Output keeps going through the console as before. */
static void console_task(void *arg)
{
	char line[32];
	size_t n = 0;

	(void)arg;
	while (1) {
		uint8_t ch;

		if (uart_read_bytes(UART_NUM_0, &ch, 1, portMAX_DELAY) != 1) {
			continue;
		}
		if (ch == '\r' || ch == '\n') {
			line[n] = '\0';
			if (n) {
				console_line(line);
			}
			n = 0;
		} else if (n < sizeof(line) - 1) {
			line[n++] = (char)ch;
		}
	}
}

static void console_start(void)
{
	if (uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0) != ESP_OK) {
		ESP_LOGW(TAG, "console input off: UART0 driver install failed");
		return;
	}
	xTaskCreate(console_task, "calls_console", 3072, NULL, 3, NULL);
}
#endif
#else
static void console_start(void) {}
#endif

void sn_calls_root_start(void)
{
	rel_q = xQueueCreate(8, sizeof(struct rel_item));
	sn_calls_init(&ops);
	console_start(); /* before the link: in console mode it sets the line callback */
	sn_pi_link_start(from_pi);
	xTaskCreate(rel_task, "calls_rel", 4096, NULL, 6, NULL);
	xTaskCreate(tick_task, "calls_tick", 4096, NULL, 7, NULL);
	ESP_LOGI(TAG, "call manager ready: %d calls at most", SN_CALLS_MAX);
}

void sn_calls_root_alert(const sn_alert_t *al)
{
	sn_calls_alert(al->wearable_id, al->event_seq, al->kind, esp_timer_get_time());
}

void sn_calls_root_alert_at(const struct sn_loc_alert_at *at)
{
	sn_calls_alert_at(at, esp_timer_get_time());
}

void sn_calls_root_hello(uint8_t a, const uint8_t mac[6], const sn_hello_t *h)
{
	sn_calls_hello(a, mac, h, esp_timer_get_time());
}

void sn_calls_root_rx(uint8_t a, const uint8_t mac[6], uint8_t type, const uint8_t *p, size_t n)
{
	int64_t now = esp_timer_get_time();

	if (type == SN_T_VOICE_UP) {
		sn_calls_voice_up(a, p, n, now);
	} else if (type == SN_T_VOICE_STATE && n == sizeof(sn_voice_state_t)) {
		sn_voice_state_t st;

		memcpy(&st, p, sizeof(st));
		sn_calls_voice_state(a, mac, &st, now);
	}
}

#endif /* CONFIG_SN_CALLS */
