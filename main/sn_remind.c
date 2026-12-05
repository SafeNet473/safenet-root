/* Root reminders glue. See sn_remind.h and sn_remind_core.h. */
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_mac.h"
#include "esp_mesh.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_log.h"

#include "sdkconfig.h"
#include "sn_remind.h"

#if !defined(CONFIG_SN_REMINDERS)

void sn_remind_root_start(void) {}
int sn_remind_send(uint8_t w, uint8_t id) { (void)w; (void)id; return -ENOTSUP; }
bool sn_remind_root_line(const char *line) { (void)line; return false; }
void sn_remind_root_hello(uint8_t a, const uint8_t mac[6]) { (void)a; (void)mac; }
void sn_remind_root_sighting(uint8_t a, const sn_sighting_t *s) { (void)a; (void)s; }

#else

#include "sn_remind_core.h"

static const char *TAG = "remind";

struct item {
	uint8_t mac[6];
	sn_cmd_remind_t c;
};

static QueueHandle_t q;
static SemaphoreHandle_t lock;
static uint16_t hdr_seq;

static double now_s(void)
{
	return esp_timer_get_time() / 1e6;
}

/* Under lock: only queues, the task does the blocking send. */
static void op_send(const uint8_t mac[6], const sn_cmd_remind_t *c)
{
	struct item it = {.c = *c};

	memcpy(it.mac, mac, 6);
	if (xQueueSend(q, &it, 0) != pdTRUE) {
		ESP_LOGW(TAG, "queue full, dropped w=%u seq=%u", c->wearable_id, c->seq);
	}
}

static void op_sent(uint8_t w, uint8_t id, uint8_t seq, unsigned n)
{
	printf("SN t=%.1f REMIND w=%u id=%u seq=%u sent\n", now_s(), w, id, seq);
	ESP_LOGI(TAG, "w=%u seq=%u to %u anchor(s)", w, seq, n);
}

static void op_acked(uint8_t w, uint8_t seq, uint8_t a)
{
	printf("SN t=%.1f REMINDACK w=%u seq=%u a=%u\n", now_s(), w, seq, a);
}

static void op_failed(uint8_t w, uint8_t seq)
{
	printf("SN t=%.1f REMINDFAIL w=%u seq=%u\n", now_s(), w, seq);
}

static const struct sn_remind_ops ops = {
	.send = op_send, .sent = op_sent, .acked = op_acked, .failed = op_failed,
};

/* SN_T_CMD must arrive: MESH_TOS_P2P, which blocks, so in its own task. Also
 * runs the timeouts about once a second. */
static void remind_task(void *arg)
{
	struct item it;
	int64_t next_tick = esp_timer_get_time();

	while (1) {
		if (xQueueReceive(q, &it, pdMS_TO_TICKS(250)) == pdTRUE) {
			struct __attribute__((packed)) {
				sn_hdr_t h;
				sn_cmd_remind_t c;
			} m = {
				.h = {
					.ver = SN_PROTO_VER, .src_id = SN_ID_ROOT,
					.dest_id = it.c.wearable_id, .type = SN_T_CMD,
					.seq = hdr_seq++, .len = sizeof(sn_cmd_remind_t),
				},
				.c = it.c,
			};
			mesh_addr_t to;
			mesh_data_t d = {
				.data = (uint8_t *)&m, .size = sizeof(m),
				.proto = MESH_PROTO_BIN, .tos = MESH_TOS_P2P,
			};

			memcpy(to.addr, it.mac, 6);
			if (esp_mesh_send(&to, &d, MESH_DATA_P2P, NULL, 0) != ESP_OK) {
				ESP_LOGW(TAG, "send to " MACSTR " failed", MAC2STR(it.mac));
			}
		}
		int64_t now = esp_timer_get_time();

		if (now >= next_tick) {
			next_tick = now + 1000000LL;
			xSemaphoreTake(lock, portMAX_DELAY);
			sn_remind_tick(now);
			xSemaphoreGive(lock);
		}
	}
}

void sn_remind_root_start(void)
{
	q = xQueueCreate(16, sizeof(struct item));
	lock = xSemaphoreCreateMutex();
	/* Random start: a rebooted root must not reuse the seq a wearable acked. */
	sn_remind_init(&ops, (uint8_t)esp_random());
	xTaskCreate(remind_task, "remind", 3072, NULL, 5, NULL);
}

int sn_remind_send(uint8_t w, uint8_t id)
{
	if (!lock) {
		return -EAGAIN;
	}
	xSemaphoreTake(lock, portMAX_DELAY);
	int seq = sn_remind_send_at(w, id, esp_timer_get_time());
	xSemaphoreGive(lock);

	if (seq < 0) {
		printf("SN t=%.1f REMIND w=%u id=%u bad\n", now_s(), w, id);
	}
	return seq;
}

bool sn_remind_root_line(const char *line)
{
	unsigned w, id;
	char extra;

	if (strncmp(line, "remind", 6) != 0) {
		return false;
	}
	if (sscanf(line, "remind %u %u %c", &w, &id, &extra) != 2 || w > 255 || id > 255) {
		printf("SN t=%.1f REMIND bad line\n", now_s());
		return true;
	}
	(void)sn_remind_send((uint8_t)w, (uint8_t)id);
	return true;
}

void sn_remind_root_hello(uint8_t a, const uint8_t mac[6])
{
	if (!lock) {
		return;
	}
	xSemaphoreTake(lock, portMAX_DELAY);
	sn_remind_anchor(a, mac, esp_timer_get_time());
	xSemaphoreGive(lock);
}

void sn_remind_root_sighting(uint8_t a, const sn_sighting_t *s)
{
	if (!lock || s->remind_ack == 0) {
		return;
	}
	xSemaphoreTake(lock, portMAX_DELAY);
	sn_remind_sighting(a, s->wearable_id, s->remind_ack);
	xSemaphoreGive(lock);
}

#endif /* CONFIG_SN_REMINDERS */
