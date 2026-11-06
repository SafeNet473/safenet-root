/* Root voice path test: see sn_voice_test.h. */
#include "sdkconfig.h"
#include "sn_voice_test.h"

#if !defined(CONFIG_SN_VOICE_TEST)

void sn_voice_test_start(void) {}
void sn_voice_test_hello(uint8_t anchor_id, const uint8_t mac[6]) {}
void sn_voice_test_alert(uint8_t anchor_id, uint8_t wearable_id, uint8_t kind) {}
void sn_voice_test_rx(uint8_t anchor_id, uint8_t type, const uint8_t *payload, size_t n) {}

#else

#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_mesh.h"
#include "esp_timer.h"
#include "esp_log.h"

#include "safenet_proto.h"
#include "sn_pi_link.h"

static const char *TAG = "vtest";

#define SN_VOICE_TEST_STREAMS 2
#define TEST_WEARABLE   CONFIG_SN_VOICE_TEST_WEARABLE
#define FRAME_US        10000
#define REPORT_MS       5000
#define REOPEN_MS       5000
#define ARM_MS          60000
#define BUCKET_MS       5
#define BUCKETS         100 /* the last one holds everything from 495 ms up */
#define DOWN_BATCH      CONFIG_SN_VOICE_TEST_DOWN_BATCH
#define PI_FRESH_US     200000 /* Pi frames this recent replace the probes */
#define PI_QUEUE        12
#define PI_PREBUFFER    4 /* frames held before playing: the Pi's pacing jitters */

struct stream {
	bool used;
	bool open_sent;
	uint8_t anchor_id;
	uint8_t mac[6];
	uint8_t state;
	int64_t last_state_us, armed_until_us;
	bool close_req;
	uint16_t tx_counter;
	bool rx_started;
	uint32_t rx_session;
	uint16_t rx_next;
	uint16_t wear_rx, wear_miss;
	uint32_t sent, rx, audio, lost, send_err;
	bool live_told;
	int64_t pi_last_us;
	uint8_t pi_n;
	bool pi_playing;
	uint32_t pi_gaps;
	uint8_t pi_frames[PI_QUEUE][SN_VOICE_FRAME_OCTETS];
	uint32_t pi_rx, pi_drop;
	uint32_t rtt_n, rtt_sum_us, rtt_max_us;
	uint32_t hist[BUCKETS];
};

static struct stream streams[SN_VOICE_TEST_STREAMS];
static SemaphoreHandle_t mu;

static esp_err_t send_to(const struct stream *s, uint8_t type, const void *payload, size_t n,
			 bool reliable)
{
	static uint16_t seq;
	static uint8_t body[sizeof(sn_hdr_t) + 255];
	sn_hdr_t h = {
		.ver = SN_PROTO_VER, .src_id = SN_ID_ROOT, .dest_id = TEST_WEARABLE,
		.type = type, .seq = seq++, .len = n,
	};
	mesh_addr_t to;

	memcpy(body, &h, sizeof(h));
	memcpy(body + sizeof(h), payload, n);
	memcpy(to.addr, s->mac, 6);

	mesh_data_t d = {
		.data = body, .size = sizeof(h) + n, .proto = MESH_PROTO_BIN,
		.tos = reliable ? MESH_TOS_P2P : MESH_TOS_DEF,
	};

	return esp_mesh_send(&to, &d, MESH_DATA_P2P | (reliable ? 0 : MESH_DATA_NONBLOCK), NULL, 0);
}

static struct stream *find(uint8_t anchor_id)
{
	for (int i = 0; i < SN_VOICE_TEST_STREAMS; i++) {
		if (streams[i].used && streams[i].anchor_id == anchor_id) {
			return &streams[i];
		}
	}
	return NULL;
}

static void send_open(struct stream *s, int idx)
{
	const sn_voice_open_t o = {
		.stream_id = idx + 1,
		.codec = SN_VOICE_CODEC_LC3,
		.sample_rate_hz = 16000,
		.frame_us = FRAME_US,
		.octets = SN_VOICE_FRAME_OCTETS,
		.prebuffer = 3, /* 30 ms: frames come in pairs every 20 ms, plus mesh jitter */
		.dirs = SN_VOICE_DIR_DOWN | SN_VOICE_DIR_UP,
		.up_batch = CONFIG_SN_VOICE_TEST_UP_BATCH,
	};

	if (send_to(s, SN_T_VOICE_OPEN, &o, sizeof(o), true) == ESP_OK) {
		s->open_sent = true;
		s->last_state_us = esp_timer_get_time();
		s->rx_started = false;
		printf("SN t=%.1f VTEST open a=%u\n", esp_timer_get_time() / 1e6, s->anchor_id);
	}
}

static void send_frames(struct stream *s, int idx)
{
	static uint8_t p[sizeof(sn_voice_data_t) + DOWN_BATCH * SN_VOICE_FRAME_OCTETS];
	sn_voice_data_t d = {
		.stream_id = idx + 1, .n_frames = DOWN_BATCH,
		.frame_len = SN_VOICE_FRAME_OCTETS, .first_frame = s->tx_counter,
	};
	uint32_t now = (uint32_t)esp_timer_get_time();

	memset(p, 0, sizeof(p));
	memcpy(p, &d, sizeof(d));
	xSemaphoreTake(mu, portMAX_DELAY);
	bool pi = esp_timer_get_time() - s->pi_last_us < PI_FRESH_US;

	for (int i = 0; i < DOWN_BATCH; i++) {
		uint8_t *f = p + sizeof(d) + i * SN_VOICE_FRAME_OCTETS;

		if (pi) {
			/* The Pi's audio, renumbered to this stream: the anchor buffers
			 * by frame number. Start once PI_PREBUFFER frames wait; an empty
			 * queue then means a silent slot and a new prebuffer. */
			if (!s->pi_playing && s->pi_n >= PI_PREBUFFER) {
				s->pi_playing = true;
			}
			if (s->pi_playing && s->pi_n == 0) {
				s->pi_playing = false;
				s->pi_gaps++;
			}
			if (s->pi_playing) {
				memcpy(f, s->pi_frames[0], SN_VOICE_FRAME_OCTETS);
				memmove(s->pi_frames[0], s->pi_frames[1],
					(size_t)(--s->pi_n) * SN_VOICE_FRAME_OCTETS);
			}
			s->tx_counter++;
			continue;
		}

		sn_voice_probe_t probe = {
			.session = SN_VOICE_SESSION_PROBE,
			.counter = s->tx_counter++,
		};

		memcpy(f, &probe, sizeof(probe));
		memcpy(f + sizeof(probe), &now, sizeof(now)); /* echoed back for the RTT */
	}
	if (send_to(s, SN_T_VOICE_DATA, p, sizeof(p), false) == ESP_OK) {
		s->sent += DOWN_BATCH;
	} else {
		s->send_err++;
	}
	xSemaphoreGive(mu);
}

static void report(struct stream *s)
{
	uint32_t count = 0, p99 = 0, target = s->rtt_n - s->rtt_n / 100;

	for (int b = 0; b < BUCKETS && s->rtt_n; b++) {
		count += s->hist[b];
		if (count >= target) {
			p99 = (b + 1) * BUCKET_MS;
			break;
		}
	}
	printf("SN t=%.1f VTEST a=%u state=%u sent=%" PRIu32 " rx=%" PRIu32 " lost=%" PRIu32
	       " audio=%" PRIu32 " send_err=%" PRIu32 " wear_rx=%u wear_miss=%u"
	       " pi_rx=%" PRIu32 " pi_drop=%" PRIu32 " pi_gaps=%" PRIu32
	       " rtt avg=%.1f p99=%" PRIu32 " max=%.1f\n",
	       esp_timer_get_time() / 1e6, s->anchor_id, s->state, s->sent, s->rx, s->lost,
	       s->audio, s->send_err, s->wear_rx, s->wear_miss, s->pi_rx, s->pi_drop, s->pi_gaps,
	       s->rtt_n ? s->rtt_sum_us / 1000.0 / s->rtt_n : 0.0, p99, s->rtt_max_us / 1000.0);
	uint32_t prx, pbad, pdrop;

	sn_pi_link_stats(&prx, &pbad, &pdrop);
	printf("SN t=%.1f VTEST pi_uart rx=%" PRIu32 " bad=%" PRIu32 " tx_drop=%" PRIu32 "\n",
	       esp_timer_get_time() / 1e6, prx, pbad, pdrop);
	s->rtt_n = s->rtt_sum_us = s->rtt_max_us = 0;
	memset(s->hist, 0, sizeof(s->hist));
}

static void test_task(void *arg)
{
	const TickType_t period = pdMS_TO_TICKS(DOWN_BATCH * FRAME_US / 1000);
	TickType_t wake = xTaskGetTickCount();
	int64_t next_report = esp_timer_get_time() + REPORT_MS * 1000LL;

	while (1) {
		vTaskDelayUntil(&wake, period);

		int64_t now = esp_timer_get_time();

		for (int i = 0; i < SN_VOICE_TEST_STREAMS; i++) {
			struct stream *s = &streams[i];

			if (!s->used) {
				continue;
			}
			if (s->close_req) {
				const sn_voice_close_t c = {.stream_id = i + 1,
							    .reason = SN_VOICE_R_CANCELLED};

				s->close_req = false;
				s->open_sent = false;
				send_to(s, SN_T_VOICE_CLOSE, &c, sizeof(c), true);
				printf("SN t=%.1f VTEST close a=%u (cancelled)\n", now / 1e6,
				       s->anchor_id);
				continue;
			}
			if (s->state == SN_VOICE_STREAMING &&
			    now - s->last_state_us < REOPEN_MS * 1000LL) {
				s->armed_until_us = now + ARM_MS * 1000LL;
			}
			if (now >= s->armed_until_us) {
				continue;
			}
			/* Silence also means a rebooted nRF that forgot the stream;
			 * a repeat VOICE_OPEN does nothing to a stream still open. */
			if (!s->open_sent || now - s->last_state_us > REOPEN_MS * 1000LL) {
				send_open(s, i);
			} else if (s->state == SN_VOICE_STREAMING) {
				send_frames(s, i);
			}
		}
		if (now >= next_report) {
			next_report += REPORT_MS * 1000LL;
			xSemaphoreTake(mu, portMAX_DELAY);
			for (int i = 0; i < SN_VOICE_TEST_STREAMS; i++) {
				if (streams[i].used) {
					report(&streams[i]);
				}
			}
			xSemaphoreGive(mu);
		}
	}
}

/* Pi -> root: VOICE_DATA frames for stream_id, queued for send_frames(). */
static void from_pi(const sn_hdr_t *h, const uint8_t *payload, size_t n)
{
	sn_voice_data_t d;

	if (h->type != SN_T_VOICE_DATA || n < sizeof(d)) {
		return;
	}
	memcpy(&d, payload, sizeof(d));
	if (d.frame_len != SN_VOICE_FRAME_OCTETS || d.stream_id < 1 ||
	    d.stream_id > SN_VOICE_TEST_STREAMS ||
	    sizeof(d) + (size_t)d.n_frames * d.frame_len != n) {
		return;
	}
	xSemaphoreTake(mu, portMAX_DELAY);

	struct stream *s = &streams[d.stream_id - 1];

	for (int i = 0; i < d.n_frames; i++) {
		if (s->pi_n == PI_QUEUE) {
			/* The Pi runs ahead: drop the oldest to keep the delay down. */
			memmove(s->pi_frames[0], s->pi_frames[1],
				(PI_QUEUE - 1) * SN_VOICE_FRAME_OCTETS);
			s->pi_n--;
			s->pi_drop++;
		}
		memcpy(s->pi_frames[s->pi_n++], payload + sizeof(d) + (size_t)i * d.frame_len,
		       d.frame_len);
		s->pi_rx++;
	}
	s->pi_last_us = esp_timer_get_time();
	xSemaphoreGive(mu);
}

void sn_voice_test_start(void)
{
	mu = xSemaphoreCreateMutex();
	sn_pi_link_start(from_pi);
	xTaskCreate(test_task, "vtest", 4096, NULL, 7, NULL);
	ESP_LOGW(TAG, "voice path test build: batch down %d up %d", DOWN_BATCH,
		 CONFIG_SN_VOICE_TEST_UP_BATCH);
}

void sn_voice_test_hello(uint8_t anchor_id, const uint8_t mac[6])
{
	if (anchor_id < SN_ID_ANCHOR_MIN || anchor_id > SN_ID_ANCHOR_MAX) {
		return;
	}
	xSemaphoreTake(mu, portMAX_DELAY);
	if (!find(anchor_id)) {
		for (int i = 0; i < SN_VOICE_TEST_STREAMS; i++) {
			if (!streams[i].used) {
				memset(&streams[i], 0, sizeof(streams[i]));
				streams[i].anchor_id = anchor_id;
				memcpy(streams[i].mac, mac, 6);
				streams[i].used = true;
#if defined(CONFIG_SN_VOICE_TEST_OPEN_ON_HELLO)
				streams[i].armed_until_us = INT64_MAX;
#endif
				break;
			}
		}
	}
	xSemaphoreGive(mu);
}

void sn_voice_test_alert(uint8_t anchor_id, uint8_t wearable_id, uint8_t kind)
{
	if (wearable_id != TEST_WEARABLE) {
		return; /* someone else's board */
	}
	xSemaphoreTake(mu, portMAX_DELAY);

	struct stream *s = find(anchor_id);

	if (s && (kind == SN_EVT_FALL || kind == SN_EVT_SOS)) {
		s->armed_until_us = esp_timer_get_time() + ARM_MS * 1000LL;
		s->open_sent = false; /* open now */
		s->state = SN_VOICE_IDLE;
		printf("SN t=%.1f VTEST armed a=%u by %s\n", esp_timer_get_time() / 1e6, anchor_id,
		       kind == SN_EVT_SOS ? "SOS" : "FALL");
	} else if (s && kind == SN_EVT_CANCEL) {
		s->armed_until_us = 0;
		s->close_req = true;
	}
	xSemaphoreGive(mu);
}

static void on_up(struct stream *s, const uint8_t *payload, size_t n)
{
	sn_voice_data_t d;

	if (n < sizeof(d)) {
		return;
	}
	memcpy(&d, payload, sizeof(d));
	if (sizeof(d) + (size_t)d.n_frames * d.frame_len != n ||
	    d.frame_len < sizeof(sn_voice_probe_t) + sizeof(uint32_t)) {
		return;
	}

	uint32_t now = (uint32_t)esp_timer_get_time();

	for (int i = 0; i < d.n_frames; i++) {
		const uint8_t *f = payload + sizeof(d) + (size_t)i * d.frame_len;
		sn_voice_probe_t probe;
		uint32_t stamp;

		memcpy(&probe, f, sizeof(probe));
		memcpy(&stamp, f + sizeof(probe), sizeof(stamp));
		/* Probe or audio, the counter sits at the same place. */
		if (s->rx_started && probe.session != s->rx_session) {
			s->rx_started = false; /* went live, or a new session */
		}
		s->rx_session = probe.session;
		if (s->rx_started) {
			int16_t gap = (int16_t)(probe.counter - s->rx_next);

			if (gap < 0) {
				continue; /* late, already counted as lost */
			}
			s->lost += gap;
		}
		s->rx_started = true;
		s->rx_next = probe.counter + 1;
		if (probe.session != SN_VOICE_SESSION_PROBE) {
			s->audio++;
			if (!s->live_told) {
				const sn_call_event_t e = {
					.stream_id = (uint8_t)(s - streams) + 1,
					.wearable_id = TEST_WEARABLE, .anchor_id = s->anchor_id,
					.kind = SN_EVT_SOS, .phase = SN_CALL_PH_LIVE,
				};

				s->live_told = true;
				sn_pi_link_send(SN_T_CALL_EVENT, TEST_WEARABLE, &e, sizeof(e));
				printf("SN t=%.1f VTEST live a=%u: audio to the Pi\n",
				       esp_timer_get_time() / 1e6, s->anchor_id);
			}

			uint8_t one[sizeof(sn_voice_data_t) + SN_VOICE_FRAME_OCTETS];
			sn_voice_data_t od = {
				.stream_id = (uint8_t)(s - streams) + 1, .n_frames = 1,
				.frame_len = d.frame_len, .first_frame = d.first_frame + i,
			};

			if (d.frame_len == SN_VOICE_FRAME_OCTETS) {
				memcpy(one, &od, sizeof(od));
				memcpy(one + sizeof(od), f, d.frame_len);
				sn_pi_link_send(SN_T_VOICE_UP, TEST_WEARABLE, one, sizeof(one));
			}
			continue;
		}
		s->rx++;
		if (stamp == 0) {
			/* From a wearable, not an echo: it reports what it received. */
			s->wear_rx = probe.rx_ok;
			s->wear_miss = probe.rx_missing;
			continue;
		}

		uint32_t rtt = now - stamp;
		uint32_t b = rtt / 1000 / BUCKET_MS;

		s->hist[b < BUCKETS ? b : BUCKETS - 1]++;
		s->rtt_n++;
		s->rtt_sum_us += rtt;
		if (rtt > s->rtt_max_us) {
			s->rtt_max_us = rtt;
		}
	}
}

void sn_voice_test_rx(uint8_t anchor_id, uint8_t type, const uint8_t *payload, size_t n)
{
	xSemaphoreTake(mu, portMAX_DELAY);

	struct stream *s = find(anchor_id);

	if (s && type == SN_T_VOICE_UP) {
		on_up(s, payload, n);
	} else if (s && type == SN_T_VOICE_STATE && n == sizeof(sn_voice_state_t)) {
		sn_voice_state_t st;

		memcpy(&st, payload, sizeof(st));
		static int64_t last_print;

		if (esp_timer_get_time() - last_print > 5000000LL) {
			last_print = esp_timer_get_time();
			printf("SN t=%.1f VTEST anchor a=%u sent=%u late=%u under=%u up=%u up_miss=%u"
			       " attempts=%u reconnects=%u\n", last_print / 1e6, anchor_id, st.sent,
			       st.late, st.underruns, st.up_frames, st.up_missing, st.attempts,
			       st.reconnects);
		}
		if (st.state != s->state) {
			printf("SN t=%.1f VTEST state a=%u %u -> %u reason=%u\n",
			       esp_timer_get_time() / 1e6, anchor_id, s->state, st.state, st.reason);
		}
		s->state = st.state;
		s->last_state_us = esp_timer_get_time();
	}
	xSemaphoreGive(mu);
}

#endif /* CONFIG_SN_VOICE_TEST */
