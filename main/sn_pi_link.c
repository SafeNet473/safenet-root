/* Root <-> Pi (or a PC standing in for it): see sn_pi_link.h.
 * Console mode (CONFIG_SN_PI_LINK_CONSOLE) shares UART0 with the text log;
 * otherwise the link has UART1 to itself. */
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include "sn_link.h"
#include "sn_pi_link.h"

static const char *TAG = "pi";

#if CONFIG_SN_PI_LINK_CONSOLE
#define PI_UART   UART_NUM_0
#define PI_BAUD   CONFIG_SN_PI_CONSOLE_BAUD
#else
#define PI_UART   UART_NUM_1
#define PI_BAUD   SN_PI_LINK_BAUD
#endif
#define PI_TX_BUF 8192
#define FRAME_MAX SN_LINK_FRAME_MAX(SN_LINK_MAX_BODY)

static sn_pi_rx_cb_t rx_cb;
static sn_pi_line_cb_t line_cb;
static SemaphoreHandle_t tx_mu;
static uint16_t tx_seq;
static uint32_t n_rx, n_bad, n_tx_drop;

/* Checks one frame (delimiters stripped) and hands it on. False if it isn't one. */
static bool deliver_frame(const uint8_t *frame, size_t fl)
{
	static uint8_t body[SN_LINK_MAX_BODY + 2];
	size_t bl = sn_link_unpack(frame, fl, body);
	sn_hdr_t h;

	if (bl < sizeof(h)) {
		return false;
	}
	memcpy(&h, body, sizeof(h));
	if (h.ver != SN_PROTO_VER || sizeof(h) + h.len != bl) {
		return false;
	}
	n_rx++;
	if (rx_cb) {
		rx_cb(&h, body + sizeof(h), h.len);
	}
	return true;
}

/* Reads at least one byte (or times out), then whatever else is buffered, so
 * a frame is handled as soon as it is in rather than when 128 bytes are. */
static int read_some(uint8_t *buf, size_t cap, TickType_t wait)
{
	int n = uart_read_bytes(PI_UART, buf, 1, wait);
	size_t more = 0;

	if (n != 1) {
		return 0;
	}
	uart_get_buffered_data_len(PI_UART, &more);
	if (more > cap - 1) {
		more = cap - 1;
	}
	if (more) {
		int m = uart_read_bytes(PI_UART, buf + 1, more, 0);

		n += m > 0 ? m : 0;
	}
	return n;
}

#if CONFIG_SN_PI_LINK_CONSOLE

static char line[64];
static size_t ll;
static bool line_skip; /* line too long: drop it up to its newline */

static void text_bytes(const uint8_t *p, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		if (p[i] == '\r' || p[i] == '\n') {
			if (ll && !line_skip && line_cb) {
				line[ll] = '\0';
				line_cb(line);
			}
			ll = 0;
			line_skip = false;
		} else if (ll < sizeof(line) - 1) {
			line[ll++] = (char)p[i];
		} else {
			line_skip = true;
		}
	}
}

/* UART0 carries text lines and 0x00 <cobs> 0x00 frames.
 * Text mode: bytes build lines; a 0x00 opens a frame.
 * Frame mode: bytes collect until a 0x00. A valid frame goes to rx_cb and
 * back to text mode. Anything else was not a frame (we were out of step, say
 * after a lost 0x00): its bytes are fed as text and this 0x00 is taken as
 * the opener of the next frame. 20 ms of silence ends frame mode the same way,
 * so a command line typed after a lost 0x00 still gets through. */
static void rx_task(void *arg)
{
	static uint8_t frame[FRAME_MAX], chunk[256];
	size_t fl = 0;
	bool in_frame = false, overflow = false;

	while (1) {
		int n = read_some(chunk, sizeof(chunk), in_frame ? pdMS_TO_TICKS(20) : portMAX_DELAY);

		if (n == 0) {
			if (in_frame && fl && !overflow) {
				text_bytes(frame, fl);
			}
			in_frame = false;
			fl = 0;
			overflow = false;
			continue;
		}
		for (int i = 0; i < n; i++) {
			uint8_t c = chunk[i];

			if (!in_frame) {
				if (c == 0x00) {
					ll = 0; /* the Pi writes whole lines, so a part line is junk */
					in_frame = true;
					fl = 0;
					overflow = false;
				} else {
					text_bytes(&c, 1);
				}
				continue;
			}
			if (c != 0x00) {
				if (fl < sizeof(frame)) {
					frame[fl++] = c;
				} else {
					overflow = true;
				}
				continue;
			}
			if (fl == 0) {
				continue; /* 0x00 0x00: still waiting for a frame */
			}
			if (!overflow && deliver_frame(frame, fl)) {
				in_frame = false;
			} else {
				n_bad++;
				if (!overflow) {
					text_bytes(frame, fl);
				}
			}
			fl = 0;
			overflow = false;
		}
	}
}

#else /* UART1: frames only, each ending in 0x00 */

static void rx_task(void *arg)
{
	static uint8_t frame[FRAME_MAX], chunk[256];
	size_t fl = 0;
	bool skipping = false;

	while (1) {
		int n = read_some(chunk, sizeof(chunk), portMAX_DELAY);

		for (int i = 0; i < n; i++) {
			if (chunk[i] != 0x00) {
				if (fl < sizeof(frame)) {
					frame[fl++] = chunk[i];
				} else {
					skipping = true;
				}
				continue;
			}
			if (!skipping && fl > 0 && !deliver_frame(frame, fl)) {
				n_bad++;
			}
			fl = 0;
			skipping = false;
		}
	}
}

#endif

void sn_pi_link_set_line_cb(sn_pi_line_cb_t cb)
{
	line_cb = cb;
}

void sn_pi_link_start(sn_pi_rx_cb_t cb)
{
	rx_cb = cb;
	tx_mu = xSemaphoreCreateMutex();
#if CONFIG_SN_PI_LINK_CONSOLE
	/* Until now printf/ESP_LOG wrote straight into the UART0 FIFO. Drain that,
	 * then send all console output through the driver: frames and text then
	 * share one TX ring buffer and one lock per uart_write_bytes() call, so
	 * text can't cut into a frame. (esp_rom_printf still writes the FIFO
	 * directly; only panics and early boot use it.) */
	ESP_LOGI(TAG, "Pi link on the console: UART0 now %d baud, frames 0x00<cobs>0x00", PI_BAUD);
	fflush(stdout);
	fsync(fileno(stdout));
	ESP_ERROR_CHECK(uart_driver_install(PI_UART, 4096, PI_TX_BUF, 0, NULL, 0));
	uart_vfs_dev_use_driver(PI_UART);
	ESP_ERROR_CHECK(uart_set_baudrate(PI_UART, PI_BAUD));
	uart_flush_input(PI_UART);
	/* The boot log so far was at the old rate, unreadable on the Pi now.
	 * The dashboard counts root reboots from "-> role ROOT": say it again. */
	ESP_LOGI(TAG, "console now %d baud -> role ROOT", PI_BAUD);
#else
	const uart_config_t cfg = {
		.baud_rate = PI_BAUD,
		.data_bits = UART_DATA_8_BITS,
		.parity = UART_PARITY_DISABLE,
		.stop_bits = UART_STOP_BITS_1,
		.flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
		.source_clk = UART_SCLK_DEFAULT,
	};

	ESP_ERROR_CHECK(uart_driver_install(PI_UART, 4096, PI_TX_BUF, 0, NULL, 0));
	ESP_ERROR_CHECK(uart_param_config(PI_UART, &cfg));
	ESP_ERROR_CHECK(uart_set_pin(PI_UART, CONFIG_SN_PI_UART_TX_GPIO, CONFIG_SN_PI_UART_RX_GPIO,
				     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
	ESP_LOGI(TAG, "UART1 TX=%d RX=%d %d 8N1", CONFIG_SN_PI_UART_TX_GPIO,
		 CONFIG_SN_PI_UART_RX_GPIO, PI_BAUD);
#endif
	xTaskCreate(rx_task, "pi_rx", 4096, NULL, 8, NULL);
}

int sn_pi_link_send(uint8_t type, uint8_t wearable_id, const void *payload, uint8_t len)
{
	/* frame[0] is the leading 0x00 the console needs to tell a frame from text. */
	static uint8_t body[SN_LINK_MAX_BODY], frame[1 + FRAME_MAX];
	sn_hdr_t h = {
		.ver = SN_PROTO_VER, .src_id = SN_ID_ROOT, .dest_id = wearable_id,
		.type = type, .len = len,
	};
	int ret = 0;
	size_t free_b = 0;

	if (!tx_mu) {
		return -1;
	}
	xSemaphoreTake(tx_mu, portMAX_DELAY);
	h.seq = tx_seq++;
	memcpy(body, &h, sizeof(h));
	memcpy(body + sizeof(h), payload, len);

	frame[0] = 0x00;
	size_t n = sn_link_pack(body, sizeof(h) + len, frame + 1);
#if CONFIG_SN_PI_LINK_CONSOLE
	const uint8_t *out = frame;

	n = n ? n + 1 : 0;
#else
	const uint8_t *out = frame + 1;
#endif

	/* uart_write_bytes() queues into the driver's 8 KB ring buffer (about
	 * 90 ms of traffic at 921600). Drop rather than block when it is full,
	 * i.e. the Pi stopped reading. */
	uart_get_tx_buffer_free_size(PI_UART, &free_b);
	if (n == 0 || free_b < n || uart_write_bytes(PI_UART, (const char *)out, n) != (int)n) {
		n_tx_drop++;
		ret = -1;
	}
	xSemaphoreGive(tx_mu);
	return ret;
}

void sn_pi_link_stats(uint32_t *rx, uint32_t *bad, uint32_t *tx_drop)
{
	*rx = n_rx;
	*bad = n_bad;
	*tx_drop = n_tx_drop;
}
