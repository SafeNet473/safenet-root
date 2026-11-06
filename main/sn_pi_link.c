/* Root <-> Pi (or a PC standing in for it) on UART1: see sn_pi_link.h. */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include "sn_link.h"
#include "sn_pi_link.h"

static const char *TAG = "pi";

#define PI_UART   UART_NUM_1
#define FRAME_MAX SN_LINK_FRAME_MAX(SN_LINK_MAX_BODY)

static sn_pi_rx_cb_t rx_cb;
static SemaphoreHandle_t tx_mu;
static uint16_t tx_seq;
static uint32_t n_rx, n_bad, n_tx_drop;

static void rx_task(void *arg)
{
	static uint8_t frame[FRAME_MAX], body[SN_LINK_MAX_BODY + 2], chunk[128];
	size_t fl = 0;
	bool skipping = false;

	while (1) {
		int n = uart_read_bytes(PI_UART, chunk, sizeof(chunk), pdMS_TO_TICKS(100));

		for (int i = 0; i < n; i++) {
			if (chunk[i] != 0x00) {
				if (fl < sizeof(frame)) {
					frame[fl++] = chunk[i];
				} else {
					skipping = true;
				}
				continue;
			}
			if (!skipping && fl > 0) {
				size_t bl = sn_link_unpack(frame, fl, body);
				sn_hdr_t h;

				if (bl >= sizeof(h)) {
					memcpy(&h, body, sizeof(h));
				}
				if (bl >= sizeof(h) && h.ver == SN_PROTO_VER && sizeof(h) + h.len == bl) {
					n_rx++;
					if (rx_cb) {
						rx_cb(&h, body + sizeof(h), h.len);
					}
				} else {
					n_bad++;
				}
			}
			fl = 0;
			skipping = false;
		}
	}
}

void sn_pi_link_start(sn_pi_rx_cb_t cb)
{
	const uart_config_t cfg = {
		.baud_rate = SN_PI_LINK_BAUD,
		.data_bits = UART_DATA_8_BITS,
		.parity = UART_PARITY_DISABLE,
		.stop_bits = UART_STOP_BITS_1,
		.flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
		.source_clk = UART_SCLK_DEFAULT,
	};

	rx_cb = cb;
	tx_mu = xSemaphoreCreateMutex();
	ESP_ERROR_CHECK(uart_driver_install(PI_UART, 4096, 8192, 0, NULL, 0));
	ESP_ERROR_CHECK(uart_param_config(PI_UART, &cfg));
	ESP_ERROR_CHECK(uart_set_pin(PI_UART, CONFIG_SN_PI_UART_TX_GPIO, CONFIG_SN_PI_UART_RX_GPIO,
				     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
	xTaskCreate(rx_task, "pi_rx", 4096, NULL, 8, NULL);
	ESP_LOGI(TAG, "UART1 TX=%d RX=%d %d 8N1", CONFIG_SN_PI_UART_TX_GPIO,
		 CONFIG_SN_PI_UART_RX_GPIO, SN_PI_LINK_BAUD);
}

int sn_pi_link_send(uint8_t type, uint8_t wearable_id, const void *payload, uint8_t len)
{
	static uint8_t body[SN_LINK_MAX_BODY], frame[FRAME_MAX];
	sn_hdr_t h = {
		.ver = SN_PROTO_VER, .src_id = SN_ID_ROOT, .dest_id = wearable_id,
		.type = type, .len = len,
	};
	int ret = 0;

	if (!tx_mu) {
		return -1;
	}
	xSemaphoreTake(tx_mu, portMAX_DELAY);
	h.seq = tx_seq++;
	memcpy(body, &h, sizeof(h));
	memcpy(body + sizeof(h), payload, len);

	size_t n = sn_link_pack(body, sizeof(h) + len, frame);

	/* uart_tx_chars() only fills the 128-byte hardware FIFO and cut frames
	 * short. uart_write_bytes() queues into the driver's 8 KB ring buffer:
	 * about 90 ms of traffic, so it only blocks if the Pi stops reading. */
	if (n == 0 || uart_write_bytes(PI_UART, (const char *)frame, n) != (int)n) {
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
