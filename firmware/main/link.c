/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <stdio.h>

#include "driver/uart.h"
#include "esp_rom_crc.h"

#include "link.h"
#include "sdr_os.h"

#define PORT UART_NUM_0

void link_init(void)
{
	ESP_ERROR_CHECK(uart_driver_install(PORT, 512, 4096, 0, NULL, 0));
	ESP_ERROR_CHECK(uart_wait_tx_done(PORT, pdMS_TO_TICKS(200)));
	ESP_ERROR_CHECK(uart_set_baudrate(PORT, LINK_BAUD));
}

void link_printf(const char *fmt, ...)
{
	char line[256];
	va_list ap;

	va_start(ap, fmt);
	const int n = vsnprintf(line, sizeof(line), fmt, ap);
	va_end(ap);
	if (n > 0) uart_write_bytes(PORT, line, MIN((size_t)n, sizeof(line) - 1U));
}

void link_line(char *buf, size_t size)
{
	size_t n = 0;
	char ch;

	for (;;) {
		if (uart_read_bytes(PORT, &ch, 1, portMAX_DELAY) != 1) continue;
		if (ch == '\n' || ch == '\r') {
			if (n == 0U) continue;
			buf[n] = '\0';
			return;
		}
		if (n + 1U < size) buf[n++] = ch;
	}
}

bool link_pending(void)
{
	size_t n = 0;

	return uart_get_buffered_data_len(PORT, &n) == ESP_OK && n != 0U;
}

void link_send(const struct esp_sdr_rx_span *span, uint32_t mhz)
{
	static uint8_t out[3 * 256];
	const uint32_t head[2] = {span->count, mhz};
	uint32_t crc = 0;
	size_t n = 0;

	uart_write_bytes(PORT, "IQ20", 4);
	uart_write_bytes(PORT, head, sizeof(head));
	for (unsigned int s = 0; s < span->segs; s++) {
		for (uint32_t j = 0; j < span->seg[s].count; j++) {
			const uint32_t w = span->seg[s].words[j];

			out[n++] = (uint8_t)w;
			out[n++] = (uint8_t)(w >> 8);
			out[n++] = (uint8_t)((w >> 16) & 0x0fU);
			if (n == sizeof(out)) {
				crc = esp_rom_crc32_le(crc, out, n);
				uart_write_bytes(PORT, out, n);
				n = 0;
			}
		}
	}
	crc = esp_rom_crc32_le(crc, out, n);
	uart_write_bytes(PORT, out, n);
	uart_write_bytes(PORT, &crc, sizeof(crc));
}
