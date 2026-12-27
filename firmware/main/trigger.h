/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Finds a burst in one capture: power of the channel, block by block. */
#ifndef TRIGGER_H_
#define TRIGGER_H_

#include <esp_sdr/esp_sdr_rx.h>

#define TRIG_BLOCK  1024U /* samples: 64 us at 16 MS/s */
#define TRIG_BLOCKS (ESP_SDR_RX_SPAN_MAX / TRIG_BLOCK)

struct trigger_result {
	uint32_t median;   /* power of the middle block: the noise when little is on air */
	uint32_t peak;     /* power of the strongest block */
	unsigned int rise; /* first block above half the peak */
};

/* The channel lies 2 MHz below the LO (to +-0.5 MHz: the LO takes whole MHz). */
void trigger_measure(const struct esp_sdr_rx_span *span, struct trigger_result *out);

#endif
