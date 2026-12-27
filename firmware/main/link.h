/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The serial line to the PC: text lines, and one binary record per capture. */
#ifndef LINK_H_
#define LINK_H_

#include <esp_sdr/esp_sdr_rx.h>

#define LINK_BAUD 921600U

void link_init(void);
void link_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
/* A line without its end; waits for it. */
void link_line(char *buf, size_t size);
/* True when the PC has sent something (ends a wait). */
bool link_pending(void);
/* "IQ20" | samples (u32) | LO in MHz (u32) | 3 octets a sample, low first | CRC-32 of the samples. */
void link_send(const struct esp_sdr_rx_span *span, uint32_t mhz);

#endif
