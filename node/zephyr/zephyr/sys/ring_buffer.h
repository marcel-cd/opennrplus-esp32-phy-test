/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
/* One writer and one reader at a time, as node_zephyr.c uses it. */
#include <stdint.h>
struct ring_buf {
	uint8_t *buf;
	uint32_t size, put, got; /* put and got go on for ever */
};
#define RING_BUF_DECLARE(name, n)                                                                  \
	static uint8_t name##_mem[n];                                                              \
	static struct ring_buf name = {.buf = name##_mem, .size = (n)}
uint32_t ring_buf_put(struct ring_buf *r, const uint8_t *d, uint32_t n);
uint32_t ring_buf_get(struct ring_buf *r, uint8_t *d, uint32_t n);
uint32_t ring_buf_space_get(struct ring_buf *r);
