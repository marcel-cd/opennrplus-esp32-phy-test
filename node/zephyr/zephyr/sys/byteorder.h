/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <stdint.h>
static inline uint32_t sys_get_le32(const uint8_t *b)
{
	return b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
}
static inline void sys_put_le32(uint32_t v, uint8_t *b)
{
	for (int i = 0; i < 4; i++) b[i] = (uint8_t)(v >> (8 * i));
}
