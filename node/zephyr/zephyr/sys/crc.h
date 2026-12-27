/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <stddef.h>
#include "esp_rom_crc.h"
static inline uint32_t crc32_ieee(const uint8_t *d, size_t n) { return esp_rom_crc32_le(0, d, n); }
