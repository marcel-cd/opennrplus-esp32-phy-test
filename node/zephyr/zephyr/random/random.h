/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include "esp_random.h"
#define sys_rand_get(p, n) esp_fill_random((p), (n))
