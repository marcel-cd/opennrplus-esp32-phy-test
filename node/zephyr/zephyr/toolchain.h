/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#ifndef __packed
#define __packed __attribute__((__packed__))
#endif
#ifndef __aligned
#define __aligned(x) __attribute__((__aligned__(x)))
#endif
#ifndef __unused
#define __unused __attribute__((__unused__))
#endif
#define BUILD_ASSERT(c, ...) _Static_assert(c, "" __VA_ARGS__)
#define ARG_UNUSED(x) (void)(x)
