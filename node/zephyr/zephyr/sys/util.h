/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <sys/param.h>
#include <zephyr/toolchain.h>
#ifndef CONTAINER_OF
#define CONTAINER_OF(p, type, field) ((type *)(((char *)(p)) - offsetof(type, field)))
#endif
#ifndef ARRAY_SIZE
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#endif
#ifndef CLAMP
#define CLAMP(v, lo, hi) (((v) < (lo)) ? (lo) : ((v) > (hi)) ? (hi) : (v))
#endif
#ifndef BIT
#define BIT(n) (1UL << (n))
#endif
/* 1 for a CONFIG_ that is defined as 1, else 0. */
#define SHIM_ARG_1 0,
#define SHIM_SECOND(ignored, val, ...) val
#define SHIM_IS3(one_or_two) SHIM_SECOND(one_or_two 1, 0)
#define SHIM_IS2(x) SHIM_IS3(SHIM_ARG_##x)
#define IS_ENABLED(x) SHIM_IS2(x)
