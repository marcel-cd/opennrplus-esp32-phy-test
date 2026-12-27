/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <stdbool.h>
typedef long atomic_t;
typedef long atomic_val_t;
#define ATOMIC_INIT(v) (v)
#define atomic_get(a) __atomic_load_n((a), __ATOMIC_SEQ_CST)
#define atomic_set(a, v) __atomic_exchange_n((a), (v), __ATOMIC_SEQ_CST)
#define atomic_inc(a) __atomic_fetch_add((a), 1, __ATOMIC_SEQ_CST)
static inline bool atomic_cas(atomic_t *a, atomic_val_t old, atomic_val_t v)
{
	return __atomic_compare_exchange_n(a, &old, v, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
}
