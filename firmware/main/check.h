/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef CHECK_H_
#define CHECK_H_

#include <stddef.h>
#include <stdint.h>

/* 0, or -EIO: a kernel differs. */
int check_kernels(void);
/* The receive path's part of it. */
int check_rx(void);
/* Times nr_build(), and reads its packets back; sends nothing. 0, or -EIO: one came back wrong. */
int time_build(void);
/* n random values: below range (0: any). */
void check_fill(int16_t *v, size_t n, int32_t range);

#endif
