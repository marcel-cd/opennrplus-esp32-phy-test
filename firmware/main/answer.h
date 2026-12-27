/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef ANSWER_H_
#define ANSWER_H_

#include <stdint.h>

/* For every packet with MCS3 and 4 subslots on the channel: how long after its end an answer would be ready.
 * Sends nothing. 0, or a negative errno. */
int answer_run(uint32_t channel, uint32_t seconds, uint32_t network_id);

#endif
