/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
/* The ESP32 has no modem to ask: every question fails. */
static inline int nrf_modem_at_scanf(const char *cmd, const char *fmt, ...) { (void)cmd; (void)fmt; return -1; }
static inline int nrf_modem_at_cmd(void *buf, unsigned int n, const char *fmt, ...) { (void)buf; (void)n; (void)fmt; return -1; }
