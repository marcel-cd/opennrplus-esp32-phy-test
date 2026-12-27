/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <zephyr/sys/util.h>
void shim_log(char level, const char *module, const char *fmt, ...);
#define LOG_MODULE_REGISTER(name, ...) static const char *const shim_module __unused = #name
#define LOG_MODULE_DECLARE(name, ...) static const char *const shim_module __unused = #name
#define LOG_ERR(...) shim_log('E', shim_module, __VA_ARGS__)
#define LOG_WRN(...) shim_log('W', shim_module, __VA_ARGS__)
#define LOG_INF(...) shim_log('I', shim_module, __VA_ARGS__)
#define LOG_DBG(...) do { if (0) shim_log('D', shim_module, __VA_ARGS__); } while (0)
