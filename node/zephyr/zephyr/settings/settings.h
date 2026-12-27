/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
/* Zephyr's settings on NVS: one namespace, the settings' names as its keys (at most 15 characters). */
#include <stdbool.h>
#include <stddef.h>
#include <sys/types.h>
typedef ssize_t (*settings_read_cb)(void *cb_arg, void *data, size_t len);
struct settings_handler_static {
	const char *name;
	int (*h_set)(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg);
	struct settings_handler_static *next;
};
void shim_settings_add(struct settings_handler_static *h);
#define SETTINGS_STATIC_HANDLER_DEFINE(hname, tree, get, set, commit, export)                      \
	static struct settings_handler_static hname##_handler = {.name = (tree), .h_set = (set)};  \
	static void __attribute__((constructor)) hname##_add(void) { shim_settings_add(&hname##_handler); }
int settings_subsys_init(void);
int settings_load_subtree(const char *tree);
int settings_save_one(const char *name, const void *v, size_t len);
int settings_delete(const char *name);
int settings_name_steq(const char *name, const char *key, const char **next);
