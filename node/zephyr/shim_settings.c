/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
/* Zephyr's settings on NVS, and its log on the console. */
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"

#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>

#include "link.h"

#define SPACE "onrp"

static struct settings_handler_static *handlers;
static nvs_handle_t nvs;
static bool ready;

void shim_settings_add(struct settings_handler_static *h)
{
	h->next = handlers;
	handlers = h;
}

int settings_subsys_init(void)
{
	if (ready) return 0;
	esp_err_t err = nvs_flash_init();

	/* Not erased by itself when it cannot be read: the node's keys are in there. */
	if (err == ESP_OK) err = nvs_open(SPACE, NVS_READWRITE, &nvs);
	ready = err == ESP_OK;
	return ready ? 0 : -EIO;
}

struct reading {
	const uint8_t *data;
	size_t len;
};

static ssize_t read_fn(void *arg, void *to, size_t len)
{
	const struct reading *r = arg;

	len = MIN(len, r->len);
	memcpy(to, r->data, len);
	return (ssize_t)len;
}

static void give(const struct settings_handler_static *h, const char *key)
{
	static EXT_RAM_BSS_ATTR uint8_t v[1024]; /* the callers load one after another, at the start */
	size_t len = sizeof(v);

	if (nvs_get_blob(nvs, key, v, &len) == ESP_OK) {
		struct reading r = {v, len};

		(void)h->h_set(key + strlen(h->name) + 1U, len, read_fn, &r);
	}
	memset(v, 0, sizeof(v));
}

int settings_load_subtree(const char *tree)
{
	const size_t n = strlen(tree);
	nvs_iterator_t it = NULL;

	if (!ready) return -EIO;
	for (esp_err_t err = nvs_entry_find_in_handle(nvs, NVS_TYPE_BLOB, &it); err == ESP_OK; err = nvs_entry_next(&it)) {
		nvs_entry_info_t e;

		nvs_entry_info(it, &e);
		if (strncmp(e.key, tree, n) != 0 || e.key[n] != '/') continue;
		for (const struct settings_handler_static *h = handlers; h != NULL; h = h->next) {
			if (strcmp(h->name, tree) == 0) give(h, e.key);
		}
	}
	nvs_release_iterator(it);
	return 0;
}

int settings_save_one(const char *name, const void *v, size_t len)
{
	if (!ready) return -EIO;
	return nvs_set_blob(nvs, name, v, len) == ESP_OK && nvs_commit(nvs) == ESP_OK ? 0 : -EIO;
}

int settings_delete(const char *name)
{
	if (!ready) return -EIO;
	const esp_err_t err = nvs_erase_key(nvs, name);

	return err == ESP_ERR_NVS_NOT_FOUND || (err == ESP_OK && nvs_commit(nvs) == ESP_OK) ? 0 : -EIO;
}

int settings_name_steq(const char *name, const char *key, const char **next)
{
	const size_t n = strlen(key);

	*next = NULL;
	if (strncmp(name, key, n) != 0 || (name[n] != '\0' && name[n] != '/')) return 0;
	if (name[n] == '/') *next = &name[n + 1U];
	return 1;
}

void shim_log(char level, const char *module, const char *fmt, ...)
{
	const int64_t ms = esp_timer_get_time() / 1000;
	char line[224];
	va_list ap;

	va_start(ap, fmt);
	(void)vsnprintf(line, sizeof(line), fmt, ap);
	va_end(ap);
	link_printf("[%lld.%03d] %c %s: %s\n", (long long)(ms / 1000), (int)(ms % 1000), level, module, line);
}
