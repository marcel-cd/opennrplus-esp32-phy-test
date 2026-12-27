# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
#
# The ESP32-S3 as a DECT NR+ radio: a test program (firmware/) and an
# OpenNR+ node (node/). `make help`.
#
# OpenNR+ at ONRP_REF: the first make fetches it into the setup folder.
# To build with a clone of your own: ONRP_ROOT := <path> in .makelocal.
SHELL := /bin/bash

ONRP_REF := gateway/0.5.1
ONRP_URL := https://github.com/marcel-cd/opennrplus.git

# The driver of the ESP32-S3's radio; `make setup` fetches it and applies nomodem.patch.
NOMODEM_REF := bb4ea1a8d78eba3a3cdfe6961d2f8ae5a4105c3e
NOMODEM_URL := https://github.com/jonathanmuller/NoModem.git

-include .makelocal
ONRP_ROOT ?= $(or $(ONRP_SDK_DIR),$(HOME)/.opennrplus)/opennrplus/$(ONRP_REF)
override ONRP_ROOT := $(abspath $(ONRP_ROOT))
export ONRP_ROOT

include $(ONRP_ROOT)/setup/sdk.mk

PY      := .venv/bin/python
SECONDS ?= 60
IDF      = $(ONRP_SETUP) check idf && . $(IDF_PATH)/export.sh >/dev/null && idf.py -DIDF_TARGET=esp32s3
NODE     = $(IDF) -C node -DONRP_ROOT=$(ONRP_ROOT)
need-setup = @[ -d NoModem ] && [ -x $(PY) ] || { echo "make setup first"; exit 1; }
need-port  = @[ -n "$(PORT)" ] || { echo "PORT=/dev/tty... is missing"; exit 1; }

.PHONY: help setup build build-send node flash flash-send flash-node log test clean
help:
	@echo "make setup        the tools, once: ESP-IDF, the radio's driver, Python for pc/"
	@echo "make test         the decoder and the packet builder on the PC, some seconds"
	@echo "make build        the test program, receive only"
	@echo "make build-send   the test program that can also send"
	@echo "make node         the OpenNR+ node; it sends"
	@echo "make flash PORT=<port>        builds and flashes the test program; flash-send, flash-node: the others"
	@echo "make log PORT=<port>          restarts the node, shows its log for SECONDS=60;"
	@echo "                              COMMANDS=\"status@30 heard@50\": commands at their second"

setup: NoModem
	$(ONRP_SETUP) python idf
	[ -x $(PY) ] || UV_PYTHON_INSTALL_DIR=$(ONRP_SDK_DIR)/python uv venv -q --no-config --python $(PYTHON_VERSION) .venv
	uv pip install -q --no-config --python $(PY) -r requirements.txt

NoModem:
	rm -rf $@.new && git init -q $@.new
	cd $@.new && git fetch -q --depth 1 $(NOMODEM_URL) $(NOMODEM_REF) && git checkout -q FETCH_HEAD && git apply ../nomodem.patch
	mv $@.new $@

build:
	$(need-setup)
	$(IDF) -C firmware build

build-send:
	$(need-setup)
	$(IDF) -C firmware -B firmware/build-send -DNRPLUS_SEND=1 build

node:
	$(need-setup)
	$(NODE) build

flash:
	$(need-setup)
	$(need-port)
	$(IDF) -C firmware -p $(PORT) -b 921600 flash

flash-send:
	$(need-setup)
	$(need-port)
	$(IDF) -C firmware -B firmware/build-send -DNRPLUS_SEND=1 -p $(PORT) -b 921600 flash

flash-node:
	$(need-setup)
	$(need-port)
	$(NODE) -p $(PORT) -b 921600 flash

log:
	$(need-setup)
	$(need-port)
	$(PY) pc/node.py $(PORT) $(SECONDS) $(COMMANDS) --reset

test:
	$(need-setup)
	mkdir -p pc/build
	cd pc && gcc -O2 -Wall -Wextra -fsanitize=address,undefined -I../firmware/nr ctest.c ../firmware/nr/*.c -lm -o build/ctest
	cd pc && export OMP_NUM_THREADS=1 ASAN_OPTIONS=detect_leaks=0; pids=; \
	  for t in selftest.py ctest.py buildtest.py uptest.py "streamtest.py 0 4" "streamtest.py 4 8"; do \
	    ../$(PY) $$t > "build/$$t.log" 2>&1 & pids="$$pids $$!"; done; \
	  bad=0; for p in $$pids; do wait $$p || bad=1; done; \
	  tail -n 100 build/*test.py*.log; exit $$bad

clean:
	rm -rf firmware/build firmware/build-send firmware/sdkconfig node/build node/sdkconfig pc/build

# OpenNR+'s release, when it is not there yet.
$(ONRP_ROOT)/setup/sdk.mk:
	@echo "OpenNR+ $(ONRP_REF) from $(ONRP_URL) into $(ONRP_ROOT)"
	@mkdir -p $(ONRP_ROOT)
	@cd $(ONRP_ROOT) && git init -q && git fetch -q --depth 1 $(ONRP_URL) $(ONRP_REF) && git checkout -q FETCH_HEAD
