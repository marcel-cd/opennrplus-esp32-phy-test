# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
# nrplus_rx: records the radio's raw samples around a DECT NR+ packet. Receive only: the build
# stops when transmit code is linked (NoModem's own check). With -DNRPLUS_SEND=1 (make build-send, a
# build folder of its own) it can send test packets, and there is no such check.
# NoModem's esp_sdr drives the radio; `make setup` fetches it.
cmake_minimum_required(VERSION 3.22)
set(ENV{IDF_COMPONENT_MANAGER} 0)
set(NOMODEM "${CMAKE_CURRENT_LIST_DIR}/../NoModem")
set(EXTRA_COMPONENT_DIRS "${NOMODEM}/components/esp_sdr" "${NOMODEM}/components/sdr_os")
set(SDKCONFIG_DEFAULTS "${NOMODEM}/components/lte_netif/sdkconfig.lte"
                       "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(nrplus_rx)
if(NOT NRPLUS_SEND)
add_custom_command(TARGET ${CMAKE_PROJECT_NAME}.elf POST_BUILD
  COMMAND ${CMAKE_COMMAND} -DNM=${CMAKE_NM} -DELF=$<TARGET_FILE:${CMAKE_PROJECT_NAME}.elf>
          -P ${NOMODEM}/apps/cell_scan/no_tx.cmake)
endif()
